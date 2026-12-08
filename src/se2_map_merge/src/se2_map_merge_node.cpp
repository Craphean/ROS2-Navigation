#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/OccupancyGrid.h>
#include <ros/ros.h>
#include <std_msgs/String.h>
#include <tf2_msgs/TFMessage.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

#include "se2_map_merge/icp_2d.hpp"
#include "se2_map_merge/types.hpp"

namespace se2_map_merge
{
namespace
{

std::string strip_slashes(std::string s)
{
  while (!s.empty() && s.front() == '/') {
    s.erase(0, 1);
  }
  while (!s.empty() && s.back() == '/') {
    s.pop_back();
  }
  return s;
}

std::string prefix_frame(const std::string & ns, const std::string & frame)
{
  const std::string clean = strip_slashes(frame);
  if (ns.empty() || clean.rfind(ns + "/", 0) == 0) {
    return clean;
  }
  return ns + "/" + clean;
}

OccupancyGrid2D from_ros_grid(const nav_msgs::OccupancyGrid & msg)
{
  OccupancyGrid2D g;
  g.width = static_cast<int>(msg.info.width);
  g.height = static_cast<int>(msg.info.height);
  g.resolution = static_cast<double>(msg.info.resolution);
  g.origin_x = msg.info.origin.position.x;
  g.origin_y = msg.info.origin.position.y;
  g.data = msg.data;
  return g;
}

nav_msgs::OccupancyGrid to_ros_grid(
  const OccupancyGrid2D & g, const std::string & frame_id, const ros::Time & stamp)
{
  nav_msgs::OccupancyGrid msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = frame_id;
  msg.info.map_load_time = stamp;
  msg.info.resolution = static_cast<float>(g.resolution);
  msg.info.width = static_cast<uint32_t>(g.width);
  msg.info.height = static_cast<uint32_t>(g.height);
  msg.info.origin.position.x = g.origin_x;
  msg.info.origin.position.y = g.origin_y;
  msg.info.origin.position.z = 0.0;
  msg.info.origin.orientation.w = 1.0;
  msg.data = g.data;
  return msg;
}

geometry_msgs::TransformStamped make_tf_stamped(
  const std::string & parent, const std::string & child,
  const Pose2D & pose, const ros::Time & stamp)
{
  geometry_msgs::TransformStamped tf;
  tf.header.stamp = stamp;
  tf.header.frame_id = parent;
  tf.child_frame_id = child;
  tf.transform.translation.x = pose.x;
  tf.transform.translation.y = pose.y;
  tf.transform.translation.z = 0.0;
  tf.transform.rotation.x = 0.0;
  tf.transform.rotation.y = 0.0;
  tf.transform.rotation.z = std::sin(0.5 * pose.yaw);
  tf.transform.rotation.w = std::cos(0.5 * pose.yaw);
  return tf;
}

}  // namespace

class Se2MapMergeNode
{
public:
  Se2MapMergeNode()
  : private_nh_("~")
  {

    world_frame_ = private_nh_.param<std::string>("world_frame", "world");
    merged_map_topic_ = private_nh_.param<std::string>("merged_map_topic", "/map");
    robot_map_topic_ = private_nh_.param<std::string>("robot_map_topic", "map");
    output_resolution_ = private_nh_.param<double>("output_resolution", 0.05);
    tf_future_offset_ = std::max(0.0, private_nh_.param<double>("tf_future_offset", 0.05));
    enable_online_alignment_ = private_nh_.param<bool>("enable_online_alignment", true);
    publish_shared_maps_ = private_nh_.param<bool>("publish_per_robot_shared_map", false);

    align_params_.enable_phase_corr = private_nh_.param<bool>("enable_phase_corr", true);
    align_params_.enable_degeneracy_gate = private_nh_.param<bool>("enable_degeneracy_gate", true);
    align_params_.smoothing_alpha = private_nh_.param<double>("smoothing_alpha", 0.25);
    align_params_.max_step_xy_m = private_nh_.param<double>("max_step_xy_m", 0.05);
    align_params_.max_step_yaw_rad = private_nh_.param<double>("max_step_yaw_rad", 0.0174532925);
    align_params_.min_trans_eigenvalue = private_nh_.param<double>("min_trans_eigenvalue", 12.0);
    align_params_.max_trans_cond_number = private_nh_.param<double>("max_trans_cond_number", 25.0);
    align_params_.max_correspondence_dist_m =
      private_nh_.param<double>("max_correspondence_dist_m", 0.80);
    align_params_.min_overlap_points =
      static_cast<int>(private_nh_.param<int>("min_overlap_points", 150));
    align_params_.min_inlier_ratio = private_nh_.param<double>("min_inlier_ratio", 0.55);
    align_params_.max_rmse_m = private_nh_.param<double>("max_rmse_m", 0.12);
    align_params_.iou_tolerance = private_nh_.param<double>("iou_tolerance", 0.002);

    auto raw_ns = private_nh_.param<std::vector<std::string>>("robot_namespaces", std::vector<std::string>{"robot1", "robot2"});
    if (raw_ns.empty()) {
      raw_ns = {"robot1", "robot2"};
    }

    static_tf_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>();
    dynamic_tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>();

    if (world_frame_ != "map") {
      static_tf_broadcaster_->sendTransform(
        make_tf_stamped(world_frame_, "map", Pose2D{}, ros::Time::now()));
    }

    merged_map_pub_ = nh_.advertise<nav_msgs::OccupancyGrid>(
      merged_map_topic_, 1, true);
    diag_pub_ = nh_.advertise<std_msgs::String>(
      "/map_merge/alignment_diagnostics", 10);


    for (const auto & item : raw_ns) {
      const std::string ns = strip_slashes(item);
      if (ns.empty()) {
        continue;
      }
      const std::string pose_param = ns + "_init_pose";
      auto init_vec = private_nh_.param<std::vector<double>>(pose_param, {0.0, 0.0, 0.0});
      Pose2D init_pose{};
      if (init_vec.size() >= 2) {
        init_pose.x = init_vec[0];
        init_pose.y = init_vec[1];
      }
      if (init_vec.size() >= 3) {
        init_pose.yaw = init_vec[2];
      }

      RobotSlot slot;
      slot.ns = ns;
      slot.pose = init_pose;
      robots_.push_back(std::move(slot));
    }

    const bool relay_tf = private_nh_.param("relay_namespaced_tf", true);
    shared_frames_prefixed_ = private_nh_.param("shared_frames_prefixed", false);
    // Create subscriptions after vector storage is finalized
    for (size_t i = 0; i < robots_.size(); ++i) {
      auto & slot = robots_[i];
      const std::string ns = slot.ns;

      const std::string map_topic = "/" + ns + "/" + strip_slashes(robot_map_topic_);
      slot.map_sub = nh_.subscribe<nav_msgs::OccupancyGrid>(
        map_topic, 1,
        [this, i](const nav_msgs::OccupancyGrid::ConstPtr msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          robots_[i].grid = from_ros_grid(*msg);
          robots_[i].has_grid = true;
        });

      // Relay per-robot namespaced /<ns>/tf and /<ns>/tf_static into global /tf
      if (relay_tf) {
        slot.tf_sub = nh_.subscribe<tf2_msgs::TFMessage>(
          "/" + ns + "/tf", 100,
          [this, ns](const tf2_msgs::TFMessage::ConstPtr msg) {
            if (!dynamic_tf_broadcaster_ || msg->transforms.empty()) {
              return;
            }
            std::vector<geometry_msgs::TransformStamped> relayed;
            relayed.reserve(msg->transforms.size());
            for (auto tf : msg->transforms) {
              tf.header.frame_id = prefix_frame(ns, tf.header.frame_id);
              tf.child_frame_id = prefix_frame(ns, tf.child_frame_id);
              relayed.push_back(std::move(tf));
            }
            dynamic_tf_broadcaster_->sendTransform(relayed);
          });

        slot.tf_static_sub = nh_.subscribe<tf2_msgs::TFMessage>(
          "/" + ns + "/tf_static", 100,
          [this, ns](const tf2_msgs::TFMessage::ConstPtr msg) {
            if (!static_tf_broadcaster_ || msg->transforms.empty()) {
              return;
            }
            std::vector<geometry_msgs::TransformStamped> relayed;
            relayed.reserve(msg->transforms.size());
            for (auto tf : msg->transforms) {
              tf.header.frame_id = prefix_frame(ns, tf.header.frame_id);
              tf.child_frame_id = prefix_frame(ns, tf.child_frame_id);
              relayed.push_back(std::move(tf));
            }
            static_tf_broadcaster_->sendTransform(relayed);
          });

      }

      if (publish_shared_maps_) {
        slot.shared_map_pub = nh_.advertise<nav_msgs::OccupancyGrid>(
          "/" + ns + "/shared_map", 1, true);
      }

      ROS_INFO("Registered %s: map=%s init=(%.2f, %.2f, %.2f)",
        ns.c_str(), map_topic.c_str(), slot.pose.x, slot.pose.y, slot.pose.yaw);
    }

    const double merging_rate = std::max(0.2, private_nh_.param<double>("merging_rate", 1.5));
    const double align_rate = std::max(0.1, private_nh_.param<double>("alignment_rate", 0.5));
    const double tf_rate = std::max(1.0, private_nh_.param<double>("tf_broadcast_rate", 20.0));

    merge_timer_ = nh_.createWallTimer(
      ros::WallDuration(1.0 / merging_rate),
      [this](const ros::WallTimerEvent &) { merge_and_publish(); });
    align_timer_ = nh_.createWallTimer(
      ros::WallDuration(1.0 / align_rate),
      [this](const ros::WallTimerEvent &) { run_online_alignment(); });
    tf_timer_ = nh_.createWallTimer(
      ros::WallDuration(1.0 / tf_rate),
      [this](const ros::WallTimerEvent &) { broadcast_map_transforms(); });
  }

private:
  struct RobotSlot
  {
    std::string ns;
    Pose2D pose{};
    OccupancyGrid2D grid{};
    bool has_grid{false};
    bool ever_well_aligned{false};
    ros::Subscriber map_sub;
    ros::Subscriber tf_sub;
    ros::Subscriber tf_static_sub;
    ros::Publisher shared_map_pub;
  };

  void broadcast_map_transforms()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!dynamic_tf_broadcaster_) {
      return;
    }
    ros::Time stamp = ros::Time::now();
    if (stamp.nanoseconds() > 0 && tf_future_offset_ > 0.0) {
      stamp = stamp + ros::Duration(tf_future_offset_);
    }
    std::vector<geometry_msgs::TransformStamped> tfs;
    tfs.reserve(robots_.size());
    for (const auto & slot : robots_) {
      tfs.push_back(make_tf_stamped(world_frame_, slot.ns + "/map", slot.pose, stamp));
    }
    dynamic_tf_broadcaster_->sendTransform(tfs);
  }

  void run_online_alignment()
  {
    if (!enable_online_alignment_) {
      return;
    }

    struct Snapshot
    {
      size_t idx;
      std::string ns;
      OccupancyGrid2D grid;
      Pose2D pose;
      bool has_grid;
      bool ever_well_aligned;
    };

    std::vector<Snapshot> snaps;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (robots_.size() < 2 || !robots_[0].has_grid) {
        return;
      }
      snaps.reserve(robots_.size());
      for (size_t i = 0; i < robots_.size(); ++i) {
        snaps.push_back(
          {i, robots_[i].ns, robots_[i].grid, robots_[i].pose, robots_[i].has_grid,
            robots_[i].ever_well_aligned});
      }
    }

    // Progressive DAG alignment anchored at robot[0]: robot[i] aligns against the
    // world-frame fusion of robots[0..i-1], avoiding circular drift feedback while
    // supporting chains of N=2..4+ robots.
    for (size_t i = 1; i < snaps.size(); ++i) {
      if (!snaps[i].has_grid || snaps[i].grid.empty()) {
        continue;
      }
      std::vector<std::pair<const OccupancyGrid2D *, Pose2D>> ref_inputs;
      ref_inputs.reserve(i);
      for (size_t j = 0; j < i; ++j) {
        if (snaps[j].has_grid && !snaps[j].grid.empty()) {
          ref_inputs.emplace_back(&snaps[j].grid, snaps[j].pose);
        }
      }
      if (ref_inputs.empty()) {
        continue;
      }
      const OccupancyGrid2D ref_grid = merge_occupancy_grids(ref_inputs, output_resolution_);
      if (ref_grid.empty()) {
        continue;
      }

      auto robot_params = align_params_;
      robot_params.allow_large_slip_acquisition = !snaps[i].ever_well_aligned;
      const auto diag = align_occupancy_grids_se2(
        ref_grid, snaps[i].grid, snaps[i].pose, robot_params);
      const bool now_well_aligned =
        snaps[i].ever_well_aligned ||
        (diag.iou_before >= 0.55) ||
        (diag.accepted && diag.iou_after >= 0.65);
      if (diag.accepted || now_well_aligned != snaps[i].ever_well_aligned) {
        if (diag.accepted) {
          snaps[i].pose = diag.smoothed_pose;
        }
        snaps[i].ever_well_aligned = now_well_aligned;
        std::lock_guard<std::mutex> lock(mutex_);
        if (diag.accepted) {
          robots_[snaps[i].idx].pose = diag.smoothed_pose;
        }
        robots_[snaps[i].idx].ever_well_aligned = now_well_aligned;
      }

      std::ostringstream oss;
      oss << std::fixed << std::setprecision(4)
          << "{\"robot\":\"" << snaps[i].ns << "\""
          << ",\"accepted\":" << (diag.accepted ? "true" : "false")
          << ",\"reject_reason\":\"" << diag.reject_reason << "\""
          << ",\"phase_corr_used\":" << (diag.phase_corr_used ? "true" : "false")
          << ",\"phase_corr_response\":" << diag.phase_corr_response
          << ",\"degenerate_trans\":" << (diag.degenerate_trans ? "true" : "false")
          << ",\"eig_min\":" << diag.eig_min_trans
          << ",\"eig_max\":" << diag.eig_max_trans
          << ",\"cond\":" << diag.cond_trans
          << ",\"inliers\":" << diag.icp_inliers
          << ",\"inlier_ratio\":" << diag.inlier_ratio
          << ",\"rmse_m\":" << diag.icp_rmse_m
          << ",\"iou_before\":" << diag.iou_before
          << ",\"iou_after\":" << diag.iou_after
          << ",\"pose\":[" << diag.smoothed_pose.x << "," << diag.smoothed_pose.y
          << "," << diag.smoothed_pose.yaw << "]"
          << ",\"elapsed_ms\":" << diag.elapsed_ms << "}";
      std_msgs::String msg;
      msg.data = oss.str();
      diag_pub_.publish(msg);

      if (diag.accepted) {
        ROS_INFO_THROTTLE(5.0,
          "[SE2:%s] accepted (deg=%s, iou %.3f->%.3f, rmse=%.3fm, %.1fms) pose=(%.3f,%.3f,%.3frad)",
          snaps[i].ns.c_str(), diag.degenerate_trans ? "yes" : "no",
          diag.iou_before, diag.iou_after, diag.icp_rmse_m, diag.elapsed_ms,
          diag.smoothed_pose.x, diag.smoothed_pose.y, diag.smoothed_pose.yaw);
      }
    }
  }

  void merge_and_publish()
  {
    std::vector<std::pair<OccupancyGrid2D, Pose2D>> copies;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (const auto & slot : robots_) {
        if (slot.has_grid && !slot.grid.empty()) {
          copies.emplace_back(slot.grid, slot.pose);
        }
      }
    }
    if (copies.empty()) {
      return;
    }

    std::vector<std::pair<const OccupancyGrid2D *, Pose2D>> refs;
    refs.reserve(copies.size());
    for (const auto & item : copies) {
      refs.emplace_back(&item.first, item.second);
    }

    const auto merged = merge_occupancy_grids(refs, output_resolution_);
    if (merged.empty()) {
      return;
    }

    const auto stamp = ros::Time::now();
    merged_map_pub_.publish(to_ros_grid(merged, world_frame_, stamp));

    // Per-robot local-frame reprojected shared map (TODO #12): each robot's
    // global_costmap.static_layer subscribes /<ns>/shared_map (frame "map").
    // Snapshot (pose, own_grid, publisher) under the lock, then reproject WITHOUT holding
    // it so the 20 Hz world->robotX/map TF broadcaster never stalls.
    // CRITICAL: Preserve ego robot's own explicitly FREE (0) observations in local_shared
    // so a teammate's laser scan hitting the ego robot's moving chassis (or minor residual
    // SE(2) alignment offset) can NEVER paint a permanent lethal cage around the ego robot
    // in its own global_costmap (which otherwise triggers Nav2 error_code:208 indefinitely).
    if (publish_shared_maps_) {
      struct SharedTarget {
        std::string frame;
        Pose2D pose;
        OccupancyGrid2D own_grid;
        bool has_own{false};
        ros::Publisher pub;
      };
      std::vector<SharedTarget> targets;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        targets.reserve(robots_.size());
        for (const auto & slot : robots_) {
          if (slot.shared_map_pub) {
            SharedTarget t;
            t.pose = slot.pose;
            t.frame = shared_frames_prefixed_ ? slot.ns + "/map" : "map";
            t.has_own = slot.has_grid && !slot.grid.empty();
            if (t.has_own) {
              t.own_grid = slot.grid;
            }
            t.pub = slot.shared_map_pub;
            targets.push_back(std::move(t));
          }
        }
      }
      for (const auto & t : targets) {
        const Pose2D inv_pose = inverse_se2(t.pose);
        auto local_shared = merge_occupancy_grids({{&merged, inv_pose}}, output_resolution_);
        if (local_shared.empty()) {
          continue;
        }
        if (t.has_own && t.own_grid.resolution > 0.0) {
          const double res_s = local_shared.resolution;
          const double res_o = t.own_grid.resolution;
          for (int y = 0; y < local_shared.height; ++y) {
            const double wy = local_shared.origin_y + (y + 0.5) * res_s;
            const int oy = static_cast<int>(std::floor((wy - t.own_grid.origin_y) / res_o));
            if (oy < 0 || oy >= t.own_grid.height) {
              continue;
            }
            const int row_s = y * local_shared.width;
            const int row_o = oy * t.own_grid.width;
            for (int x = 0; x < local_shared.width; ++x) {
              const double wx = local_shared.origin_x + (x + 0.5) * res_s;
              const int ox = static_cast<int>(std::floor((wx - t.own_grid.origin_x) / res_o));
              if (ox < 0 || ox >= t.own_grid.width) {
                continue;
              }
              const int8_t own_v = t.own_grid.data[static_cast<size_t>(row_o + ox)];
              if (own_v >= 0 && own_v < 50) {
                // Ego robot's own laser explicitly observed this cell as FREE: never let
                // a teammate's transient scan of ego's chassis overwrite it to lethal!
                local_shared.data[static_cast<size_t>(row_s + x)] = own_v;
              }
            }
          }
        }
        t.pub.publish(to_ros_grid(local_shared, t.frame, stamp));
      }
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  std::mutex mutex_;
  std::string world_frame_;
  std::string merged_map_topic_;
  std::string robot_map_topic_;
  double output_resolution_{0.05};
  double tf_future_offset_{0.05};
  bool enable_online_alignment_{true};
  bool shared_frames_prefixed_{false};
  bool publish_shared_maps_{false};
  Se2AlignParams align_params_{};

  std::vector<RobotSlot> robots_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> dynamic_tf_broadcaster_;
  ros::Publisher merged_map_pub_;
  ros::Publisher diag_pub_;
  ros::TimerBase::ConstPtr merge_timer_;
  ros::TimerBase::ConstPtr align_timer_;
  ros::TimerBase::ConstPtr tf_timer_;
};

}  // namespace se2_map_merge

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "se2_map_merge_node");
  se2_map_merge::Se2MapMergeNode node;
  ros::spin();
  return 0;
}
