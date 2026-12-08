#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <geometry_msgs/TransformStamped.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/PointField.h>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "se2_map_merge/cloud_filter.hpp"
#include "se2_map_merge/types.hpp"

namespace se2_map_merge
{
namespace
{

std::string strip_leading_slash(std::string s)
{
  while (!s.empty() && s.front() == '/') {
    s.erase(0, 1);
  }
  return s;
}

bool extract_xyz_float32(
  const sensor_msgs::PointCloud2 & msg,
  std::vector<Point3D> & out)
{
  int off_x = -1, off_y = -1, off_z = -1;
  for (const auto & f : msg.fields) {
    if (f.datatype != sensor_msgs::PointField::FLOAT32) {
      continue;
    }
    if (f.name == "x") {
      off_x = static_cast<int>(f.offset);
    } else if (f.name == "y") {
      off_y = static_cast<int>(f.offset);
    } else if (f.name == "z") {
      off_z = static_cast<int>(f.offset);
    }
  }
  if (off_x < 0 || off_y < 0 || off_z < 0 || msg.point_step < 12) {
    return false;
  }

  const size_t count = static_cast<size_t>(msg.width) * static_cast<size_t>(msg.height);
  const size_t step = static_cast<size_t>(msg.point_step);
  if (count == 0 || msg.data.size() < count * step) {
    return false;
  }

  out.resize(count);
  const uint8_t * base = msg.data.data();
  for (size_t i = 0; i < count; ++i) {
    const uint8_t * row = base + i * step;
    std::memcpy(&out[i].x, row + off_x, sizeof(float));
    std::memcpy(&out[i].y, row + off_y, sizeof(float));
    std::memcpy(&out[i].z, row + off_z, sizeof(float));
  }
  return true;
}

sensor_msgs::PointCloud2 make_xyz32_cloud(
  const std::vector<Point3D> & pts,
  const std::string & frame_id,
  const ros::Time & stamp)
{
  sensor_msgs::PointCloud2 msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = frame_id;
  msg.height = 1;
  msg.width = static_cast<uint32_t>(pts.size());
  msg.is_bigendian = false;
  msg.is_dense = true;
  msg.point_step = 12;
  msg.row_step = msg.point_step * msg.width;

  msg.fields.resize(3);
  const char * names[3] = {"x", "y", "z"};
  for (int i = 0; i < 3; ++i) {
    msg.fields[i].name = names[i];
    msg.fields[i].offset = static_cast<uint32_t>(i * 4);
    msg.fields[i].datatype = sensor_msgs::PointField::FLOAT32;
    msg.fields[i].count = 1;
  }

  msg.data.resize(static_cast<size_t>(msg.row_step));
  if (!pts.empty()) {
    static_assert(sizeof(Point3D) == 12, "Point3D must be tightly packed 12 bytes");
    std::memcpy(msg.data.data(), pts.data(), pts.size() * sizeof(Point3D));
  }
  return msg;
}

}  // namespace

class CloudMergerNode
{
public:
  CloudMergerNode()
  : private_nh_("~")
  {

    robots_ = private_nh_.param<std::vector<std::string>>("robots", std::vector<std::string>{"robot1", "robot2"});
    world_frame_ = private_nh_.param<std::string>("world_frame", "world");
    const std::string output_topic = private_nh_.param<std::string>("output_topic", "/points_merged");
    tf_timeout_ = private_nh_.param<double>("tf_timeout", 0.05);
    max_tf_skew_ = private_nh_.param<double>("max_tf_skew", 0.15);

    params_.voxel_size = private_nh_.param<double>("voxel_size", 0.02);
    params_.min_z = private_nh_.param<double>("min_z", 0.05);
    params_.max_z = private_nh_.param<double>("max_z", 3.0);
    params_.min_range = private_nh_.param<double>("min_range", 0.10);
    params_.max_range = private_nh_.param<double>("max_range", 12.0);
    params_.footprint_x_min = private_nh_.param<double>("footprint_x_min", -0.22);
    params_.footprint_x_max = private_nh_.param<double>("footprint_x_max", 0.22);
    params_.footprint_y_min = private_nh_.param<double>("footprint_y_min", -0.18);
    params_.footprint_y_max = private_nh_.param<double>("footprint_y_max", 0.18);
    params_.footprint_z_max = private_nh_.param<double>("footprint_z_max", 0.05);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(ros::Duration(30.0));
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    for (const auto & r : robots_) {
      const std::string ns = strip_leading_slash(r);
      const std::string topic = "/" + ns + "/points";
      subs_.push_back(
        nh_.subscribe<sensor_msgs::PointCloud2>(
          topic, 2,
          [this, ns](const sensor_msgs::PointCloud2::ConstPtr msg) {
            std::lock_guard<std::mutex> lock(mutex_);
            latest_[ns] = msg;
          }));
      ROS_INFO("Subscribing to %s", topic.c_str());
    }

    pub_ = nh_.advertise<sensor_msgs::PointCloud2>(output_topic, 5);

    const double rate = std::max(0.2, private_nh_.param<double>("publish_rate", 2.0));
    timer_ = nh_.createWallTimer(
      ros::WallDuration(1.0 / rate),
      [this](const ros::WallTimerEvent &) { publish_merged(); });

    ROS_INFO("C++ CloudMergerNode active for %zu robot(s) -> %s (voxel=%.3fm, rate=%.1fHz)",
      robots_.size(), output_topic.c_str(), params_.voxel_size, rate);
  }

private:
  struct AcceptedPose
  {
    double stamp_sec{0.0};
    double x{0.0};
    double y{0.0};
    bool valid{false};
  };

  std::string normalized_frame(const std::string & robot, const std::string & raw_frame) const
  {
    const std::string frame = strip_leading_slash(raw_frame);
    if (frame == world_frame_ || frame.rfind(robot + "/", 0) == 0) {
      return frame;
    }
    return robot + "/" + frame;
  }

  void publish_merged()
  {
    std::vector<std::pair<std::string, sensor_msgs::PointCloud2::ConstPtr>> batch;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (const auto & r : robots_) {
        const std::string ns = strip_leading_slash(r);
        auto it = latest_.find(ns);
        if (it != latest_.end() && it->second) {
          batch.emplace_back(ns, it->second);
        }
      }
    }
    if (batch.empty()) {
      return;
    }

    std::vector<Point3D> merged;
    std::vector<Point3D> raw_buf;

    for (const auto & [robot, msg] : batch) {
      if (!extract_xyz_float32(*msg, raw_buf) || raw_buf.empty()) {
        continue;
      }

      const std::string src_frame = normalized_frame(robot, msg->header.frame_id);
      const bool has_stamp = (msg->header.stamp.sec != 0 || msg->header.stamp.nsec != 0);
      geometry_msgs::TransformStamped tf_msg;
      bool got_tf = false;
      bool used_latest = false;

      const ros::Time lookup_time = msg->header.stamp;

      try {
        tf_msg = tf_buffer_->lookupTransform(
          world_frame_, src_frame, lookup_time, ros::Duration(tf_timeout_));
        got_tf = true;
      } catch (const tf2::TransformException &) {
        if (has_stamp) {
          try {
            tf_msg = tf_buffer_->lookupTransform(
              world_frame_, src_frame, ros::Time(0));
            got_tf = true;
            used_latest = true;
          } catch (const tf2::TransformException & exc) {
            ROS_WARN_THROTTLE(5.0,
              "TF %s -> %s unavailable: %s", world_frame_.c_str(), src_frame.c_str(), exc.what());
          }
        }
      }
      if (!got_tf) {
        continue;
      }

      const double cloud_sec =
        static_cast<double>(msg->header.stamp.sec) +
        static_cast<double>(msg->header.stamp.nsec) * 1e-9;

      if (used_latest && has_stamp) {
        const double tf_sec =
          static_cast<double>(tf_msg.header.stamp.sec) +
          static_cast<double>(tf_msg.header.stamp.nsec) * 1e-9;
        const double skew = std::abs(tf_sec - cloud_sec);
        if (skew > max_tf_skew_) {
          ROS_WARN_THROTTLE(2.0,
            "%s: dropping cloud (TF skew %.2fs > %.2fs)",
            robot.c_str(), skew, max_tf_skew_);
          continue;
        }
      }

      const auto & t = tf_msg.transform.translation;
      if (has_stamp) {
        auto & prev = accepted_poses_[robot];
        if (prev.valid) {
          const double dist = std::hypot(t.x - prev.x, t.y - prev.y);
          if (pose_is_discontinuous(
              cloud_sec - prev.stamp_sec, dist,
              params_.max_robot_speed_mps, params_.pose_step_margin_m))
          {
            ROS_WARN_THROTTLE(2.0,
              "%s: dropping cloud, pose jumped %.2fm in %.2fs",
              robot.c_str(), dist, cloud_sec - prev.stamp_sec);
            continue;
          }
        }
        prev = {cloud_sec, t.x, t.y, true};
      }

      const auto & q = tf_msg.transform.rotation;
      const SE3Transform se3 = SE3Transform::from_quat_trans(q.x, q.y, q.z, q.w, t.x, t.y, t.z);
      auto filtered = filter_and_transform_cloud(raw_buf, se3, params_);
      merged.insert(merged.end(), filtered.begin(), filtered.end());
    }

    if (merged.empty()) {
      return;
    }

    const auto downsampled = voxel_downsample_points(merged, params_.voxel_size);
    if (downsampled.empty()) {
      return;
    }
    pub_.publish(make_xyz32_cloud(downsampled, world_frame_, ros::Time::now()));
  }

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  std::mutex mutex_;
  std::vector<std::string> robots_;
  std::string world_frame_;
  double tf_timeout_{0.05};
  double max_tf_skew_{0.15};
  CloudFilterParams params_{};

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::vector<ros::Subscriber> subs_;
  std::unordered_map<std::string, sensor_msgs::PointCloud2::ConstPtr> latest_;
  std::unordered_map<std::string, AcceptedPose> accepted_poses_;
  ros::Publisher pub_;
  ros::TimerBase::ConstPtr timer_;
};

}  // namespace se2_map_merge

int main(int argc, char ** argv)
{
  ros::init(argc, argv, "cloud_merger_node");
  se2_map_merge::CloudMergerNode node;
  ros::spin();
  return 0;
}
