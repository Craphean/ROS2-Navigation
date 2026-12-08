# ROS Noetic 多机器人导航与巡检

目标环境为 **Ubuntu 20.04、ROS Noetic、系统 Python 3.8、Gazebo Classic 11**。工作区用 catkin 原生构建。仿真使用 GMapping、AMCL、`move_base`、SE(2) 地图合并和 OctoMap。Lite-HMRE 的前沿、分层调度、退化门控、点云增益和多机避让继续使用本仓库的算法。

## 依赖与构建

在已安装 ROS Noetic 并配置软件源的 Ubuntu 主机上执行。

```bash
sudo apt update
sudo apt install -y build-essential cmake python3-dev python3-venv pybind11-dev \
  python3-numpy python3-scipy python3-opencv python3-yaml python3-psutil python3-pil \
  ros-noetic-ros-base ros-noetic-xacro ros-noetic-gazebo-ros-pkgs \
  ros-noetic-navigation ros-noetic-slam-gmapping ros-noetic-robot-localization \
  ros-noetic-octomap-server ros-noetic-explore-lite ros-noetic-multirobot-map-merge \
  ros-noetic-teb-local-planner ros-noetic-rviz xvfb

source /opt/ros/noetic/setup.bash
catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3 -DPython3_EXECUTABLE=/usr/bin/python3
source devel/setup.bash
```

首次上车还需编译 CAV 消息和控制器，见 [实车接入](vehicle_integration/README.md)。`vehicle_integration/ros1_ws` 是独立 catkin 工作区。

## 仿真

从仓库根目录运行，结束时在启动终端按 Ctrl+C。

```bash
./scripts/tb3_nav_gazebo.sh
./scripts/tb3_slam_gazebo.sh
./scripts/tb3_explore_slam.sh
WORLD=mine ./scripts/tb3_multi_explore_slam.sh
```

- `WORLD` 支持 `sandbox`、`empty`、`mine`、`house`、`hospital`、`warehouse`、`depot`、`cmu_indoor` 和 `cmu_tunnel`，也可传入 Classic SDF 路径。矿井可离线启动。医院和住宅的家具用 `./scripts/download_fuel_models.sh` 缓存，CMU 的网格用 `python3 scripts/fetch_cmu_worlds.py` 获取。
- `tb4_*.sh` 默认使用仓库内的 Classic 仓库场景。现有 TB3/TB4 快捷入口共用一个带 2D/3D 激光及相机的 Classic 差速模型。仓库和 Depot 是重新搭建的 Classic 场景，使用随附的新地图。对应实验应重新生成真值。
- `NUM_ROBOTS=1..4`、`SPAWN_SEED`、`USE_GT_ODOM=true`、`HEADLESS=False`、`USE_RVIZ=True`、`USE_3D=false` 和 `ABLATION_PROFILE` 可从环境指定。`EXPLORATION_MODE=legacy` 使用 Noetic explore_lite。`EXPLORATION_MODE=off` 只启动导航与建图。
- 控制器默认使用 DWA，实车使用 TEB。多航点由 actionlib 依次下发给 `move_base`。各机器人使用全局 TF 话题和独立的 `robotN/map`、`robotN/odom` 和 `robotN/base_footprint` 帧。
- 自定义已知地图可用 `./scripts/tb3_nav_gazebo.sh /path/to/map.yaml --initial-x 2 --initial-y 1`。RViz 的目标工具把话题设为 `/robot1/move_base_simple/goal`，定位工具设为 `/robot1/initialpose`。

```bash
rostopic list
rostopic echo -n 1 /robot1/scan/header
rostopic echo -n 1 /map/header
rosrun tf2_ros tf2_echo world robot1/base_footprint
rosrun map_server map_saver -f maps/mine_2d map:=/map
rosrun octomap_server octomap_saver -f maps/mine.bt
python3 scripts/save_cloud_pcd.py --topic /octomap_point_cloud_centers --output maps/mine.pcd
```

## 控制台与评测

控制台启动前先运行仿真，或先单独启动 `roscore` 并在仿真专用 master 上执行 `rosparam set /use_sim_time true`。

```bash
CONSOLE_TOKEN='your-token' ./scripts/console.sh
```

访问 [本机巡检控制台](http://127.0.0.1:8080)。地图、融合点云、机器人视频、Gazebo 自由视角、任务和遥控共用该 Noetic master。详见 [控制台](docs/console.md) 与 [3D 建图](docs/3d_mapping_plan.md)。

```bash
python3 scripts/generate_all_gt_maps.py --worlds mine
python3 -m hier_explore_bench.run_benchmark --worlds mine --profiles e1_2d full --seeds 0 --num-robots 2
```

M-TARE 单独评测前，先在 Noetic 工作区安装并构建 CMU 的 M-TARE 和 AEDE，然后安装 `ros-noetic-fkie-master-discovery` 与 `ros-noetic-fkie-master-sync`，再运行 `python3 scripts/run_mtare_benchmark.py --worlds cmu_indoor --seeds 0`。评测脚本用两个本地 ROS master 和 FKIE 同步队友协议话题。CMU 依赖的源码和世界资源由上游提供。[CMU M-TARE](https://github.com/caochao39/mtare_planner/tree/noetic) · [FKIE Multimaster](https://fkie.github.io/multimaster_fkie/index.html)

## 离线验证

```bash
PYTHONPATH=scripts:src/hier_explore_core:src/hier_explore_bringup:src/hier_explore_bench \
  python3 -m pytest -q --import-mode=importlib
```

Ubuntu 上推荐先构建工作区，以便 Python 测试加载 `_geom_kernel`。CAV 的 ROS 回环测试在仿真和实车连接都关闭时运行 `rostest cav_control chassis_loopback.test`。
