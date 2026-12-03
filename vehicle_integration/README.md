# 将课程探索算法接入 CAV 实车控制器

本次一实一虚实验使用车队已有的轨迹跟踪器。把本目录拷到车机，入口见 [一键双车](一键双车.md)。

这份适配包由 `simple_traj_ws.zip` 的 ROS 1 消息与 C++ 控制器、两个跨版本适配节点和 ROS 2 单车启动入口组成。ROS 2 继续运行课程仓库的协调器、SLAM 和 Nav2。ROS 1 节点按照真实车辆的最新状态，生成每点间隔 0.04 秒的局部圆弧轨迹，控制器以 50 Hz 发布车速、前轮转角、挡位与线控使能。单车预览入口输出到预览话题。

本版直接基于巡检分支提交 `07b1d32e`。适配包附带同版协调器、C++ 几何模块和地图融合节点。[上游固定版本](https://github.com/Craphean/ROS2-Navigation/tree/07b1d32e21000d4538b06669213d747669942527)

## 双车实验入口

车端驱动和已有轨迹跟踪器就绪后，在本目录运行 `bash start_hybrid.sh`（默认 quick 模式） 即可自动读取车态、固定 TF 和已保存的标定。首次运行也无需输入。缺少必要的实测数据时，脚本列出缺项并在发布轨迹前退出。两车由巡检协调器分配目标，实车的轨迹发到 ROS 1 的 `/PlanedPath`。已有跟踪器负责发布 `/Control`。

一实一虚与双虚拟车共用新的双车启动入口，包内附固定版本课程协调器。双车同步、场地填写、运行命令和在线验收见 [双车运行说明](hybrid/运行说明.md)。上车前先按 [场地采集与评分](hybrid/场地采集与评分.md) 确认现场模型和独立评估基准。

## 系统接线

| 接口 | 由谁提供，送到哪里 |
|---|---|
| ROS 1 `/VehicleState`，`cav_msgs/VehicleState` | 车端驱动提供。需要持续更新的 Unix/ROS 秒时间戳、米制 x/y、弧度航向、车体系速度、yaw_rate 和真实轴距。车体 X 向前、Y 向左，正转角向左。 |
| ROS 2 `/robot1/scan`，`sensor_msgs/msg/LaserScan` | 真实雷达或三维扫描转换节点提供，时间与车辆状态对齐。激光帧到车体的实测外参发到 `/robot1/tf_static`。底盘、雷达驱动和标定由车辆提供。 |
| ROS 2 `/robot1/odom`、`/robot1/tf` | 默认由适配包用实际车辆状态生成；`odom → base_footprint` 的车体参考点为后轴中心。SLAM 根据雷达生成 `map → odom`。若车端已有这两项，启动时设 `publish_odom:=false`，由同一来源负责位置与 TF。 |
| ROS 2 `/robot1/navigate_to_pose`、`/robot1/navigate_through_poses` | 现有协调器发送单点或多点任务。真实里程计进入 Nav2 后，由 Nav2 返回进度、到达、取消或失败。 |
| ROS 2 `/robot1/cav/cmd_vel`，`geometry_msgs/msg/TwistStamped` | 配置生成器把 Nav2 碰撞监控器的最终输出移到这个专用话题。消息给出前向速度 v 和角速度 ω。 |
| ROS 1 `/robot1/cav/PlanedPath`、`/robot1/cav/VehicleState` | 适配器把可执行命令转换成后轴坐标下的短轨迹，同时发布同一参考点的状态。有效轨迹的曲率为 ω/v，控制器计算前轮角 atan(轴距 × 曲率)。 |
| ROS 1 `/robot1/cav/control_preview` 或 `/Control` | 两者均为原包的 `cav_msgs/Control`。预览时记录输出；现场接入选择 `/Control`，经独立输出节点解锁后由真实底盘驱动执行。 |

两个 Python 适配进程应运行在**同一个 Linux 内核、相同数字 UID**，分别使用 ROS 1 和 ROS 2 的 Python。它们通过私有 Unix 套接字交换少量数据，无需编译跨发行版的自定义消息桥。两个容器需把同一宿主目录以同一路径挂载，均设置环境变量 `CAV_LINK_DIR` 指向该目录（权限 0700）。车辆驱动或算法其他节点可以通过各自的 ROS 网络运行在别的机器。真实系统使用统一墙钟，禁用 Gazebo 时钟。单车入口需要外部提供 ROS 2 雷达；一键双车入口另有原始点云到 ROS 2 扫描的桥。

## 在 Linux 上编译 ROS 1 侧

以下命令假设适配包解压到家目录，课程仓库位于 `~/ROS2-Navigation`。在每个终端设置用到的路径变量；ROS 1 与 ROS 2 分别使用各自的终端和环境。ROS 1 以 Noetic、Python 3、catkin 和支持 C++17 的编译器为例。

```bash
export CAV_KIT="$HOME/vehicle_integration"
source /opt/ros/noetic/setup.bash
cd "$CAV_KIT/ros1_ws"
catkin_make
source devel/setup.bash
rospack find cav_control
```

`rospack find` 应显示本适配包里的控制器。它包含新增的低速圆弧跟踪模式。在这个模式中，Nav2 负责闭环横向决策，C++ 控制器执行带符号曲率、执行车速限制、检查数据新鲜度。原包的固定直线/正弦入口继续使用原来的 Pure Pursuit。实车模式对零速度、超范围转向、原地旋转、倒车、状态或命令超过 0.25 秒都输出零目标速度。底盘对零速度的制动效果、控制进程退出后的底盘级超时停车，需要现场确认；预览消息沿用原控制器的使能位，实车输出另由 `cav_drive_gate` 检查接管与使能反馈。

## 配置几何和 ROS 2

ROS 2 端需要已可运行课程协调器的环境，以及 nav2_bringup、Nav2 MPPI、Smac Hybrid、Collision Monitor、slam_toolbox、tf2_msgs 和 PyYAML。在运行车端 Nav2 的**目标环境**执行生成器，它会写入两棵行为树的本机绝对路径。路径规划使用前进 Dubins 曲线，局部控制使用 Ackermann 模型。单点和多点任务均支持重规划，规划或跟踪失败会反馈给协调器。

下面的数值仅供生成预览配置。1 米轴距与 0.8 米车宽取自随包模拟车；前后悬距离与转角是示例。现场按车辆实测填写。各距离相对后轴中心，`front`、`rear` 均填正的外缘距离；`half-width` 是半车宽。转角使用**前轮最大可用角的弧度值**，速度单位 m/s。选择的速度还应满足实际停车距离与雷达量程。

```bash
export CAV_KIT="$HOME/vehicle_integration"
export COURSE_REPO="$HOME/ROS2-Navigation"
source /opt/ros/lyrical/setup.bash
# 若课程依赖通过 colcon 构建，在本终端 source 该工作区的 install/setup.bash
python3 "$CAV_KIT/nav2/configure.py" \
  "$COURSE_REPO/config/nav2_multirobot_slam_params.yaml" "$HOME/cav-vehicle.yaml" \
  --wheelbase 1.0 --max-angle 0.40 --speed 0.40 --front 1.25 --rear 0.35 --half-width 0.40 --stop-margin "${STOP_MARGIN:?填入实测停车净空}"
```

检查 `/VehicleState` 的定位参考点。若消息给后轴中心，`ref_x:=0 ref_y:=0`。若给位于后轴前方 0.50 m 的中心点，设 `ref_x:=0.50 ref_y:=0`。它们表示定位点相对于后轴的车体坐标，桥会同时修正位置和线速度。供 Nav2 使用的车体 TF 必须与此参考点一致。默认将首个有效位置和朝向定为局部里程原点，运行中重启里程计桥时应重置该次 SLAM 会话。状态坐标应连续，若 RTK 或 SLAM 输出会跳变，使用连续里程计进入 Nav2。

## 预览启动和录数

1. 启动车端状态和雷达驱动，核对状态样例、频率与坐标。雷达驱动应在 ROS 2 提供 `/robot1/scan`。在 `/robot1/tf_static` 提供真实的 `base_footprint → base_link → 雷达帧` 标定，帧 ID 在各车自己的 TF 话题内使用无前缀的名字。二维建图需要真实扫描；只有压缩包时可以做接口和控制回放。
2. 在前面已编译并 source 的 **ROS 1 终端**启动预览。与生成 Nav2 配置时使用相同速度和转向上限，确保状态反馈里的轴距也一致。

```bash
roslaunch cav_control nav2_vehicle.launch max_speed:=0.40 max_angle:=0.40 ref_x:=0.0 ref_y:=0.0
```

3. 在 **ROS 2 终端**启动单车探索。这个入口会启动 ROS 2 适配器、单车地图与 TF 转接、Nav2 和 SLAM，指定 `explore:=true` 时再启动课程协调器，默认选 `robot1`。单车模式将该车的地图原点作为 world。需要三维评分时安装 `octomap_server`，接入传感器坐标系中的 `/robot1/points`（PointCloud2，需真实外参和去车身回波），加 `use_3d_gain:=true cloud_range:=12.0`。将示例量程换成实际有效量程。该入口另起 OctoMap，直接从雷达位置投射射线，用局部 map 下的 `/octomap_point_cloud_centers` 供协调器计算收益；单车实验中 map 与 world 的坐标值相同。三维实验录包时加上这两个点云话题。

```bash
ros2 launch "$CAV_KIT/nav2/single_vehicle.launch.py" \
  course:="$COURSE_REPO" vehicle_params:="$HOME/cav-vehicle.yaml"
```

4. 核对数据。预览时用人工驾驶短距离直行、缓弯，观察里程计和地图是否随真车更新，车辆左转时航向应增加。预览只给出候选控制输出，车辆运动仍由现场驾驶产生。ROS 1 和 ROS 2 分别记录。

```bash
# ROS 1
rostopic info /VehicleState
rostopic echo -n 1 /robot1/cav/control_preview
rosbag record -O cav-preview.bag /VehicleState /robot1/cav/VehicleState /robot1/cav/PlanedPath /robot1/cav/control_preview
```

```bash
# ROS 2
ros2 topic hz /robot1/scan
ros2 topic info -v /robot1/cav/cmd_vel
ros2 action info /robot1/navigate_to_pose
ros2 bag record -o cav-nav /robot1/scan /robot1/odom /robot1/tf /robot1/tf_static /map /robot1/exploration_goal /robot1/plan /robot1/cav/cmd_vel /exploration/markers
```

5. [首次上车](首次上车.md) 给出了两个只读检查、实车输出启动参数、解锁条件和现场验收步骤。单车导航默认等待操作者给目标，完成单目标验收后显式设置 `explore:=true` 启用协调器。

## 验收和故障定位

- **有目标，车不动。** 依次检查 Nav2 action、`/robot1/cav/cmd_vel`、`/robot1/cav/PlanedPath.Go`、`control_preview` 或 `/Control.speed_cmd`。当状态或命令过期、请求倒车或超出实车转角时，短轨迹会发停止。两端必须运行在同一 Linux 内核、同一 UID 并可见同一个套接字目录。
- **有轨迹，地图不动。** 检查雷达帧、`/robot1/tf` 的 `map → odom → base_footprint`、静态外参和时间戳。高层任务完成要由 Nav2 根据实际位姿确认。
- **停车验收。** 在预览模式验证 Nav2 到达、取消和障碍停车后的零速；分别中断速度来源、状态来源，确认连续发零速。在可控现场条件下记录速度指令归零到实车静止的时间和距离。执行机构要在整个控制器失联时能独立停车。
- **一实一虚。** 使用双车启动入口 `hybrid/hybrid.launch.py` 的 `mode:=hybrid`，由它统一启动两车的导航、地图合并和协调器。单车入口用于单车验证，两种入口分轮运行。

## 已做的验证

```bash
cd "$CAV_KIT"
python3 -B -m unittest discover -v -s tests
python3 -B tests/controller_replay.py
```

第一条执行几何、跨进程套接字接口和停车回归；第二条从随包 .msg 生成测试用类型，编译本包实际 C++ 控制主循环并回放输入，只替换 ROS 通信层。另用自行车运动学模型把 C++ 输出反馈为下一步车辆状态，检查低速弯行、途中零速保持、恢复以及测试目标附近停车。该回放使用测试目标发生器。ROS 节点的发现、Nav2 action 生命周期、真实雷达/底盘和停车距离须在目标环境验证。
