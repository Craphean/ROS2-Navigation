# 巡检版本与实车接口

本分支直接从 Craphean/ROS2-Navigation 的 `feat/mine-inspection-console` 提交 `07b1d32e21000d4538b06669213d747669942527` 派生。上层目录保留完整课程仓库。拷贝实车包时，`course/src` 里的 hier_explore_core、se2_map_merge、两个 scripts 入口和四份 YAML 让实车目录也能单独部署。以上源码与该提交逐文件一致。[上游提交](https://github.com/Craphean/ROS2-Navigation/commit/07b1d32e21000d4538b06669213d747669942527)

| 已对照的资料 | 使用的接口和约定 |
|---|---|
| 单独发来的 VehicleState、PlanedPath、Point、RefPoint 四个 msg | 所有字段名、类型和顺序与实车包一致。PlanedPath 的数组元素是 Point，包含 t、x、y、v、heading、cr。RefPoint 另有左右宽度。 |
| simple_traj_ws 的 cav_msgs、cav_fixed_traj_pub、cav_control 和项目说明 | 核对全部九份消息。控制器从原始 VehicleState 读取 x/y、heading，并在同一米制坐标系查找最近轨迹点。全局路径的 ROS 1 MD5 为 c81ebe469d3c8540c20f292a56d467d8。 |
| cav_ros_ws_fr_class 的 cav_msgs、cav_bywire_fr | 该包提供三份与课程相同的消息。驱动接收 Control。轨迹的消费者是独立的 cav_control。 |
| RSHELIOS 的 config.yaml、doc/howto 及 20:31:40 实测 bag | /rslidar_points 为 sensor_msgs/PointCloud2，原点为 laser_link，使用系统时钟。包内 /VehicleState 的 MD5 为 66d93e01fe7d910289d2565124742db5。 |
| 巡检版的 coordinator、Nav2、地图融合源码和配置 | 共享地图通过 /map 和各车 /shared_map 分发。车端用真实墙钟，现场禁行区按共同起点固定，两张局部地图在这一场地配置下固定配准。实车点云投影为 scan。虚拟队友不写进实车障碍层，避免两车同起点时封住起步区，仍由同一协调器调度目标与走廊让行。 |

现场输入、课程原跟踪器的低速阈值和本次启动命令见[一键双车](../一键双车.md)。
