# Noetic CAV 实车接入

本目录的实车、虚拟车、建图、轨迹转换和底盘控制均运行在同一个 ROS Noetic master，现场使用 Unix 时间。CAV 消息类型和 MD5 仍与课程控制器一致。实车只需要原有 `/VehicleState` 和点云输入，一键入口用标定值投影为 `/robot1/scan`。

## 首次配置和检查

以下命令在 `vehicle_integration` 目录执行，依赖安装见仓库 README。首次部署可以用 `bash vehicle_field.sh prepare`，按顺序完成编译、交互配置和虚拟双车启动检查。依赖尚未安装时运行 `bash vehicle_field.sh prepare --install-deps`。

| 操作 | 命令 | 行为 |
|---|---|---|
| 安装依赖 | `bash vehicle_field.sh deps` | 使用 apt 安装项目依赖，沿用车载机现有的 Ubuntu 和 Noetic 软件源 |
| 编译 | `bash vehicle_field.sh build` | 用系统 Python 3.8 构建导航和车辆两个工作区 |
| 实车配置 | `bash vehicle_field.sh setup` | 以随附的 YHS 配置为起点，按提示输入现场测量值，校验后生成 `vehicle.env` |
| 虚拟双车启动检查 | `bash vehicle_field.sh smoke` | 创建独立本机 ROS master，启动两辆虚拟车，检查扫描、里程计、共享地图、TF 和导航并自动退出 |
| 实车预检查 | `bash vehicle_field.sh check` | 校验配置和真实启动图，检查现有 ROS master、消息定义、传感器采集时间和预览话题冲突 |
| 一实一虚预览 | `bash vehicle_field.sh preview` | 通过预检查后启动手动目标预览 |

非 YHS 车辆使用 `bash vehicle_field.sh setup --profile custom`。修改已经存在的配置使用 `bash vehicle_field.sh setup --edit`。虚拟双车检查无需车载驱动或 `vehicle.env`，它不派发导航目标。实车预检查前应启动现场的 ROS master、车辆状态和雷达驱动，保持车辆静止。它仅读取现场输入，不启动底盘节点或发布速度命令。启动失败时根据终端第一条错误处理；虚拟双车检查还会输出日志路径。

场地地图和 `SITE_REFERENCE` 的制作方法见 [场地采集与评分](hybrid/场地采集与评分.md)。

## 双车探索

`bash start_hybrid.sh --publish-path vehicle.env` 启动自主探索并向既有比赛工程输出 `/PlanedPath`。若使用 `--auto`，本地 CAV 控制器和底盘门控一起启动，初始为软件未使能。使能和停机流程见 [首次上车](首次上车.md)。

## 单车模式

车辆和 `move_base` 分别在两个终端启动，两个终端都使用同一份 Noetic 环境。此入口要求已有 `/robot1/scan` 和可解析到 `robot1/base_footprint` 的激光 TF。

```bash
./vehicle.sh preview vehicle.env
./vehicle.sh nav vehicle.env
./vehicle.sh check-nav vehicle.env
```

`VehicleState` 生成后轴坐标系下的里程计。`move_base` 的速度先经过时效及激光门控，再转成 `TwistStamped`。轨迹适配层验证时间、速度和转角，最后产出原有 `cav_msgs/PlanedPath`。预览链路发布 `/robot1/cav/control_preview`。
