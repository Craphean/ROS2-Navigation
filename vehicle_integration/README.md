# Noetic CAV 实车接入

本目录的实车、虚拟车、建图、轨迹转换和底盘控制均运行在同一个 ROS Noetic master，现场使用 Unix 时间。CAV 消息类型和 MD5 仍与课程控制器一致。实车只需要原有 `/VehicleState` 和点云输入，一键入口用标定值投影为 `/robot1/scan`。

```bash
cd vehicle_integration
./vehicle.sh build
cp vehicle.env.example vehicle.env
bash start_hybrid.sh --check-inputs vehicle.env
```

在 `vehicle.env` 中填入实测轴距、车身尺寸、参考点偏移、限速、转向角和雷达外参。现场场地图和 `SITE_REFERENCE` 的制作方法见 [场地采集与评分](hybrid/场地采集与评分.md)。

## 双车模式

```bash
bash start_hybrid.sh preview vehicle.env
bash start_hybrid.sh --publish-path vehicle.env
```

`preview` 启动手动目标的预览链路。`--publish-path` 启动自主探索并向既有比赛工程的 `/PlanedPath` 发布轨迹。若使用 `--auto`，本地 CAV 控制器和底盘门控一起启动，初始为软件未使能。上车实测顺序、使能和停机命令见 [首次上车](首次上车.md)。

## 单车模式

车辆和 `move_base` 分别在两个终端启动，两个终端都使用同一份 Noetic 环境。此入口要求已有 `/robot1/scan` 和可解析到 `robot1/base_footprint` 的激光 TF。

```bash
./vehicle.sh preview vehicle.env
./vehicle.sh nav vehicle.env
./vehicle.sh check-nav vehicle.env
```

`VehicleState` 生成后轴坐标系下的里程计。`move_base` 的速度先经过时效及激光门控，再转成 `TwistStamped`。轨迹适配层验证时间、速度和转角，最后产出原有 `cav_msgs/PlanedPath`。预览链路发布 `/robot1/cav/control_preview`。
