# Noetic 巡检 Web 控制台

先在仿真终端运行 `WORLD=mine EXPLORATION_MODE=off ./scripts/tb3_multi_explore_slam.sh`，再运行 `CONSOLE_TOKEN=your-token ./scripts/console.sh`。两端使用同一个 ROS master。控制台使用系统 Python 3.8 建立虚拟环境并共用系统 ROS Python 包。

- 默认访问 `http://127.0.0.1:8080`。可用 `CONSOLE_HOST`、`CONSOLE_PORT` 和 `CONSOLE_ROBOTS` 调整地址及机器人命名空间。
- 任务航点发送给 `/robotN/move_base`。地图和扫描分别取自 `/map` 和 `/robotN/scan`，相机订阅 `/robotN/camera/image_raw`。
- Gazebo 自由视角通过 `/gazebo/spawn_sdf_model`、`/gazebo/set_model_state` 和 `/gazebo/delete_model` 控制，图像发布到 `/preview_cam/image`。
- 遥控通过 `/robotN/velocity_gate/autonomous` 切换速度来源，并向 `/robotN/teleop_cmd_vel` 发布命令。手动输入超过 300 ms 时停止。网页急停会设立探索暂停、取消导航并停止速度输出。
- 自主探索由控制台管理时，在仿真页选择手动模式起栈，然后从页面启动协调器。外部已运行的协调器可通过 `/exploration/halt` 暂停。

上述网页遥控和急停针对本仓库的 Gazebo 仿真。CAV 硬件的使能和独立急停见实车文档。
