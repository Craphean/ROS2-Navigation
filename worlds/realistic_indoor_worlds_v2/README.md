# Realistic Indoor Test Worlds — v2

三张新场景采用可独立运行的 SDF / Xacro 文件；不需要修改原有 House 或 Hospital。

| 文件 | 规模 | 推荐 robot1 (x,y,yaw) | 推荐 robot2 (x,y,yaw) |
|---|---|---|---|
| M04_teaching_complex | 28 × 15 m，24 m 主走廊，8 个独立功能房间及大厅 | (-12,-0.5,0) | (-10.8,0.6,0) |
| M08_hotel_guest_floor | 26 × 14 m，22 m 主走廊，6 个客房及卫浴隔间、布草间、休息区和大厅 | (-11.5,-0.5,0) | (-10,0.5,0) |
| M09_research_office_loop | 24 × 18 m，双横廊、环形通路、10 个房间及两侧大厅 | (-10,-0.1,0) | (-7,-0.9,0) |

## Ubuntu 单独预览（不启动 Nav2）
将 `.sdf` 文件拖到 Ubuntu 桌面后：

```bash
source /opt/ros/lyrical/setup.bash
cd ~/Desktop
LIBGL_ALWAYS_SOFTWARE=1 QT_QPA_PLATFORM=xcb gz sim -v 3 M04_teaching_complex.sdf
```

## GitHub
将三个 `.sdf.xacro` 文件上传至团队仓库 `worlds/` 目录即可。M04 为上一版教学楼的升级版，采用不同文件名，不会直接覆盖旧文件。

## 可选在线家具模式
Xacro 默认使用内置多部件家具，完全不依赖 Fuel 资源。开启 `fuel_models:=true` 后，部分桌椅、书架、柜子及床替换成参考 house.sdf.xacro 中的 OpenRobotics 模型；其他家具仍保留。首次启动需要网络；Fuel 模型尺寸、碰撞体及本地缓存状态未经实测，在线模式必须重新验证通行间隙。

```bash
xacro M04_teaching_complex.sdf.xacro headless:=false fuel_models:=true > /tmp/m04fuel.sdf
LIBGL_ALWAYS_SOFTWARE=1 QT_QPA_PLATFORM=xcb gz sim -v 3 /tmp/m04fuel.sdf
```

已执行：XML 解析、条件分支结构检查、内置家具模式的二维保守占据栅格（5 cm 网格，0.22 m 净空）连通性检查，双车推荐起点和每个门洞处均属于同一连通分量。预览图根据模型几何绘制，不是 Gazebo 实测截图。未执行实际 Xacro 或 Gazebo 运行、在线模型下载与双车导航验证；墙高采用 1.5 m 剖视布局以便观察。
