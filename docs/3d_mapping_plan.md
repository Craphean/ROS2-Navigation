# Noetic 双机与多机 3D 建图

```bash
WORLD=mine NUM_ROBOTS=2 ./scripts/tb3_multi_explore_slam.sh
```

每个 Classic 模型发布 `/robotN/scan`、`/robotN/odom`、`/robotN/points`。GMapping 提供机器人局部栅格，`se2_map_merge_node` 进行在线 SE(2) 配准、退化门控和全局融合，发布 `/map` 及重投影到各机器人坐标系的 `/robotN/shared_map`。C++ 点云合并节点用采集时刻的 TF 投影原始点云，再发布 `/points_merged`。OctoMap 直接处理带原始传感器坐标系的多车点云，因此射线起点来自各自传感器。

```bash
rosrun octomap_server octomap_saver -f maps/merged.bt
rosrun map_server map_saver -f maps/projected map:=/projected_map
python3 scripts/save_cloud_pcd.py --topic /octomap_point_cloud_centers --output maps/octomap.pcd
python3 scripts/export_merged_cloud.py --topic /points_merged --output maps/lidar.pcd
```

`ABLATION_PROFILE=full` 启用几何内核、LoS/FoV 残余观测与协同避让。`e1_2d`、`e2_3dgain`、`e3_hier`、`e4_geodesic`、`e5_deconflict`、`no_se2`、`no_phase_corr`、`no_degen_gate`、`no_shared_map` 等实验配置由 `hier_explore_bringup/profiles.py` 定义。`USE_CPP_CLOUD_MERGER=false` 可切到 Python 点云合并。另有 CURE、MMPF 和 Noetic explore_lite 对照。
