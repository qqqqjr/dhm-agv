# auto_dock_vision

V 形充电桩识别包（仅感知，不发控制）。

订阅 `/scan` -> 识别 V 形凹槽 -> 发布
- `dock_pose` (`auto_dock_vision/DockPose`): 顶点/轴方向/半角/半角点/置信度
- `dock_viz` (`visualization_msgs/MarkerArray`): RViz 可视化

## 编译

```bash
cd ~/agv_robot
colcon build --packages-select auto_dock_vision --symlink-install
source install/setup.bash
```

## 运行

```bash
# 默认参数
ros2 run auto_dock_vision dock_viz.py
# 或
ros2 launch auto_dock_vision dock_viz.launch.py

# 调参示例: 缩小范围 / 改变对称容差 / 半角点距离
ros2 run auto_dock_vision dock_viz.py --ros-args \
  -p max_range:=1.2 -p arm_pick_dist:=0.25 -p sym_tol_deg:=10.0
```

## 关键参数

| 参数 | 默认 | 说明 |
|---|---|---|
| `scan_topic` | `/scan` | 输入激光 |
| `max_range` | 1.5 m | V 形识别最大距离 |
| `min_range` | 0.05 m | 过滤太近的杂点 |
| `front_min_deg` / `front_max_deg` | -90 / 90 | 前方扇形范围 |
| `min_points` | 5 | 一段最少点数 |
| `max_angle_gap_deg` | 8 | 段切分角度跳变 |
| `max_range_gap` | 0.10 m | 段切分距离跳变 |
| `curvature_split_deg` | 20 | 段内曲率切分 (防 V 两翼被并段) |
| `line_inlier_thresh_m` | 0.025 | TLS inlier 距直线容差 |
| `min_inlier_ratio` | 0.65 | 段最少 inlier 比例 |
| `min_arm_length` | 0.10 m | V 臂最短 |
| `max_arm_length` | 0.80 m | V 臂最长 |
| `min_half_angle_deg` | 8 | V 半角最小 |
| `max_half_angle_deg` | 45 | V 半角最大 |
| `sym_tol_deg` | 8 | 两翼方向关于轴对称容差 |
| `apex_min_dist` | 0.15 m | 顶点距机器人最小 |
| `apex_max_dist` | 1.5 m | 顶点距机器人最大 |
| `arm_pick_dist` | 0.30 m | 半角点取自顶点沿臂走多远 |
| `viz_rate` | 10 Hz | 可视化频率 |

## 话题

- 输入: `/scan` (`sensor_msgs/LaserScan`)
- 输出:
  - `dock_pose` (`auto_dock_vision/DockPose`)
  - `dock_viz` (`visualization_msgs/MarkerArray`)

## RViz 显示

`Add -> MarkerArray`, topic 选 `dock_viz`. 期望看到:
- **蓝色 LINE_LIST**: 两条 V 边线 (顶点 -> 半角点)
- **青蓝色 LINE_STRIP**: 中线 (顶点沿轴向)
- **红色球**: 顶点
- **青蓝色小球**: 半角点
- **绿色 POINTS**: 两段 inlier 点云
- **白色文字**: `apex d=... m | half=... deg | conf=...`