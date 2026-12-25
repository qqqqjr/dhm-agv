# apriltag_ros

AprilTag 检测 + 回环校正，用于 AGV 完成任务回到起始点后校正它在 SLAM 地图上的位姿。

> 📖 **参数标定完整步骤见 [`docs/calibration_guide.md`](docs/calibration_guide.md)**
> （换 tag / 换位置后照着做一遍即可）

包含两个节点：

| 节点 | 用途 |
|---|---|
| `apriltag_detector_node.py` | 只检测 + 叠加可视化（调参、看效果） |
| `apriltag_localizer_node.py` | **PnP 解算 → 算出小车 map 位姿 → 校正 AMCL（回环校正）** |

## 1. 依赖

**只需要 OpenCV + NumPy**（ROS 环境一般自带），无需 pip 安装。

> 原库顶层依赖了 `loguru` / `matplotlib` / `scipy`，已改造为可选：
> `loguru` → 标准库 logging 等价实现；`matplotlib` / `scipy` → 延迟导入。

## 2. 编译

```bash
cd ~/agv_robot
colcon build --packages-select apriltag_ros --symlink-install
source install/setup.sh
```

> 从 Windows 改过脚本后若报 `exit code 127`，先转行尾：
> `sed -i 's/\r$//' ~/agv_robot/src/apriltag_ros/scripts/*.py`

## 3. 先单独看识别效果（可选）

```bash
ros2 launch ascamera run_ascamera.launch.py          # 终端1: 相机
ros2 launch apriltag_ros apriltag_view.launch.py     # 终端2: 检测+可视化
# 看到 "检出 1 个: id=0(hamming=0...)" 即正常
```

## 4. 回环校正怎么用

### 原理

你们车的 TF 是 `map → odom → base_link`，其中 **AMCL 负责发布 `map→odom`**。
所以只要给 AMCL 发 `/initialpose`（frame_id=`map`），它就会重新分布粒子，
小车在 SLAM 地图上的位姿随之更新 —— **不需要物理对准，也不需要移动小车**。

流程：看到起始点 tag → PnP 解算出此刻真实位姿 → 发给 AMCL → 地图位姿被校正。

### 第 1 步：填标定参数

编辑 `config/apriltag_localizer.yaml`，有 **3 项必填**：

| 参数 | 怎么来 |
|---|---|
| `tag_size` | 打印后用**尺子量**整个黑白方块的外框边长（米）。错 1% 距离就错 1% |
| `tag_position` | tag 中心在 map 下的 (x, y, z) |
| `cam_x/y/z` | 相机在 base_link 下的安装位置（x前 y左 z上） |

`cam_roll/pitch/yaw` 已按前视光学帧设好（`-90°, 0, -90°`），一般不用改；装歪了只调 `cam_pitch`。

### 第 2 步：先"只观察，不动 AMCL"

新手务必先这样跑，确认数值对再启用校正。

```bash
# 先把 config 里的 publish_initialpose 改成 false
ros2 launch ascamera run_ascamera.launch.py
ros2 launch apriltag_ros apriltag_localizer.launch.py
```

日志会持续打印（同时发布到 `~/reloc_debug`）：

```
观测位姿 x=0.021 y=-0.013 yaw=1.83° | 距tag 1.24m | 相对起始点偏差 2.5cm 1.83°
```

### 第 3 步：标定 tag_yaw（最容易错的一步）

把车摆到起始点位姿，对比**节点输出的 x/y/yaw** 与 **RViz/AMCL 里看到的实际位姿**：

- 若 yaw 差大约 90° / 180° / 270° → 把 `tag_yaw` 加上对应的 `1.5708 / 3.1416 / 4.7124`
- 若 x/y 差较大 → 微调 `tag_position`
- 反复直到两者基本吻合

### 第 4 步：启用校正

把 `publish_initialpose` 改回 `true`，重新编译启动。任务完成后调用：

```bash
ros2 service call /apriltag_localizer_node/relocalize std_srvs/srv/Trigger
```

返回 `success: True` 即已完成校正。你的任务管理节点（corridor_task_manager 等）
在任务结束时调用这个服务即可。

## 5. 话题与服务

| 名称 | 方向 | 类型 | 说明 |
|---|---|---|---|
| `/ascamera/camera_publisher/rgb0/image` | 订阅 | Image | 相机 RGB |
| `/ascamera/camera_publisher/rgb0/camera_info` | 订阅 | CameraInfo | 内参，PnP 要用 |
| `/ascamera/camera_publisher/depth0/image_raw` | 订阅 | Image | 深度（16UC1），用于剔除镜像假解 |
| `/initialpose` | 发布 | PoseWithCovarianceStamped | 触发 AMCL 重定位 |
| `~/reloc_debug` | 发布 | Float32MultiArray | `[x, y, yaw, 距离偏差, 角度偏差, 到tag距离]` |
| `~/relocalize` | 服务 | Trigger | 调用一次即执行一次校正 |
| `~/image_overlay` | 发布 | Image | （detector 节点）可视化图 |

## 6. 安全保护

节点内置三道保险，防止误校正把定位搞炸：

1. `max_align_error`（默认 1.0 m）：离起始点太远就拒绝校正
2. **深度校验**：PnP 解算距离与深度实测不符则判定为镜像假解，直接丢弃
3. `latest_stamp` 过期检查：观测数据超过 2 秒就拒绝用旧数据校正

另外强烈建议首次上线时把 `publish_initialpose` 设为 `false`，观察数值稳定后再打开。

## 7. 排查

| 现象 | 处理 |
|---|---|
| 一直"未检出目标 tag" | 调小 `minarea`（如 100）；确认 target_tag_id 对；检查距离 1~1.5m、正对、光照 |
| 检出但"位姿解算失败" | 深度校验没过 → 调大 `depth_tolerance`；或确认 tag_size 填对了 |
| 解出的距离明显不对 | 99% 是 `tag_size` 没量对（打印被缩放了） |
| yaw 差 90/180/270 度 | 调 `tag_yaw`（见第 3 步） |
| x/y 反过来或符号反 | 微调 `tag_position` 和 `tag_yaw` |
