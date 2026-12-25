# 窄道通行 / boxio 任务流 — 设计规划

> 整理自多轮设计讨论。目标：把"过窄道 + boxio 出入库"的完整方案、架构前提、启动链路澄清、
> 以及深任务分解固化下来，作为后续实现的单一事实源。
>
> 关联文档：`corridor_follow_server/SRV_TO_ACTION_CHANGES.md`（srv→action 改造细节，已落地）。

---

## 0. 三个架构前提（先定调，避免走偏）

1. **AMCL 不控底盘**：AMCL 是独立节点，只吃 `scan`+`odom`+`map`，发布 `map→odom` TF，
   与 `controller_server` 完全解耦。窄道内 `corridor_follow_server` 发 `/cmd_vel` 时 AMCL 照常修位姿，
   不需要任何 nav2 插件许可。详见 §5。
2. **地图冻结成骨架**：空货架建一次图、清掉非永久特征后冻结，只留立柱/墙/体。
   货物噪声靠 AMCL `z_rand`/`z_short`↑、`z_hit`↓ 容忍为随机噪声。不随货物持续更新地图（会被污染）。
3. **触发条件放任务层**："过窄道"由状态机在点预处理到入口后串行触发；
   `k×单位向量` 几何判定降级为 BT condition 仅作 sanity check。

---

## 1. 单段周期（每个窄道的标准流程）

```
nav2 NavigateToPose → 入口点 (keepout 禁区保证不闯入)
  → 校验入口条件 (朝向≈corridor_dir 且位于入口线)
  → corridor 段: 居中爬行 + 扫码/定位 → 到目标停 → boxio 动作 → 续走
  → 两侧墙消失 = 出窄道
  → AMCL 重收敛 → 下一段
```

---

## 2. 分层路线图（Phase A–E）

### Phase A — 货架几何 + 禁区
- 货架表 yaml（方块多边形 + 窄道单位向量 + 货位坐标 + uuid）。
- 脚本读表生成 nav2 禁区点云，发布到 `global_costmap.obstacle_layer` 的 `/keepout_points`
  （现有通道，见 `nav2_bringup/config/nav2_params4.yaml:482,493`，**不用 KeepoutFilter mask**）。
- AMCL 用骨架 map（冻结）。

### Phase B — 调度 + 点预处理（核心，见 §6）
- `goal_adapter`：判目标是否落方块内 → 取「窄道方向线 × 方块边界」交点、外移 `approach` 余量
  → 输出 **nav2 目标（方形边缘入口点）+ 窄道段参数（corridor_dir、目标 uuid/货位坐标）**。
- 任务队列：单任务 → 队列，完成一段弹下一个目标重复整周期（见 §3.2）。

### Phase C — 窄道内停靠 + boxio
- **C0 反向通行（原路返回）**：`FollowCorridor.action` 加 `reverse` 字段（见 §3.1，待落地）。
- **C6** 发 goal：出库 `stop_on_barcode=uuid` / 入库 `travel_distance=货位里程` / 返回 `reverse=true`。
- **C7** 扫 uuid → 停 → boxio → 续走；`/barcode` 已由 `barcode_scanner` 发布、`corridor` 已订阅。
- **C8** `cmd_vel` 仲裁：任务层互斥（twist_mux 不需要，见 §5.4）。

### Phase D — 定位 / 地图
- 骨架冻结 + 入口 AMCL 绝对重置（发 `/initialpose`）+ `robot_localization` EKF（轮+IMU）扛纵向漂移。
- 不够补地面 QR / 立柱特征。

### Phase E — 异常
- 墙丢失 / 超时 / `too_close` 上报不盲走；`cancel` 安全停车（action 已支持）。

---

## 3. 两个新场景的落点

### 3.1 原路返回 = C0（corridor 新能力）
窄道掉头不现实 → "原路返回" = 沿中心线倒退驶出回入口。
`FollowCorridor.action` 的 Goal 加 `bool reverse`：
- `cmd.linear.x = -v`，横向居中逻辑不变（墙对称，`e`/`phi` 照算）。
- 航向放宽：车体纵轴与走廊平行即可，`phi≈0` 或 `phi≈π` 都算对齐（取误差小者），否则倒退会拼命转 180°。
- `travel_distance<=0` 时"墙消失"即停 = 退回入口；`margin` 检查正反一致。
- 返回一般不用 `stop_on_barcode`，可建模为"队列下一个目标是入口外侧 nav2 点"。

### 3.2 前往下一个导航目标 = Phase B 任务队列串联（调度器的事，无新算法）
- 目标是另一窄道入口 → nav2 到该入口 → 再进 corridor（递归）。
- 目标在货架区块内 → 已被 `goal_adapter` 预处理成"边界/入口点 + corridor 参数"，同样递归。
- 即：一个 corridor 段完成 → 调度器弹下一个目标重复整周期。

> 一句话：场景 2 是调度器链式串联；场景 1 是 action 加一个 `reverse` bool。

---

## 4. 出 / 入库不对称（设计已确认）

| | 出库 | 入库 |
|---|---|---|
| 相机 | 空车可用 → 扫 uuid 停 | 被货挡 → 货位坐标+里程停 |
| 定位 | AMCL + 雷达横向闭环 | 入口 AMCL 重置 + EKF（+可选地面 QR） |
| 校验 | 扫码 uuid 比对任务单 | 到货位坐标 + 二次确认（立柱/QR） |

---

## 5. AMCL 启动链路与"不控底盘"实现（重要澄清）

### 5.1 当前启动链路（证据）
`nav2_bringup/launch/nav_launch.py`：
- `:40-46` `amcl_node` = `nav2_amcl/amcl`，独立节点。
- `:80-90` `lifecycle_manager_localization` 管 `['map_server','amcl']`，`autostart: True`
  → **AMCL 全程常驻 ACTIVE**。
- `:56-62` `controller_server` 归 `lifecycle_manager_navigation`（`:92-107`），与 AMCL 两条独立 lifecycle 链。
- `:72-78` `bt_navigator` 也归 navigation 链。

`nav2_bringup/config/amcl.yaml`（AMCL 输入输出）：
- `:21` `base_frame_id: base_link`、`:26` `global_frame_id: map`、`:35` `odom_frame_id: odom`。
- `:44` `tf_broadcast: true`（**唯一输出**：`map→odom`）。
- `:53` `scan_topic: /scan`（**唯一传感输入**）。
- 全文件**无任何 `/cmd_vel` 订阅或发布** → 这就是"不控底盘"的硬证据。

`nav2_bringup/config/nav2_params4.yaml`：
- `:67-67` `controller_server` 的 `FollowPath` 是 `MPPIController`（`:329`），默认发 `/cmd_vel`
  （未改 `cmd_vel_topic`，即默认值 `/cmd_vel`）。
- `:6` `bt_navigator.odom_topic: /odom`。

### 5.2 数据流（为什么 corridor 发 cmd_vel 时 AMCL 照常修）
```
corridor_follow_server ──/cmd_vel──▶ 底盘驱动
底盘驱动/里程源 (serial_control/odom 或 wt61_imu/odom_ekf_node) 积分 ──▶ odom→base_link TF
AMCL: 读 odom→base_link + /scan + /map ──▶ 更新 map→odom TF
```
关键点：AMCL 的输入是 `odom`，不是 `cmd_vel`。谁让底盘动的不重要，只要 `odom` 在更新、
`/scan` 在、骨架 `/map` 在，AMCL 就持续把 `map→odom` 算准。窄道里想拿全局位姿，
直接 `lookup_transform('map','base_link')` 即可（= `map→odom`∘`odom→base_link`）。

### 5.3 启动链路要改 / 不用改

| 项 | 是否改 | 说明 |
|---|---|---|
| AMCL 节点本身 | ❌ 不改 | 已解耦常驻 |
| AMCL 参数（`amcl.yaml`） | ⚠️ 配置级调参 | 骨架图+货物噪声：`z_hit`↓、`z_rand`/`z_short`↑；不改也能跑 |
| `/cmd_vel` 仲裁 | ❌ **不采用 twist_mux** | 见 §5.4，任务层互斥即可，改底层是大改 |
| AMCL 入口重置 | ✅ 运行时动作 | 进窄道前发 `/initialpose`（绝对位姿），可加一个小 service 节点 |
| EKF（轮+IMU 扛纵向漂移） | ✅ 确认进链 | `wt61_imu/odom_ekf_node.py` 已存在，确认启动且输出喂 `odom` |
| keepout 禁区 | ✅ 复用现有通道 | `global_costmap.obstacle_layer` 已订阅 `/keepout_points`（PointCloud2） |
| costmap / map_server | ❌ 不影响 AMCL | 禁区只进 costmap；AMCL 用的 `/map` 仍是冻结骨架图 |

### 5.4 cmd_vel 仲裁：任务层互斥（不用 twist_mux）
**错误方案（已否决）**：把 `controller_server` 输出改到 `twist_mux` 输入、再加 mux 节点接底盘——
这是动了 nav2 底层输出链路 + 新增仲裁节点，是大改，过度设计。

**正确最小方案**：nav2 `controller_server` 只在有活跃导航 goal 时才发 `/cmd_vel`；无 goal 时静默。
所以窄道场景任务层做到"同一时刻只激活一个控制源"即可：
- 进窄道前 `cancel` 掉在途导航 goal，窄道期不给 nav2 发任何 goal → controller 静默。
- corridor 直接发 `/cmd_vel`，二者天然互斥，是**任务层独占**，底层零改动。
- 交接窗口：先 cancel 导航 goal，确认 controller 已停发（或等其 `/cmd_vel` 归零），再让 corridor 接管。

### 5.5 CancelControl 适用性（nav2 BT 插件）
文档：`CancelControl` 取消发给 controller action server 的 goal（默认 `server_name="follow_path"`），
是 **BT action 节点**，只能在 BT 树里跑；cancel 后 controller 停止发 `/cmd_vel`。
它已在 `nav2_params4.yaml:57` 的 `plugin_lib_names`（`nav2_controller_cancel_bt_node`）。

- **路线 A（任务层互斥，corridor 是独立 action 服务器）**：**用不上**。接管时 controller 已是
  succeeded/idle，无 goal 可 cancel；中途放弃用"取消父级 `NavigateToPose` goal"即可（级联取消 controller）。
- **路线 B（corridor 包成自定义 BT action 插件，整条 nav→corridor→boxio 走一棵 BT 树）**：
  **正好用上**，放 `NavigateToPose` 之后、`CorridorFollow` 之前，保证交接那一刻 controller 静默。
  现有 `nav2_xy_pose_bt_plugin` / `nav2_align_yaw_bt_plugin` 已是可复用基础。

> 当前采用路线 A，CancelControl 暂不需要。若转路线 B，再把它纳入。

---

## 6. goal_adapter / "方形边缘" 精确位置（澄清）

### 6.1 两个"目标"不是一回事

| 名字 | 是什么 | 落点 | 谁产生 |
|---|---|---|---|
| 任务目标 | 原始货位点，落在货架方块内部 | 任务单 | 上层任务 |
| nav2 目标 | 方块边界外移入口点 = **方形边缘点** | 开放区 | **goal_adapter 产出** |

之前把"任务层不发给 nav2 goal + cancel 在途 goal = 唯一需要的"当成全部，是**漏了 goal_adapter**——
实际 cancel 取消的，正是 goal_adapter 刚算出的 nav2 目标。两者是上下游。

### 6.2 "方形边缘"在哪一段（精准落点）
- 属于 **Phase B / `goal_adapter`**，是"发 nav2 目标之前"的**客户端预处理**。
- **不在** `nav2_bringup/launch/nav_launch.py`（那只起 server），而在 **nav client / 任务调度器侧**
  （现已落地于新包 `corridor_task_manager`：C++ BT 行为 `AdaptGoal` 调 `/adapt_goal` 服务，
  Python `goal_adapter` 提供该服务；不放在 `agv_nav`）。
- 精确位置：任务调度器拉队列下一目标 → 调 `goal_adapter` → 得"入口 pose + corridor 参数"
  → 用入口 pose 调 `bt_navigator` 的 `NavigateToPose`。

### 6.3 与 nav2_bringup 的精确接口
- "方形边缘"和"禁区"是**同一份几何，两个消费者**：
  - `goal_adapter` 用方块多边形算"窄道方向线 × 方块边界"交点、外移 `approach_margin` → nav2 入口点。
  - 同一份货架表生成 `/keepout_points` 点云喂 `global_costmap`（`nav2_params4.yaml:482,493`）→ 禁区只影响 costmap。
- nav2_bringup 运行时不知道 corridor 存在，只收到一个普通入口 pose。

### 6.4 与 cancel 的四道工序（消除"还是靠取消"的乱）
1. **`goal_adapter`（规划期，每目标一次）**：原始货位 → 方形边缘入口点（nav2 目标）+ corridor 参数。
2. **调度器（运行期）**：入口点 → `NavigateToPose`，nav2 开导航。
3. **到入口 / 中途提前进窄道（运行期交接）**：`cancel` 在途 nav2 目标（=工序1产出的入口点）→ controller 静默。
4. **任务层（运行期）**：发 `corridor_follow` goal（用工序1给的 corridor 参数）驱车进窄道。

### 6.5 接口签名 + 货架表 schema（落地骨架）
```python
def adapt(target: PoseStamped, shelf_table: dict) -> tuple[PoseStamped, CorridorParams] | None:
    # 1. 查 target 是否落在某方块多边形内
    # 2. 否 -> 返回 (target, None)            # 开放区目标，直接 nav2
    # 3. 是 -> 算 窄道方向线×方块边界 交点, 外移 approach_margin -> 入口 pose
    #        返回 (入口pose, CorridorParams(corridor_dir, uuid/货位坐标, travel/reverse))
```
```yaml
blocks:
  - id: A1
    polygon: [[x0,y0],[x1,y1],[x2,y2],[x3,y3]]   # 方形禁区
    corridor_dir: [dx, dy]                        # 单位向量
    approach_margin: 0.4
    slots: { uuid_xxx: [sx, sy, syaw], ... }      # 货位坐标(map系)
```

---

## 7. 当前落地状态 & 待办

- **已落地（新包 `corridor_task_manager`，未 commit）**：镜像 `nav2_bt_client` 的 BT 编排骨架
  （`package.xml`/`CMakeLists.txt`/`bt_xml/nav_tree.xml`/`launch`/`config` + C++ 行为节点
  `SetTask`/`ForEachTask`(自实现，4.9.1 无内建 ForEach)/`AdaptGoal`/`GoToPose`/`FollowCorridor`/`IsInBlock`）；
  `goal_adapter` Python 纯几何模块 + `/adapt_goal` 服务 + `AdaptGoal.srv` 已迁入本包；
  `agv_nav` 侧已 revert（删除 `AdaptGoal.srv` 与两个脚本、CMake 移除相关条目）。
- **已落地（接口）**：`FollowCorridor.srv` 加 `bool reverse` 字段（T-C0.1，向后兼容；follower 反向逻辑 T-C0.2 待写）。
- **注意**：`corridor_follow_server` 当前仍是 **service** 接口（`FollowCorridor.srv`），并非 action（§C7 所述
  srv→action 未实际落地）；编排层 `FollowCorridor` 行为按服务调用实现。
- **待落地**：follower 反向逻辑(T-C0.2)、货架表、keepout 生成、boxio 状态机、EKF 接入、AMCL 入口重置节点。
- **风险**：本机曾存在 `corridor_follow_server/`（已改）与旧副本双份；改动需尽快 commit 并确认编译目标目录。

---

## 8. 任务分解（深，branched WBS）

> 标注：✅=已落地  ⬜=待做  🔶=待决策

### T0 总体整合
- T0.1 ⬜ 本规划文档维护与同步
- T0.2 ✅ 选型已定：**路线 B（BT 行为树编排）**——新建独立包 `corridor_task_manager`，
  镜像参考仓库 `nav2_bt_client`（`package.xml`/`CMakeLists.txt`/`bt_xml`/`launch`/`config` +
  C++ `corridor_task_bt_node` + `corridor_behaviors` 行为节点）。`goal_adapter` 与任务编排
  均在该包内，不放在 `agv_nav`（已迁出并 revert `agv_nav`）。仍保留"任务层 cmd_vel 互斥"
  （nav/corridor 单源激活），底层不改动。

### T-A Phase A 货架表 + 禁区
- T-A1 ⬜ 货架表 YAML schema 定义（`blocks[].polygon / corridor_dir / approach_margin / slots`）
  - T-A1.1 ⬜ 货位 uuid ↔ 任务单绑定规则
  - T-A1.2 ⬜ 多货架区块 ID 与朝向单位向量标定流程
- T-A2 ⬜ 禁区生成脚本（货架表 → `/keepout_points` 点云）
  - T-A2.1 ⬜ 多边形 → 边界采样点云
  - T-A2.2 ⬜ 发布节点接入 `nav_launch.py`（或独立 lifecycle）
  - T-A2.3 ⬜ 与 `global_costmap.obstacle_layer`（`nav2_params4.yaml:482,493`）对接验证
- T-A3 ⬜ 骨架地图制作流程（建图 → 清非永久特征 → 冻结）
  - T-A3.1 ⬜ 空货架建图脚本/步骤文档
  - T-A3.2 ⬜ 非永久特征（货物/人）清除策略
  - T-A3.3 ⬜ 冻结后骨架 png/yaml 入库 `robot_mapping/map`
- T-A4 ⬜ AMCL 参数调参（`amcl.yaml`）
  - T-A4.1 ⬜ `z_hit`↓ / `z_rand`、`z_short`↑（货物噪声容忍）
  - T-A4.2 ⬜ `sigma_hit`、`max_particles` 配合
  - T-A4.3 ⬜ 实地扫货物场景验证不漂

### T-B Phase B 调度 + 点预处理
- T-B1 ✅ `goal_adapter` 模块（client 侧，已迁入 `corridor_task_manager`；Python 纯几何 + `/adapt_goal` 服务 + `AdaptGoal.srv`）
  - T-B1.1 ✅ 点在多边形内判定（射线法）
  - T-B1.2 ⬜ 窄道方向线 × 方块边界 交点计算
  - T-B1.3 ⬜ 外移 `approach_margin` → 入口 pose
  - T-B1.4 ⬜ `CorridorParams` 组装（corridor_dir, uuid/货位坐标, travel/reverse）
  - T-B1.5 ⬜ 开放区目标直通（返回 `(target, None)`）
  - T-B1.6 ⬜ 单元测试（已知方块/目标用例）
- T-B2 ⬜ 任务队列状态机
  - T-B2.1 ⬜ 队列数据结构（目标 + 预处理结果缓存）
  - T-B2.2 ⬜ 单目标周期驱动（nav → corridor → boxio → 出窄道）
  - T-B2.3 ⬜ 原路返回建模（下一目标 = 入口外侧 nav2 点）
  - T-B2.4 ⬜ 下一窄道/区块内目标递归串联
  - T-B2.5 ⬜ 开放区目标直接走 nav2 分支
- T-B3 ⬜ nav2 入口导航客户端（调 `bt_navigator` `NavigateToPose`）
  - T-B3.1 ⬜ 复用/封装现有 `agv_nav` nav client
  - T-B3.2 ⬜ 到达入口回调 → 触发交接
- T-B4 ⬜ 交接逻辑（任务层互斥核心）
  - T-B4.1 ⬜ cancel 在途 nav2 goal（级联停 controller）
  - T-B4.2 ⬜ 确认 controller 已停发 `/cmd_vel`（或等归零）
  - T-B4.3 ⬜ 接管发 `corridor_follow` goal
  - T-B4.4 ⬜ 出窄道后交还 nav2（发下一 `NavigateToPose`）

### T-C Phase C 窄道内停靠 + boxio
- T-C0 ⬜ 反向通行（原路返回）
  - T-C0.1 ⬜ `.action` 加 `bool reverse` 字段
  - T-C0.2 ⬜ follower 倒退 `cmd.linear.x = -v`
  - T-C0.3 ⬜ 航向放宽（`phi≈0` 或 `phi≈π` 取误差小者）
  - T-C0.4 ⬜ `travel_distance<=0` 墙消失即停
  - T-C0.5 ⬜ `margin` 正反一致检查
  - T-C0.6 ⬜ 倒退途中 `stop_on_barcode`（一般返回不用，预留）
- T-C6 ⬜ 发 goal 策略
  - T-C6.1 ⬜ 出库：`stop_on_barcode=uuid`
  - T-C6.2 ⬜ 入库：`travel_distance=货位里程`
  - T-C6.3 ⬜ 返回：`reverse=true`
- T-C7 ⬜ 扫码匹配 → 停 → boxio → 续走
  - T-C7.1 ✅ `/barcode` 订阅（server 已有）
  - T-C7.2 ⬜ 货位码绑定 uuid 校验（任务单比对）
  - T-C7.3 ⬜ 停车补偿（解码位置 + 相机偏移 + 减速距离）
  - T-C7.4 ⬜ 二次确认（减速爬行复扫）
- T-C8 ⬜ `cmd_vel` 仲裁 = 任务层互斥（§5.4）
  - T-C8.1 ⬜ 状态机保证 nav/corridor 单源激活
  - T-C8.2 ⬜ （路线 B 备选）corridor 做成 BT 插件 + `CancelControl`

### T-D Phase D 定位 / 地图
- T-D1 ⬜ 入口 AMCL 绝对重置（发 `/initialpose`）
  - T-D1.1 ⬜ 重置 service/节点（封装 initialpose 发布）
  - T-D1.2 ⬜ 由 `goal_adapter` 入口 pose 推导重置位姿
- T-D2 ⬜ `robot_localization` EKF（轮+IMU）接入确认
  - T-D2.1 ⬜ 确认 `wt61_imu/odom_ekf_node.py` 在链且输出喂 `odom`
  - T-D2.2 ⬜ 道内纵向漂移标定
- T-D3 ⬜ 出窄道 AMCL 重收敛
- T-D4 🔶 地面 QR / 立柱特征（纵向兜底，可选）
  - T-D4.1 🔶 朝下相机地面 QR 方案
  - T-D4.2 🔶 货架立柱边缘纵向特征

### T-E Phase E 异常
- T-E1 ⬜ 墙丢失上报（不盲走）
- T-E2 ⬜ 超时（`timeout` 参数）
- T-E3 ⬜ `too_close` 急停
- T-E4 ✅ cancel 安全停车（action 已支持）

### T-F 集成 / 联调
- T-F1 ⬜ 单窄道出库端到端
- T-F2 ⬜ 单窄道入库端到端
- T-F3 ⬜ 原路返回端到端
- T-F4 ⬜ 多目标队列链式串联（含跨区块）
- T-F5 ⬜ 出/入库不对称全场景回归
- T-F6 ⬜ 尽早 commit，确认编译目标目录（双副本风险）

---

## 9. 一句话总结

- AMCL 全程跑但道内只信入口重置值；地图冻结成骨架；纵向误差靠 EKF + 地面 QR/货位码兜底。
- 任务层做拆分（goal_adapter 把目标处理到方形边缘 + 任务队列串联），不是几何在线触发。
- cmd_vel 仲裁走任务层互斥，底层零改动；CancelControl 仅路线 B 需要。
- corridor 反向通行 = `FollowCorridor.action` 加一个 `reverse` bool。
