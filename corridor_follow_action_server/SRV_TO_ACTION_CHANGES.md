# corridor_follow_server：srv→action 改造记录与后续思路

> 本文档记录 `corridor_follow_server` 从 Service 接口改为 Action 接口的**已落地改动**，
> 以及支撑「窄道停靠 / boxio / 原路返回 / 链式导航」所需的**后续改动思路**。
> 所有代码改动均以注释 `[MOD srv->action]` 标注，并附原始内容对照。

---

## 1. 背景与目标

原接口 `FollowCorridor.srv` 是**一次同步调用**：车从入口一直走到出口才返回结果，
过程中无法中途停车、无法被取消、也没有过程反馈。

要支撑以下业务，必须换成 Action：

- 过窄道时**扫到指定 uuid 就停在商品前**（出库） / **走到货位坐标就停**（入库）
- 停稳后做 **boxio** 取/放货，再继续或退出
- **从窄道原路返回**（倒退出入口）
- 出窄道后**链式前往下一个导航目标**（另一窄道 / 货架区块内点）

Action 提供三样原 srv 没有的东西：**中途取消（cancel）**、**过程反馈（feedback）**、
以及让上层在目标达成后**重新发 goal 续走**的能力。

---

## 2. 已完成的改动（已 git 提交 `0f6cc6e`）

### 2.1 接口文件

- **新增** `action/FollowCorridor.action`（取代 srv）
- **删除** `srv/FollowCorridor.srv`

```yaml
# ---- Goal ----
float64 corridor_dir      # 入口前未看到墙时保持的航向(rad, map系); 0=用当前朝向
float64 travel_distance   # 计划通行长度(m); <=0 表示一直走到两侧墙消失(到出口)为止
string stop_on_barcode    # 非空: 行驶中扫到该条码内容立即停车并成功结束(出库找货用)
# [后续将新增] bool reverse  # 原路返回: 倒退驶出, 见第 4 节
---
# ---- Result ----
bool success
string message            # exit_corridor / reached_distance / barcode_matched / timeout / too_close wall / canceled
float64 distance_traveled # 本次 goal 实际行驶里程 m
---
# ---- Feedback ----
uint8 STATE_APPROACH = 0   # 还没拟合到两侧墙, 入口接近/寻找中
uint8 STATE_FOLLOWING = 1  # 墙线闭环居中行驶中
uint8 state
float64 distance_traveled  # 已行驶里程 m
float32 e                  # 横偏 m (正=偏右, 需左转)
float32 phi                # 航偏 rad
string last_barcode        # 本次 goal 期间最近扫到的条码(无则空)
```

### 2.2 节点 `scripts/corridor_follow_server_node.py`

原 `_follow_cb`（同步 srv）拆为 Action 的三个回调：

| 原 srv | 现 action | 说明 |
|---|---|---|
| `create_service(... self._follow_cb)` | `ActionServer(..., _goal_cb, _cancel_cb, _execute_cb)` | goal 并发用 `_goal_lock` 保护，运行中拒收新 goal |
| `resp.success / message / distance_traveled` | `goal_handle.succeed()/abort()/canceled()` + `Result` | 结束状态分成功/失败/取消 |
| 无 | `_cancel_cb` 返回 `ACCEPT`；循环内查 `is_cancel_requested` | 上层可随时取消（如 boxio 完成后续走） |
| 无 | 订阅 `/barcode` → `stop_on_barcode` 命中即停 | 出库扫 uuid 停 |
| 无 | 节流发布 `Feedback`（state/e/phi/里程/最近条码） | 上层监控过程 |
| `traveled` 仅墙线闭环段累计 | 入口接近段也累计 | 统一里程口径 |

保留未改的方法：`_scan_to_robot_points` / `_fit_wall` / `_compute_corridor_error` / `_get_yaw_in_map` / `_publish_stop`（居中算法完全复用）。

### 2.3 构建与启动文件

- `CMakeLists.txt`：加 `find_package(action_msgs REQUIRED)`，
  `rosidl_generate_interfaces` 由 `srv/FollowCorridor.srv` 改为 `action/FollowCorridor.action`，
  `DEPENDENCIES` 加 `action_msgs`。每个改动行尾带 `[MOD srv->action]` 原内容注释。
- `package.xml`：加 `<depend>action_msgs</depend>`（行尾注释标注原无此依赖）。
- `launch/corridor_follow.launch.py`：新增参数 `barcode_topic`（默认 `/barcode`）、
  `feedback_rate`（默认 `10.0`），并在 `DeclareLaunchArgument` 与 `parameters` 两处下发（均带注释）。

### 2.4 备注规范

按需求，每个修改点都就近标注：

- 节点内：改动函数上方用 `[MOD srv->action]` 注释块，并粘贴**原始代码片段**对照；
- 构建/启动文件：在**改动行尾**写 `# [MOD srv->action] 原: ...`；
- 不改动的函数不做任何注释，保持原貌。

### 2.5 版本与备份（git）

- 当前状态：srv→action 改动已 `git add` 暂存（staged），**尚未 commit**。仓库目前只有一个基线提交 `c44e429 initial commit`；文档早先写的 `37e127d` / `0f6cc6e` 提交号并不存在，以此为准。
- 回退方式（未提交前）：`git restore --staged corridor_follow_server/ && git checkout -- corridor_follow_server/`；若已提交则 `git revert <提交号>`。

> **环境注意**：本目录原是 Syncthing 同步盘（有 `.stfolder`），且存在另一份
> `src/corridor_follow_server/`（旧 srv 版副本）。同步曾把已改的 node 拉回旧版。
> 现决定移除 Syncthing 以消除冲突，改动不再依赖 commit 防覆盖；若实际编译目标是 `src/` 副本，需手动把改动同步过去。

---

## 3. 后续改动思路（路线图）

### Phase A — 货架几何 + 禁区（先建"窄道在哪"）
1. **货架表 yaml**（新增）：每块货架 = 多边形 + 窄道方向单位向量 + 货位列表（相对中心坐标 / 绑定 uuid）。
2. **keepout 生成脚本**（新增）：读货架表 → 生成 nav2 `KeepoutFilter` 的 `mask.png` + `filter_info.yaml`（或运行时动态发 filter mask 话题），让 nav2 永不规划进货架。
3. **nav2 接入 keepout**：在 `nav2_params4.yaml` 的 costmap filter 挂上；AMCL 用的 map 保持"骨架地图"（只留立柱/墙，不随货物更新）。

### Phase B — 任务调度 + 点预处理（决定进不进窄道、从哪进）
4. **goal_adapter 节点**（新增，可并入 `agv_nav` 任务层）：任务点若落在某方块内 → 取「窄道方向线 × 方块边界」交点、向外留 approach 余量 → 作为 nav2 目标，并附带"窄道段参数"（corridor_dir / stop 条件 / 目标 uuid 或货位坐标）。
5. **任务队列串联**（新增）：把"单任务"升级为"任务队列"。一个 corridor 段完成后，调度器弹下一个目标重复 `[nav2→corridor→boxio]`。原路返回即建模为"队列下一个目标是入口外侧的 nav2 点"。
6. **过窄道触发条件**（原 `#k倍单位向量`）：降级为 BT 里 condition 做 sanity check（校验已在入口、朝向≈corridor_dir）；真正切到窄道由状态机在 nav2 到入口后触发。

### Phase C — 窄道内停靠 + boxio（消费刚改好的 action）
- **C0 反向通行（原路返回）**：见第 4 节，action 加 `bool reverse`。
- **C6 发 corridor goal**：出库带 `stop_on_barcode=目标uuid`；入库带 `travel_distance=到货位里程`；返回带 `reverse=true`。
- **C7 扫码匹配 → 停 → boxio → 续走**：`barcode_scanner` 已发布 `/barcode`，corridor 已订阅做 `stop_on_barcode`（直接用）；停稳 → 触发 boxio 状态机（取/放货）→ 发新 goal 续走 → 两侧墙消失=出窄道。若"边走边扫"需固定扫码器/相机+zbar 再补。
- **C8 cmd_vel 仲裁**：nav2 输出与 corridor 输出互斥（twist_mux 或状态机独占发布 `/cmd_vel`）。

### Phase D — 定位与地图（配套，不改 corridor）
- 骨架地图冻结 + AMCL 入口绝对重置 + `robot_localization` EKF（轮+IMU）扛窄道内纵向漂移；精度不够补地面 QR / 货位立柱特征。
- 出库/入库不对称：出库空车扫 uuid 停；入库带货按货位坐标停。

### Phase E — 异常恢复
- 窄道内墙丢失异常、超时、`too_close wall` → 上报不盲走；客户端 `cancel` 安全停车（action 已支持）。

---

## 4. 两个新增场景的说明

### 场景 1：从窄道原路返回
窄道掉头不现实，"原路返回"= **沿同一走廊中心线倒退驶出、回到入口**。
需在 `FollowCorridor.action` 的 Goal 加一个字段：

```yaml
bool reverse          # false=正向驶入; true=倒退原路返回(驶出入口)
```

follower 在 `reverse=true` 时：
- `cmd.linear.x = -v`（倒退），横向居中逻辑不变（墙对称，e/phi 照算）；
- 航向控制放宽为"车体纵轴与走廊**平行即可**"——`phi≈0` 或 `phi≈π` 都算对齐（取误差较小者），否则倒退时会拼命转 180°；
- `travel_distance<=0` 时"墙消失"即停 = 退回到入口；
- 安全余量 `margin` 检查正反一致。

调用示例：`reverse=true, travel_distance<=0, corridor_dir=指向入口的航向` → 墙消失即回到入口，再交回 nav2。

### 场景 2：从窄道前往下一个导航目标（另一窄道 / 货架区块内点）
- 目标是另一窄道入口 → 正常 nav2 到该入口 → 再进 corridor（递归）；
- 目标在货架区块内 → 已被 Phase B 的 goal_adapter 预处理成"区块边界/入口点 + corridor 参数"，同样递归。
- **不新增 corridor 能力**，只是 Phase B 的**任务队列串联**：一个 corridor 任务结束后，调度器取下一个目标重复整个周期。

> 一句话：场景 2 是调度器的事（链式串联，无新算法）；场景 1 是 corridor 的新能力（反向通行，action 加一个 `reverse` bool 即可）。

---

## 5. 待确认 / 风险

1. **编译目标目录**：本机有 `corridor_follow_server/`（已改）与 `src/corridor_follow_server/`（旧副本）两份，需确认 colcon 实际编译哪份，必要时同步改动。
2. **Syncthing 覆盖**：改动后尽快 git 提交；关键文件建议在 Syncthing 设为"仅本地"或暂停同步。
3. **双副本一致性**：若两份都要保留，需用脚本/同步保证一致，避免来回覆盖。
4. **reverse 落地点**：第 4 节 C0 尚未实现，仅停留在设计；待确认后补充到 action 与 follower。
