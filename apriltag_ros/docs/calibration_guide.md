# AprilTag 回环校正 —— 标定指南

本文档说明 `apriltag_localizer_node` 的参数怎么标定。换 tag、换位置后照着做一遍即可。

---

## 一、参数速查

配置文件：`config/apriltag_localizer.yaml`

| 参数 | 含义 | 怎么来 |
|---|---|---|
| `tag_size` | tag **整个黑白外框**的实测边长(米) | 打印后用尺子量。**错 1% 距离就错 1%** |
| `tag_position` | tag 中心在 **map** 坐标系的 `[x, y, z]` | RViz Publish Point 点出来；z 填 tag 中心高度(≈相机高度 0.5) |
| `tag_yaw` | tag 的朝向(弧度) | 标定得到（见下文） |
| `home_x/y/yaw` | 校正点的**理想位姿** | 标定完成后填，用于算偏差和防误校正 |
| `cam_x/y/z` | 相机在 `base_link` 下的安装位置 | 实测 |
| `cam_roll/pitch/yaw` | 相机安装姿态 | 前视水平安装用默认值 `-1.5708, 0, -1.5708` |

> 关键概念：`tag_position` / `tag_yaw` 是 **tag 自己的属性**，与车在哪无关。
> 只要 tag 没挪动，参数就一直有效；车开到哪都能算出自己的位姿。

---

## 二、标定前提

1. tag 贴在**竖直墙面**上，与相机**同高**，贴平无翘边
2. 车停在 tag 前 **0.8 ~ 1.0 m**（`tag边` 像素 ≥ 90px，视觉解算才稳）
3. **不要完全正对** tag，车头偏 **15~20°**（正对时透视信息不足，PnP 两个解会打架）
4. 启动定位（地图 + 雷达 + AMCL），等它收敛
5. 启动相机 + AprilTag 节点

---

## 三、标定流程

### 第 0 步：量 tag 尺寸

用尺子量打印出来的 tag **整个黑白方块的外框边长**（不要相信打印设置里的数值），填入：

```yaml
tag_size: 0.15      # 例: 实测 15cm
```

### 第 1 步：取 tag 的 map 坐标

1. RViz 工具栏点 **`Publish Point`**，在地图上点 tag 的位置
2. 读出来：

```bash
ros2 topic echo /clicked_point --once
```

3. 填入（z 用 tag 中心高度，约 0.5）：

```yaml
tag_position: [3.759, -0.4195, 0.5]
```

> 返回的 `z` 约等于 0（点到的是地面），**要手动改成 tag 中心高度**（约相机高度）。

### 第 2 步：读真值（AMCL）

**车保持静止**，等 AMCL 收敛（`covariance` 不再是 0、位姿不再跳），读一次：

```bash
ros2 topic echo /amcl_pose --once
```

记录 `x, y`，朝向按四元数换算：

```
yaw = 2 * atan2(z, w)
```

### 第 3 步：读观测值（AprilTag）

```bash
ros2 topic echo /apriltag_localizer_node/reloc_debug --once
```

数据含义：`[x, y, yaw(弧度), 距home偏差, 角度偏差, 到tag距离]`

### 第 4 步：计算并更新参数

设：当前 `tag_yaw = θ₁`，当前 `tag_position = p₁`，
观测值为 `(x₁, y₁, yaw₁)`，真值为 `(xₐ, yₐ, yawₐ)`。

**推荐做法（一次性算出，不用迭代）：**

```python
import math

theta1 = 1.5681                      # 当前 tag_yaw
p1 = (3.759, -0.4195)                # 当前 tag_position 的 x,y
t1 = (3.3528, -0.1539)               # AprilTag 观测的 x,y
ta = (3.2729, 0.8366)                # AMCL 真值的 x,y
yaw1 = -1.4084                       # AprilTag 观测 yaw(弧度)
yawa = -1.1190                       # AMCL 真值 yaw(弧度)

# ① 角度: 线性关系, 直接补偿
theta2 = theta1 + (yawa - yaw1)

# ② 位置: 先把"除去 tag 位置后的分量"求出来, 再在新角度下反推
def Rz(a):
    return ((math.cos(a), -math.sin(a)), (math.sin(a), math.cos(a)))

d = (t1[0] - p1[0], t1[1] - p1[1])
Rz_neg = Rz(-theta1)
A = (Rz_neg[0][0]*d[0] + Rz_neg[0][1]*d[1],
     Rz_neg[1][0]*d[0] + Rz_neg[1][1]*d[1])

Rz2 = Rz(theta2)
rot = (Rz2[0][0]*A[0] + Rz2[0][1]*A[1],
       Rz2[1][0]*A[0] + Rz2[1][1]*A[1])

p2 = (ta[0] - rot[0], ta[1] - rot[1])

print("tag_yaw     =", theta2)
print("tag_position=", p2)
```

**简化做法（两步迭代也很快）：**

```
① tag_yaw = tag_yaw + (yawₐ - yaw₁)
   ↓ 重新编译, 读新的观测值 (x₂, y₂)
② tag_position = [tag_position.x + (xₐ - x₂),  tag_position.y + (yₐ - y₂), 0.5]
```

### 第 5 步：验证

重新编译启动后，`reloc_debug` 的输出应满足：

| 指标 | 目标 |
|---|---|
| 位置误差 | < 3 cm |
| 角度误差 | < 1° |

若还有小残差，用第 4 步再走一轮即可收敛。

### 第 6 步：设置 home

标定成功后，把 `home_*` 设为**校正点的理想位姿**（就是第 2 步读到的 AMCL 值）：

```yaml
home_x: 3.2729
home_y: 0.8366
home_yaw: -1.1190     # 弧度
```

作用：
- 日志里"相对起始点偏差"才有意义
- `max_align_error` 保护（离 home 超过阈值就拒绝校正，防止误动作把定位搞炸）

---

## 四、验证"消除误差"是否真的生效

1. 把 `publish_initialpose` 改成 `true`，重新编译
2. RViz 点 **`2D Pose Estimate`**，故意在偏离真实位置 30~50cm、转 15~20° 的地方点一下
   （你会看到机器人模型和粒子云**瞬间跳到错误位置**）
3. 调用校正服务：

```bash
ros2 service call /apriltag_localizer_node/relocalize std_srvs/srv/Trigger
```

4. 观察机器人是否**瞬间跳回正确位置** ✅

---

## 五、常见问题排查

### 1. 识别不到 tag

| 检查 | 处理 |
|---|---|
| tag 是否撕裂/缺角 | AprilTag 依赖完整黑色外框，破损就检不出，需重打 |
| tag 在画面里太小 | 调小 `minarea`（如 100）；或靠近/放大 tag |
| 距离太远 | 15cm tag 在 1.4m 处只有 ~60px，不稳；建议 0.8~1.0m |
| 光照/反光 | 避免过曝、强反光、阴影 |

### 2. 距离不对（与卷尺差很多）

99% 是 `tag_size` 没量对（打印被缩放了）。用日志诊断：

```
像素反算 = f × tag_size ÷ tag边
```

若"像素反算"与实测距离不符，按比例修正：

```
正确的 tag_size = 当前值 × 实际距离 ÷ 像素反算
```

### 3. 输出的 yaw / 位置**来回跳** 或 **稳定地偏一大截**

PnP 对平面 tag 会给出**两个解**（真解 + 镜像假解）。选错的后果是位置/角度**整体错
0.3~1m、几十度**，而且稳定地错在同一个地方，非常像"标定不准"。

节点用**物理硬约束**挑选：地面车的 `map->base_link` 姿态必须"水平"（横滚/俯仰≈0），
该指标记为 `tilt`。真解 tilt 通常 <3°，镜像假解通常 >11°（超过 `max_tilt` 直接丢弃）。

日志里的 `候选: [...]` 会列出两个解及其 `tilt`：

```
选解=comb 选解tilt=1.8° 候选: [tilt=2° tvy=+0.05 yaw=96°] [tilt=47° tvy=+0.31 yaw=-57°]
                                    ↑ 真解(被选中)            ↑ 镜像假解(会被丢弃)
```

**自检**：
- 两个候选的 `tilt` **必须明显分开**（一个几度、一个几十度）。若两者都很小且接近
  → 该视角下两解退化，任何判据都救不了 → **换个视角/距离**。
- `选解tilt` 应 <3~5°。若它大于 8~10°：说明 tag 没贴竖直 / 相机有安装俯仰 /
  角点对应仍有问题，先排查，不要拿去标定。
- **`tilt` 恒等于 57°（=1.0 rad）** 是特殊指纹：说明 tag 的姿态模型错了 90°
  （把竖直墙面上"水平"的法线当成了竖直）。节点已修正，并会自动解出 `inplane`
  （日志里的 `inplane=xx°`）。若看到 57°，检查是不是用了旧版本的节点。
- AMCL 先验权重 `amcl_prior_weight` 必须保持很小（默认 0.05）。**调大会让校正退化成
  "抄 AMCL"**（因为 AMCL 正是要被校正的对象）。它唯一的正当用途是给 `inplane`
  的 0/180 二选一做平局裁决（两者位姿相差约 0.85m/80°，所以很安全）。

**解决**：
- **不要完全正对 tag**（正对时两解退化最严重），斜 15~30° 透视信息最充足
- 距离保持 0.8~1.2m，太近（<0.5m）两解也容易退化（你实测过 yaw 抖动 302° 就是这种情况）

### 4. 距离三方对不上

日志诊断里有三个独立距离：`距tag`(PnP)、`像素反算`、`深度`。正常应三者一致。
若"深度"为 `-1.00`，说明该处深度读不到（结构光对黑色 tag 面常测不到，属正常，节点会自动跳过深度校验）。

---

## 六、一句话总结

```
量 tag_size  →  Publish Point 取 tag_position  →
读 AMCL 真值 + AprilTag 观测  →  按公式改 tag_yaw / tag_position  →
验证输出 ≈ AMCL  →  设 home_*  →  完成
```

---

## 附录：稳定性测试方法

### 1. 静止重复性（最核心）

车停在校正点**不动**，采集 30 秒：

```bash
ros2 run apriltag_ros stability_test.py --ros-args \
    -p duration:=30.0 -p expect_x:=3.2729 -p expect_y:=0.8366 -p expect_yaw_deg:=-64.11
```

输出会给出 x / y / yaw / 距tag 的 **均值、标准差、极差**，以及"位置抖动(合成标准差)"。

| 指标 | 优秀 | 可接受 | 需排查 |
|---|---|---|---|
| 位置抖动 | < 10 mm | < 30 mm | > 30 mm |
| 角度极差 | < 1° | < 2° | > 2° |

抖动偏大时检查：tag 像素是否 ≥90px、光照是否稳定、是否完全正对（应斜 15~20°）。

### 2. 长时间漂移

时长拉到 5 分钟：

```bash
ros2 run apriltag_ros stability_test.py --ros-args -p duration:=300.0
```

看均值是否**随时间单向漂移**（漂移 = 系统性问题，如相机发热、tag 松动、相机被碰歪）。

### 3. 多位置一致性

在几个不同位置各跑一次静止测试，对比与 AMCL 的偏差，确认标定在**整个工作范围**内都有效（而不是只在标定那一个点准）：

| 变化维度 | 建议取值 |
|---|---|
| 距离 | 0.8m / 1.0m / 1.2m |
| 偏航 | 0° / +15° / -15°（**不要完全正对**） |

### 4. 校正重复性（最终验收）

反复"制造误差 → 校正"，看每次落点是否一致：

```bash
# 每次循环:
#   RViz 点 2D Pose Estimate 给一个错位姿
ros2 service call /apriltag_localizer_node/relocalize std_srvs/srv/Trigger
#   记录校正后的 /amcl_pose
```

重复 **10 次**，统计校正后位姿的标准差。

> 验收标准：**校正重复性 < 2cm / < 0.5°** 即非常理想。

### 5. 边界与异常场景

| 场景 | 期望行为 |
|---|---|
| 车离 tag 很远（> 2m） | 检不出 → 不校正（不误动作） |
| 光照突变 / 被遮挡 | 检不出 → 不校正 |
| 在别处误检到同名 tag | 距 home > `max_align_error` → 拒绝校正 |
| 连续多帧都能识别 | `auto_correct_cooldown` 生效，不会反复发 `/initialpose` |

> 💡 **离线快速验证**：标定/稳定性调试期间，可先用**离线图片测试**（`apriltag_image_test.py`）确认算法层面没问题，再上实时。
