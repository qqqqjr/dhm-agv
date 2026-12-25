# 窄道打滑检测与拖距补偿 数学模型（对齐 corridor_track.py 当前实现）

> 本文档描述 **代码现状**，以 `scripts/corridor_track.py` 为准。
> 网页草稿中的若干设计项（D2/D3 判据、状态机滞环、门控 $g(t)$、$v_{est}$ 融合、
> 角速度速率限制）在代码中**尚未实现**，见文末「网页稿与代码的差异」。

## 记号约定

- $\omega$：车体横摆角速度（yaw rate）；$\omega_{imu}$：IMU 裸陀螺 z 轴（约 136 Hz，缓存于样本队列）。
- $\omega_{wheel}$：纯编码器里程计 /wheel_odom 的 `twist.angular.z`（20 Hz）。
  注意 /odom 是 wt61_imu EKF 融合产物（角速度 IMU 主导），用它算残差恒 $\approx 0$，**不能**用。
- $e$：横偏；$\phi$：航偏；margin：最近墙余量（均来自 corridor_viz 发布的 CorridorCenter 消息）。
- 节拍：控制 20 Hz，轮速里程计 20 Hz，IMU 约 136 Hz。
  （20 Hz 仅走廊任务期间：corridor_follow_server 在任务开始/结束时经 `/odom_node/set_parameters`
  在线切换 publish_rate（20↔10 Hz），任务连续执行不重启节点；Nav2/MPPI 导航时段保持 10 Hz。）

## 第一层 被控对象

差速运动学：

$$\dot{x} = v\cos\theta, \qquad \dot{y} = v\sin\theta, \qquad \dot{\theta} = \omega$$

偏航内环（一阶惯性，单位直流增益），扰动同点注入：

$$\tau\dot{\omega} + \omega = \omega_{in} + d_{caster} + d_{slip}$$

$d_{caster}$：万向轮拖距回正力矩折算量，稳态为主；$d_{slip}$：不对称滑移折算量，瞬态为主。

**建模假设 A1**（代码注释同此）：脚轮被动，拖距带动的偏航不出现在编码器转速中，
因此 $\omega_{imu} - \omega_{wheel}$ 含有拖距扰动可观测量。

## 第二层 任务外环

误差动力学（直走廊 $\kappa = 0$）：

$$\dot{e} = v\sin\phi \approx v\phi, \qquad \dot{\phi} = \omega$$

外环输出（corridor_track.py:494）：

$$\omega_d = k_\phi \phi + k_e e, \qquad v_d = v_{fwd}$$

当前参数：$k_\phi = 1.2$，$k_e = 0.6$，$v_{fwd} = 0.10$ m/s（常数）。

## 第三层 状态估计

代码中**没有** $v_{est}$ 融合、不用 $a_{imu}$、不算滑移率 $s_v$。估计层只有角速度通道：

- $\omega_{imu}$：裸陀螺直用，样本带 header 时间戳入缓存（容量 1000）。
- $\omega_{wheel}$：/wheel_odom 纯编码器推算。

**时间对齐**（关键，corridor_track.py:297-316）：/wheel_odom 仅 20 Hz 且与 IMU 有传输错位，
直接相减会把「角速度变化率 × 时间错位」当成残差（振荡时达 0.03 rad/s，与真扰动同量级）。
做法：wheel_odom 到达时，按其 header 时间戳加固定偏移在 IMU 缓存中**线性插值**取同一时刻的 $\omega_{imu}$：

$$\tilde{\omega}_k = \omega_{imu}\left(t_k + t_{off}\right) - \omega_{wheel}(t_k), \qquad t_{off} = -0.075\ \text{s（20Hz 后初值，待实车复标；10Hz 时代为 } -0.1\text{）}$$

即：**不是**网页稿的 20 Hz 零阶保持方案，而是 wheel_odom 到达触发（20 Hz）+ 插值对齐，零阶保持锯齿伪影在源头被消除。

## 第四层 检测（快通道，单判据峰值）

对齐基准与慢通道相同（wheel 样本自身 header 戳，不用 $t_{now}$——避免 $\omega$ 阶跃时
0~0.1 s 随机年龄的伪差，代价是检测反映约 0.1 s 前的状态）。每个控制拍（20 Hz）取一次 raw 差值入滑窗
（corridor_track.py:444-469）：

$$W(t) = \left\{\, \omega_{imu}(t_w + t_{off}) - \omega_{wheel}(t_w) \ \middle|\ \text{采样时刻} \in (t - T_{win},\ t]\, \right\}, \qquad T_{win} = 0.2\ \text{s}$$

判据为窗内**峰值**（不是网页稿的均值 $\bar{\omega}_{tilde}$）：

$$D:\quad \max_{w \in W(t)} |w| > \theta_{det}, \qquad \theta_{det} = 0.05\ \text{rad/s}$$

触发则当拍发零速，**停车等待**（非锁存，条件消失自动恢复）。无 N/M 帧确认、无滞环（等效 $N=1$）。
窗口 0.2 s × 20 Hz = 4 个样本。

失效探测：wheel_odom 与 IMU 都在却持续 1 s 取不到对齐样本，告警一次（IMU 与节点时钟域不一致时
快检形同虚设，corridor_track.py:455-465）。

## 第五层 整形与安全

常态整形（代码现状）：**无速率限制器**，只有幅值限幅（corridor_track.py:520-521）：

$$v_{in} = v_{fwd}, \qquad \omega_{in} = \operatorname{sat}\left(\omega_d - k_{res}\hat{\omega}_{tilde},\ \pm\omega_{max}\right), \qquad \omega_{max} = 0.2\ \text{rad/s}$$

安全判据全部为「当拍发零速、停车等待、条件恢复自动继续」，按代码内检查顺序
（corridor_track.py:411-491）：

$$
\begin{aligned}
&\text{S0 中心线：无消息 / invalid / 超时 } > 0.4\ \text{s} \\
&\text{S1 近墙：}\ \text{margin} < \text{margin}_{stop} = 0.02\ \text{m} \\
&\text{S2 快检：}\ \max|W| > \theta_{det} \quad \text{（第四层）} \\
&\text{S3 偏差：}\ |\phi| > 0.12 \ \lor\ |e| > 0.05
\end{aligned}
$$

任一触发 $\Rightarrow v_{in} = \omega_{in} = 0$（本拍），不锁存、无「保持至 EXIT」语义。
margin 是激光最近墙余量（直接物理量），正式场景净裕量约 1 cm，阈值取 2~3 cm：
雷达噪声 + 一帧响应 + 停车执行行程（约 1 cm）都要算进阈值。

## 第六层 补偿通道（慢通道）

低通为指数滑动平均，在 wheel_odom 到达时更新（20 Hz，corridor_track.py:314-316）：

$$\hat{\omega}_{tilde} \leftarrow (1 - \alpha)\,\hat{\omega}_{tilde} + \alpha\,\tilde{\omega}_k, \qquad \alpha = 0.105$$

20 Hz 更新下时间常数约 0.45 s（与 10 Hz 时代 α=0.2 等效）。补偿**恒在**（`enable_trail_comp` 可关），**无门控 $g(t)$**：

$$\omega_{in} = \operatorname{sat}\big(\underbrace{k_\phi \phi + k_e e}_{\omega_d} -\ k_{res}\,\hat{\omega}_{tilde},\ \pm\omega_{max}\big), \qquad k_{res} = 0.5\ \text{（}<1\text{ 防反馈震荡，整定从 0.2 起步）}$$

注意补偿在限幅**之前**叠加，与外环共用 ±0.2 rad/s 预算（代码 TODO 第 4 条：
若 $\phi$ 收敛变慢，检查补偿是否占满限幅）。

## 总装

$$\tau\dot{\omega} + \omega = \operatorname{sat}\big(\omega_d - k_{res}\hat{\omega}_{tilde},\ \pm\omega_{max}\big) + d_{caster} + d_{slip}$$

由假设 A1，$\omega_{wheel}$ 不含 $d_{caster}$，稳态下 $\hat{\omega}_{tilde} \approx d_{caster}$，
故 $\omega \to \omega_d + (1 - k_{res})\,d_{caster}$，$k_{res} \to 1$ 时内环等价无扰
（符号约定：残差 = IMU − wheel，补偿取**减**号，与代码 `omega -= k_residual * residual` 一致；
IMU 装反或 /wheel_odom 符号约定相反时补偿会放大扰动，代码 TODO 第 1 条待实车验证）。

**无代数环**：残差与检测只依赖量测量 $\omega_{imu}$、$\omega_{wheel}$，不依赖补偿输出。

## 参数清单（代码当前默认值）

| 参数 | 代码值 | 说明 |
|---|---|---|
| $v_{fwd}$ | 0.10 m/s | 恒定前进速度 |
| $\omega_{max}$ | 0.2 rad/s | 角速度限幅（原 0.3） |
| $k_\phi$, $k_e$ | 1.2, 0.6 | 外环增益 |
| $k_{res}$ | 0.5 | 残差补偿增益，整定从 0.2 起步 |
| $\alpha$ | 0.105 | 残差 EMA 系数，20 Hz 下 $\tau \approx 0.45$ s，与 $k_{res}$ 成组整定 |
| $t_{off}$ | −0.075 s | wheel_odom 固定延迟补偿，20Hz 后初值待实车复标（10Hz 时代标定为 −0.1 s）；换底盘需重标（判据：残差与 $d\omega/dt$ 同相摆动时每次 ±0.02 微调） |
| $T_{win}$ | 0.2 s | 快检滑窗（4 样本） |
| $\theta_{det}$ | 0.05 rad/s | 快检峰值阈值 |
| margin$_{stop}$ | 0.02 m | 正式 0.02~0.03 |
| limit$_e$ | 0.05 m | 正式 0.05~0.07，调试期曾放宽 0.18 |
| limit$_\phi$ | 0.12 rad | 约 6.9° |
| lost$_{timeout}$ | 0.4 s | 中心线超时 |
| $\tau$（内环） | 待拟合 | 阶跃响应辨识 |

## 网页稿与代码的差异

| 网页稿设计项 | 代码现状 |
|---|---|
| D1 滑窗均值 $> 3\sigma$ | 滑窗**峰值** $> \theta_{det}$（0.05 rad/s 固定阈值，非 $3\sigma$ 自适应） |
| D2 低速失配、D3 滑移率 | **未实现**（无 $v_{est}$ 融合、不用 $a_{imu}$） |
| 状态机 ENTER/EXIT、N/M 帧、滞环 | **未实现**，单帧触发、非锁存停车等待 |
| flag = 1 停车保持至 EXIT | 无 flag；各安全判据当拍发零速，条件消失即恢复 |
| 门控 $g(t)$ 与 $T_{fade}$ | **未实现**，补偿恒在（仅 `enable_trail_comp` 总开关） |
| 角速度速率限制 $\alpha_{corr}$ | **未实现**，只有 ±$\omega_{max}$ 限幅 |
| 残差 20 Hz 计算 + 轮速零阶保持 | wheel_odom 到达触发（20 Hz）+ IMU 插值对齐（含 −0.075 s 固定延迟，待复标） |
| $v_1 = \min(v_d, v_{corr})$ | 冗余，$v_d$ 即常数 $v_{fwd}$，代码直接下发 |

## 与框图对应关系

图 1 的检测层 D1 框对应第四层（峰值判据，输入注明「对齐后 raw 差值，20 Hz 入窗」），
限幅与安全停车对应第五层，补偿通路的 EMA 低通对应第六层（无 $g(t)$ 乘法器，
补偿恒接）。$v_{est}$ 框在当前实现中不存在，框图若保留需标注「未实现」。
