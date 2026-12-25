# V 形充电桩识别结果 (机器人 base_frame 下)
std_msgs/Header header

bool    valid              # 是否稳定检测到 (多帧校验通过)

# 顶点 (V 的凹顶点): 两条边延长线的交点, 激光/底盘坐标系
float32 apex_x
float32 apex_y

# 充电触点: 顶点沿中轴线向机器人方向偏移 Offset 的点 (实际对接目标)
float32 contact_x
float32 contact_y

# 轴方向单位向量 (顶点 -> 机器人侧, 即中轴线朝向)
float32 axis_x
float32 axis_y

# V 形几何
float32 half_angle_deg    # 半角 (内角的一半)
float32 inner_angle_deg   # 内角 (两翼夹角, 设计值约 100°)
float32 arm_length        # 平均翼长 (顶点到翼端)

# 半角点 (沿两翼取 arm_pick_dist 处的端点, 仅可视化用)
float32 arm_l_x
float32 arm_l_y
float32 arm_r_x
float32 arm_r_y

# 评价
float32 apex_dist          # 顶点到机器人的距离
float32 confidence        # 0~1 (inlier 均值 + 多帧一致度)
uint8   stable_frames     # 连续稳定帧数
