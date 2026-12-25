# 窄道中心线跟踪消息(供跟随节点直接使用, 不再解析 Marker)
std_msgs/Header header
bool valid          # 当前是否检测到有效中心线
float32 e           # 机器人相对中心线的横偏 m (左正右负)
float32 phi         # 走廊方向在机器人系下的航偏 rad
float32 center_x    # 中心线在机器人系下的位置 x
float32 center_y    # 中心线在机器人系下的位置 y
float32 dist_l      # 左侧墙距离 m (-1=无)
float32 dist_r      # 右侧墙距离 m (-1=无)
float32 margin      # 最近墙余量 m (-1=无)
