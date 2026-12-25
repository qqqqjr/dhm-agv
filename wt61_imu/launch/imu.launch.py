"""
WT61 IMU 节点启动文件。

用法:
  ros2 launch wt61_imu imu.launch.py
  ros2 launch wt61_imu imu.launch.py port:=/dev/ttyUSB0 baud:=115200

调参要点（打滑走偏场景）:
  先录 bag 看 /odom_ekf/slip_level：打滑时应该冲到 1.0，平路应该稳定在 0。
  若平路就频繁跳动 -> 判据过于灵敏，调大 slip_v_dead / slip_accel_dead；
  若真打滑时不跳 -> 调小它们。

  slip_v_dead      主判据死区 m/s（轮速与 IMU 积分速度之差），抓持续打滑
  slip_v_full      主判据完全打滑阈值 m/s
  slip_accel_dead  辅判据死区 m/s^2，起步/急停容易误报时调大
  slip_accel_full  辅判据完全打滑阈值 m/s^2
  slip_gain        打滑时轮速噪声放大倍数，越大越不信轮速（默认 499 -> 放大 500 倍）
  r_vx_imu         打滑时 IMU 速度的噪声，越小越信 IMU（这是把 vx 拉住的主力）
  r_vx             抓地时的轮速噪声，越小越信轮速（收敛快但抗打滑差）
  r_wz             IMU 角速度噪声，越小越信 IMU 航向
  q_vx / q_wz      过程噪声密度（每秒），越大越信观测、越小越平滑
  slip_max_hold    连续打滑超过它就强制回到轮速，避免 IMU 积分长时间漂移
  accel_axis       IMU 哪根轴指向车头方向，装反了用 '-x'
  wheel_vx_sign    编码器线速度符号，与 IMU 加速度方向相反时取 -1.0
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'port', default_value='/dev/ttyS0',
            description='IMU 串口设备路径'),
        DeclareLaunchArgument(
            'baud', default_value='115200',
            description='串口波特率'),
        DeclareLaunchArgument(
            'frame_id', default_value='imu_link',
            description='IMU 坐标系 ID'),

        # ---- 观测噪声 ----
        DeclareLaunchArgument(
            'r_vx', default_value='0.005',
            description='EKF 轮速观测噪声(越小越信轮速)'),
        DeclareLaunchArgument(
            'r_wz', default_value='0.02',
            description='EKF IMU 角速度观测噪声(越小越信IMU, 单侧打滑时起作用)'),

        # ---- 过程噪声密度(每秒, 内部乘 dt) ----
        DeclareLaunchArgument(
            'q_vx', default_value='0.30',
            description='纵向加速度不确定性密度(越小越平滑, 越大越快地跟随轮速)'),
        DeclareLaunchArgument(
            'q_wz', default_value='0.50',
            description='角加速度不确定性密度'),

        DeclareLaunchArgument(
            'r_vx_imu', default_value='0.02',
            description='IMU 积分速度的观测噪声(打滑时启用, 越小越信IMU)'),

        # ---- 打滑检测 ----
        DeclareLaunchArgument(
            'slip_enable', default_value='true',
            description='是否启用打滑检测与轮速自适应降权'),
        DeclareLaunchArgument(
            'slip_v_dead', default_value='0.15',
            description='主判据: 轮速与IMU积分速度之差的死区 m/s(抓持续打滑)'),
        DeclareLaunchArgument(
            'slip_v_full', default_value='0.45',
            description='主判据: 达到该差值算完全打滑 m/s'),
        DeclareLaunchArgument(
            'slip_accel_dead', default_value='1.2',
            description='辅判据: 加速度差死区 m/s^2(调小更灵敏, 但起步易误报)'),
        DeclareLaunchArgument(
            'slip_accel_full', default_value='3.5',
            description='辅判据: 纵向完全打滑阈值 m/s^2'),
        DeclareLaunchArgument(
            'slip_yaw_dead', default_value='0.15',
            description='航向打滑判据死区 rad/s'),
        DeclareLaunchArgument(
            'slip_yaw_full', default_value='0.60',
            description='航向完全打滑阈值 rad/s'),
        DeclareLaunchArgument(
            'slip_gain', default_value='499.0',
            description='完全打滑时轮速噪声放大倍数'),
        DeclareLaunchArgument(
            'slip_vx_tau', default_value='0.5',
            description='打滑时 vx 阻尼时间常数 s(0=关闭)'),
        DeclareLaunchArgument(
            'slip_hold', default_value='0.2',
            description='slip 高于此值时 IMU 速度停止跟随轮速, 转为纯积分'),
        DeclareLaunchArgument(
            'vx_imu_leak', default_value='0.2',
            description='未打滑时 IMU 速度跟随轮速的速率, 防积分漂移'),
        DeclareLaunchArgument(
            'slip_max_hold', default_value='3.0',
            description='连续打滑超过这么久就强制退出回到轮速 s(0=不限)'),

        # ---- 安装方向 ----
        DeclareLaunchArgument(
            'accel_axis', default_value='x',
            description="IMU 指向车头的加速度轴: x/-x/y/-y"),
        DeclareLaunchArgument(
            'wheel_vx_sign', default_value='1.0',
            description='编码器线速度符号, 装反取 -1.0'),
        DeclareLaunchArgument(
            'wheel_wz_sign', default_value='1.0',
            description='编码器角速度符号, 装反取 -1.0'),

        Node(
            package='wt61_imu',
            executable='imu_node',
            name='wt61_imu_node',
            output='screen',
            parameters=[{
                'port': LaunchConfiguration('port'),
                'baud': LaunchConfiguration('baud'),
                'frame_id': LaunchConfiguration('frame_id'),
            }],
        ),
        Node(
            package='wt61_imu',
            executable='odom_ekf_node',
            name='odom_ekf_node',
            output='screen',
            parameters=[{
                'r_vx': LaunchConfiguration('r_vx'),
                'r_vx_imu': LaunchConfiguration('r_vx_imu'),
                'r_wz': LaunchConfiguration('r_wz'),
                'q_vx': LaunchConfiguration('q_vx'),
                'q_wz': LaunchConfiguration('q_wz'),
                'slip_enable': LaunchConfiguration('slip_enable'),
                'slip_v_dead': LaunchConfiguration('slip_v_dead'),
                'slip_v_full': LaunchConfiguration('slip_v_full'),
                'slip_accel_dead': LaunchConfiguration('slip_accel_dead'),
                'slip_accel_full': LaunchConfiguration('slip_accel_full'),
                'slip_yaw_dead': LaunchConfiguration('slip_yaw_dead'),
                'slip_yaw_full': LaunchConfiguration('slip_yaw_full'),
                'slip_gain': LaunchConfiguration('slip_gain'),
                'slip_vx_tau': LaunchConfiguration('slip_vx_tau'),
                'slip_hold': LaunchConfiguration('slip_hold'),
                'vx_imu_leak': LaunchConfiguration('vx_imu_leak'),
                'slip_max_hold': LaunchConfiguration('slip_max_hold'),
                'accel_axis': LaunchConfiguration('accel_axis'),
                'wheel_vx_sign': LaunchConfiguration('wheel_vx_sign'),
                'wheel_wz_sign': LaunchConfiguration('wheel_wz_sign'),
            }],
        ),
    ])
