#!/usr/bin/env python3
"""一键标定 tag_yaw / tag_position。

前提
----
1. apriltag_localizer 节点正在运行, 并且**能看到 tag**;
2. 车停在你要定义为"起始点"的位置上**静止不动**;
3. AMCL 已收敛, 并且这一刻的 AMCL 是准的(RViz 里激光与地图墙线贴合)。

用法
----
  ros2 run apriltag_ros calibrate_tag.py

它会自动:
  * 采样 AMCL 真值 /amcl_pose 与 AprilTag 观测 reloc_debug;
  * 从运行中的节点读回当前 tag_yaw / tag_position / home_*;
  * 先按角度补偿算出新 tag_yaw, 再用新角度反推新 tag_position;
  * 打印可直接粘贴进 yaml 的值, 以及一条"免重编译"的参数覆盖启动命令。

原理(与 docs/calibration_guide.md 一致)
---------------------------------------
节点算出的车体位置满足  t = Rz(tag_yaw) · u + tag_position, 其中 u 只由观测决定。
于是:
    u      = Rz(-θ1) · (t1 - p1)            由当前参数与观测反解
    θ2     = θ1 + (yaw_amcl - yaw_观测)      角度 1:1 传递
    p2     = t_amcl - Rz(θ2) · u             让输出等于 AMCL
注: 这里用的是"一次到位"公式; 标完后建议再跑一次验证, 若还有小残差再走一轮。
"""
import math
import os
import re
import shutil
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from std_msgs.msg import Float32MultiArray

# /amcl_pose 的发布 QoS 是 RELIABLE + TRANSIENT_LOCAL, 而且 AMCL 只在位姿刷新时
# 才发消息。必须用 TRANSIENT_LOCAL 订阅: 这样**立刻就能拿到最后一帧已发布的数据**,
# 不必等下一次发布(用 VOLATILE 订阅会一直等不到 —— 这就是之前"发布者=1 但收不到"
# 的原因; 而 `ros2 topic echo --once` 能出数, 正是因为它读的是缓存的那一帧)。
AMCL_QOS = QoSProfile(
    depth=10,
    history=HistoryPolicy.KEEP_LAST,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

# 其它话题用最"宽容"的订阅 QoS: best_effort + volatile 对 best_effort 和 reliable
# 两种发布者都兼容。
COMPAT_QOS = QoSProfile(
    depth=10,
    history=HistoryPolicy.KEEP_LAST,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)


def wrap(a):
    """把角度规整到 (-pi, pi]。"""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a <= -math.pi:
        a += 2.0 * math.pi
    return a


def rz(a, v):
    """绕 z 轴旋转向量。"""
    c, s = math.cos(a), math.sin(a)
    return (c * v[0] - s * v[1], s * v[0] + c * v[1])


def circ_mean(vals):
    """角度圆均值, 避免 ±pi 附近平均出错。"""
    return math.atan2(sum(math.sin(v) for v in vals) / len(vals),
                      sum(math.cos(v) for v in vals) / len(vals))


def set_param_in_yaml(text, key, value_str):
    """按行替换 yaml 里某个参数的值, 保留全部注释(不用 pyyaml, 免得注释被吃掉)。

    只替换"行首非注释"的那一行, 返回 (新文本, 是否命中)。
    """
    pat = re.compile(r'^(\s*)' + re.escape(key) + r'\s*:\s*(.*?)(\s*#.*)?$')
    out = []
    hit = False
    for line in text.splitlines():
        if not hit and not line.lstrip().startswith('#'):
            m = pat.match(line)
            if m:
                indent, _, comment = m.group(1), m.group(2), m.group(3) or ''
                out.append(f'{indent}{key}: {value_str}{comment}')
                hit = True
                continue
        out.append(line)
    return '\n'.join(out) + '\n', hit


class Calibrator(Node):
    def __init__(self):
        super().__init__('apriltag_tag_calibrator')
        self.declare_parameter('target_node', '/apriltag_localizer_node')
        self.declare_parameter('amcl_topic', '/amcl_pose')
        self.declare_parameter(
            'debug_topic', '/apriltag_localizer_node/reloc_debug')
        self.declare_parameter('samples', 30)
        self.declare_parameter('timeout', 20.0)
        # apply=true 时把标定结果直接写回 yaml(自动备份 .bak), 省去手抄数字
        self.declare_parameter('apply', False)
        self.declare_parameter(
            'yaml_path',
            '~/agv_robot/src/apriltag_ros/config/apriltag_localizer.yaml')

        self.amcl = []
        self.obs = []
        self.amcl_topic = str(self.get_parameter('amcl_topic').value)
        self.debug_topic = str(self.get_parameter('debug_topic').value)
        self.create_subscription(
            PoseWithCovarianceStamped, self.amcl_topic, self._amcl_cb,
            AMCL_QOS)
        self.create_subscription(
            Float32MultiArray, self.debug_topic, self._obs_cb, COMPAT_QOS)
        self.get_logger().info(
            f'订阅: {self.amcl_topic} (AMCL 真值) + {self.debug_topic} (tag 观测)')

    def _amcl_cb(self, msg):
        p = msg.pose.pose
        q = p.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.amcl.append((p.position.x, p.position.y, yaw))

    def _obs_cb(self, msg):
        if len(msg.data) >= 3:
            self.obs.append((float(msg.data[0]), float(msg.data[1]),
                             float(msg.data[2])))

    def collect(self):
        n = int(self.get_parameter('samples').value)
        tmo = float(self.get_parameter('timeout').value)
        t0 = time.time()
        while time.time() - t0 < tmo:
            rclpy.spin_once(self, timeout_sec=0.1)
            if len(self.amcl) >= n and len(self.obs) >= n:
                break
        if len(self.amcl) < 3:
            raise RuntimeError(
                f'没收到 {self.amcl_topic} 的消息 '
                f'(当前发布者数量={self.count_publishers(self.amcl_topic)})。\n'
                f'  * 数量=0 -> AMCL 没在跑, 或话题名/命名空间不对;\n'
                f'  * 数量>0 -> 节点在, 但没在发数据。最常见原因是 '
                f'AMCL 的 lifecycle 没被激活, 或雷达没数据。\n'
                f'  依次执行:\n'
                f'    ros2 lifecycle get /amcl                 # 应为 active\n'
                f'    ros2 topic hz /scan                      # 雷达是否有数据\n'
                f'    ros2 topic info {self.amcl_topic} --verbose   # 看 QoS 与发布者')
        if len(self.obs) < 3:
            raise RuntimeError(
                f'没收到 {self.debug_topic} 的消息 '
                f'(当前发布者数量={self.count_publishers(self.debug_topic)})。'
                f'确认 AprilTag 节点在运行、且此刻能看到 tag。')

    def read_params(self, names):
        cli = self.create_client(
            GetParameters,
            self.get_parameter('target_node').value + '/get_parameters')
        if not cli.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(
                f'拿不到 {self.get_parameter("target_node").value} 的参数服务, '
                f'确认节点在运行')
        req = GetParameters.Request()
        req.names = names
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        out = {}
        for name, val in zip(names, fut.result().values):
            if val.type == ParameterType.PARAMETER_DOUBLE:
                out[name] = float(val.double_value)
            elif val.type == ParameterType.PARAMETER_DOUBLE_ARRAY:
                out[name] = [float(x) for x in val.double_array_value]
            else:
                raise RuntimeError(f'参数 {name} 类型异常(type={val.type})')
        return out


def _build_parser():
    import argparse

    p = argparse.ArgumentParser(
        prog='calibrate_tag.py',
        description='标定 tag_yaw / tag_position。默认自动采集; 也可手动喂数。',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=(
            '手动模式(不需要 ROS 在跑; 数字全部照抄屏幕原值, 不用换算):\n'
            '  --tag-yaw  当前 tag_yaw (从 config/apriltag_localizer.yaml 抄)\n'
            '  --tag-pos  当前 tag_position 的 x y (同上)\n'
            '  --obs      reloc_debug 的前三个数: x y yaw(弧度)\n'
            '  --amcl     /amcl_pose 的 x y 和四元数的 z w\n'
            '例:\n'
            '  python3 calibrate_tag.py --tag-yaw 1.8575 --tag-pos 3.7379 0.6977 '
            '--obs 2.448 0.480 0.1538 --amcl 3.2712 0.8403 -0.6763 0.7366 --apply'))
    p.add_argument('--tag-yaw', type=float, help='当前 tag_yaw(弧度)')
    p.add_argument('--tag-pos', type=float, nargs=2, metavar=('X', 'Y'),
                   help='当前 tag_position 的 x y')
    p.add_argument('--obs', type=float, nargs=3, metavar=('X', 'Y', 'YAW_RAD'),
                   help='reloc_debug 的前三项(x y yaw弧度)')
    p.add_argument('--amcl', type=float, nargs=4, metavar=('X', 'Y', 'QZ', 'QW'),
                   help='/amcl_pose 的 x y 与四元数 z w')
    p.add_argument('--tag-z', type=float, default=0.5,
                   help='tag 中心高度(写回时用, 默认 0.5)')
    p.add_argument('--apply', action='store_true',
                   help='直接写回 yaml(自动备份 .bak)')
    p.add_argument('--keep-home', action='store_true',
                   help='只写 tag_position/tag_yaw, 不动 home_*。'
                        '当"标定位置"不是"平时停车位置"时用它')
    p.add_argument('--yaml', default=os.path.expanduser(
        '~/agv_robot/src/apriltag_ros/config/apriltag_localizer.yaml'))
    return p


def _write_yaml(path, vals):
    """把 (参数名, 值字符串) 列表写回 yaml, 保留注释。"""
    try:
        with open(path, 'r', encoding='utf-8') as fh:
            txt = fh.read()
        missed = []
        for k, v in vals:
            txt, hit = set_param_in_yaml(txt, k, v)
            if not hit:
                missed.append(k)
        if missed:
            print(f'\n!! 这些参数没在文件里找到, 未写入: {missed}')
            return
        shutil.copyfile(path, path + '.bak')
        with open(path, 'w', encoding='utf-8') as fh:
            fh.write(txt)
        print(f'\n已写入: {path}\n   (备份: {path}.bak)')
        print('   下一步: 重启 AprilTag 节点即生效(不确定就先 colcon build 一次)')
    except OSError as exc:
        print(f'\n!! 写文件失败: {exc}')


def _solve_calib(theta1, p1, t1, yaw1, ta, yawa):
    """核心公式: 由当前参数 + 观测 + AMCL 真值 反解新的 tag_yaw / tag_position。

    节点算出的车体位置满足  t = Rz(tag_yaw)·u + tag_position, 其中 u 只由观测决定。
    所以: u = Rz(-θ1)·(t1-p1);  θ2 = θ1 + (yaw_amcl - yaw_obs);  p2 = t_amcl - Rz(θ2)·u
    """
    theta2 = wrap(theta1 + wrap(yawa - yaw1))
    u = rz(-theta1, (t1[0] - p1[0], t1[1] - p1[1]))
    rot = rz(theta2, u)
    p2 = (ta[0] - rot[0], ta[1] - rot[1])
    return theta2, p2


def _run_manual(opt, parser):
    if (opt.tag_yaw is None or opt.tag_pos is None or opt.obs is None
            or opt.amcl is None):
        parser.error('手动模式要同时给齐: --tag-yaw --tag-pos --obs --amcl')
    theta1 = opt.tag_yaw
    p1 = (opt.tag_pos[0], opt.tag_pos[1])
    t1 = (opt.obs[0], opt.obs[1])
    yaw1 = opt.obs[2]
    ta = (opt.amcl[0], opt.amcl[1])
    yawa = 2.0 * math.atan2(opt.amcl[2], opt.amcl[3])   # 四元数(z,w) -> yaw

    theta2, p2 = _solve_calib(theta1, p1, t1, yaw1, ta, yawa)
    print('\n================ 手动标定结果 ================')
    print(f'输入: tag_yaw={theta1:.6f}  tag_position=[{p1[0]:.4f}, {p1[1]:.4f}]')
    print(f'      AMCL 真值 = ({ta[0]:.4f}, {ta[1]:.4f})  '
          f'yaw={math.degrees(yawa):.2f}°')
    print(f'      tag 观测  = ({t1[0]:.4f}, {t1[1]:.4f})  '
          f'yaw={math.degrees(yaw1):.2f}°')
    print(f'      观测 vs 真值: 位置差 '
          f'{math.hypot(ta[0]-t1[0], ta[1]-t1[1])*100:.1f} cm, '
          f'角度差 {math.degrees(wrap(yawa-yaw1)):.2f}°')
    vals = [('tag_position', f'[{p2[0]:.4f}, {p2[1]:.4f}, {opt.tag_z:.3f}]'),
            ('tag_yaw', f'{theta2:.6f}'),
            ('home_x', f'{ta[0]:.4f}'),
            ('home_y', f'{ta[1]:.4f}'),
            ('home_yaw', f'{yawa:.6f}')]
    print('\n---- 写进 config/apriltag_localizer.yaml ----')
    if opt.keep_home:
        print('(--keep-home: 只写前两项, home_* 保持不变)')
        vals = vals[:2]
    for k, v in vals:
        print(f'{k}: {v}')
    if opt.apply:
        _write_yaml(opt.yaml, vals)
    elif opt.keep_home:
        print('\n(想自动写入, 加 --apply)')
    else:
        print('\n注意: home_* 表示"平时停车位置"的位姿。若本次标定位置不是那个位置,\n'
              '      请加 --keep-home 避免写错。')
        print('(想自动写入, 加 --apply)')
    print('\n验证: 重启 AprilTag 节点后 echo 一次 reloc_debug, '
          '前两项应≈AMCL 的 x,y, 第三项应≈yaw')


def main(args=None):
    parser = _build_parser()
    opt, _unknown = parser.parse_known_args()
    if opt.obs is not None or opt.tag_yaw is not None:
        _run_manual(opt, parser)
        return
    rclpy.init(args=args)
    node = Calibrator()
    try:
        node.get_logger().info('采集中(保持车静止)...')
        node.collect()
        par = node.read_params(
            ['tag_yaw', 'tag_position', 'home_x', 'home_y', 'home_yaw'])

        n = min(len(node.amcl), len(node.obs))
        ta = (sum(a[0] for a in node.amcl) / len(node.amcl),
              sum(a[1] for a in node.amcl) / len(node.amcl))
        yawa = circ_mean([a[2] for a in node.amcl])
        t1 = (sum(o[0] for o in node.obs[:n]) / n,
              sum(o[1] for o in node.obs[:n]) / n)
        yaw1 = circ_mean([o[2] for o in node.obs[:n]])

        theta1 = par['tag_yaw']
        p1 = par['tag_position'][:2]

        theta2 = wrap(theta1 + wrap(yawa - yaw1))
        u = rz(-theta1, (t1[0] - p1[0], t1[1] - p1[1]))
        rot = rz(theta2, u)
        p2 = (ta[0] - rot[0], ta[1] - rot[1])

        print('\n================ 采集结果 ================')
        print(f'输入: 当前 tag_yaw    = {theta1:.6f} rad ({math.degrees(theta1):.2f}°)')
        print(f'      当前 tag_position = [{p1[0]:.4f}, {p1[1]:.4f}]')
        print(f'      AMCL 真值  = ({ta[0]:.4f}, {ta[1]:.4f})  '
              f'yaw={math.degrees(yawa):.2f}°')
        print(f'      tag 观测   = ({t1[0]:.4f}, {t1[1]:.4f})  '
              f'yaw={math.degrees(yaw1):.2f}°   (采样 {n} 帧)')
        print(f'      观测 vs 真值: 位置差 '
              f'{math.hypot(ta[0]-t1[0], ta[1]-t1[1])*100:.1f} cm, '
              f'角度差 {math.degrees(wrap(yawa-yaw1)):.2f}°')
        print('\n================ 标定结果 ================')
        print(f'tag_yaw      = {theta2:.6f}      '
              f'(原值 {theta1:.6f}, 变化 {math.degrees(wrap(theta2-theta1)):+.2f}°)')
        print(f'tag_position = [{p2[0]:.4f}, {p2[1]:.4f}, '
              f'{par["tag_position"][2]:.3f}]')
        print(f'home_x       = {ta[0]:.4f}')
        print(f'home_y       = {ta[1]:.4f}')
        print(f'home_yaw     = {yawa:.6f}')
        z = par['tag_position'][2]
        vals = [
            ('tag_position', f'[{p2[0]:.4f}, {p2[1]:.4f}, {z:.3f}]'),
            ('tag_yaw', f'{theta2:.6f}'),
            ('home_x', f'{ta[0]:.4f}'),
            ('home_y', f'{ta[1]:.4f}'),
            ('home_yaw', f'{yawa:.6f}'),
        ]
        print('\n---- 需要写进 config/apriltag_localizer.yaml 的值 ----')
        for k, v in vals:
            print(f'{k}: {v}')

        if bool(node.get_parameter('apply').value):
            path = os.path.expanduser(
                str(node.get_parameter('yaml_path').value))
            try:
                with open(path, 'r', encoding='utf-8') as fh:
                    txt = fh.read()
                missed = []
                for k, v in vals:
                    txt, hit = set_param_in_yaml(txt, k, v)
                    if not hit:
                        missed.append(k)
                if missed:
                    print(f'\n!! 下列参数没在文件里找到, 未写入: {missed}')
                else:
                    shutil.copyfile(path, path + '.bak')
                    with open(path, 'w', encoding='utf-8') as fh:
                        fh.write(txt)
                    print(f'\n已自动写入: {path}')
                    print(f'   (原文件备份在 {path}.bak)')
                    print('   下一步: 重启 T3 节点即生效(不确定就先 colcon build 一次)')
            except OSError as exc:
                print(f'\n!! 写文件失败: {exc}')
        else:
            print('\n(想自动写入, 加参数: --ros-args -p apply:=true)')

        print('\n验证: 重启 T3 后再 echo 一次 reloc_debug, 前两项应≈AMCL 的 x,y, '
              '第三项应≈yaw (误差 <3cm / <1°)')
    except RuntimeError as exc:
        node.get_logger().error(str(exc))
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
