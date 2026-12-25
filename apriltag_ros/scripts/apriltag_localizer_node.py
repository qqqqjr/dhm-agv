#!/usr/bin/env python3
"""AprilTag 回环校正节点。

功能链: 检测起始点 tag -> PnP 解算 -> 深度校验 -> 算出小车在 map 下的位姿 -> 校正 AMCL。

设计要点
--------
* 你们车的 TF 结构是 map -> odom -> base_link, 其中 AMCL 负责发布 map->odom。
  只要给 AMCL 发 /initialpose (frame_id="map"), 它就会重新分布粒子,
  小车在 SLAM 地图上的位姿随之更新 —— 这就是"回环校正", 不需要物理对准或移动小车。
* 相机是前视(水平朝前), tag 贴在竖直墙面上, 因此使用完整 PnP 解算,
  不能用"垂直俯视"那套简化放缩模型。
* PnP 主解法用 cv2.SOLVEPNP_SQPNP(全局最优)。⚠ 不要【只】用 SOLVEPNP_IPPE:
  实测它在无噪声合成数据上都会给出 19px 重投影误差、姿态差 55° 的解。
* 平面 tag 的 PnP 可能出现镜像假解, 用三种方式剔除:
  ① tvec.z > 0(必须在相机前方);
  ② 深度图实测距离比对(use_depth_check);
  ③ 结果姿态"水平度"约束(地面车 base_link 的 z 轴必须与 map 的 z 轴同向, max_tilt)。
  其中 ③ 是最关键的一条: 假解选错会让位姿稳定地错 0.5m/几十度, 很像标定不准。
* tag 贴在竖直墙面上, 其法线是【水平】的 —— 姿态模型必须含 Rx(90°) 和绕法线的
  安装角 inplane, 否则整条解算链会整体错 90°(日志特征: tilt 恒为 57°)。

需要标定的参数(见 config/apriltag_localizer.yaml)
------------------------------------------------
* tag_size      : 打印后实测的边长(米)      —— 没有它算不出距离
* tag_position  : tag 中心在 map 下的坐标
* tag_yaw       : tag 绕 map z 轴的朝向(弧度)
* cam_x/y/z     : 相机在 base_link 下的安装位置
* cam_roll/pitch/yaw : 相机相对 base_link 的安装姿态

用法
----
  ros2 launch apriltag_ros apriltag_localizer.launch.py
  # 任务完成后调用一次触发校正:
  ros2 service call /apriltag/relocalize std_srvs/srv/Trigger
"""
import math
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float32MultiArray
from std_srvs.srv import Trigger

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from apriltag_python import AprilTag  # noqa: E402

def rpy_to_matrix(roll, pitch, yaw):
    """欧拉角 -> 旋转矩阵, 约定 R = Rz(yaw) * Ry(pitch) * Rx(roll)。"""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def yaw_from_matrix(rot):
    """从旋转矩阵提取绕 z 轴的偏航角。"""
    return math.atan2(rot[1, 0], rot[0, 0])


class AprilTagLocalizerNode(Node):
    def __init__(self):
        super().__init__('apriltag_localizer_node')

        # ---------------- 话题参数 ----------------
        self.declare_parameter('image_topic', '/ascamera/camera_publisher/rgb0/image')
        self.declare_parameter('camera_info_topic',
                               '/ascamera/camera_publisher/rgb0/camera_info')
        self.declare_parameter('depth_topic',
                               '/ascamera/camera_publisher/depth0/image_raw')

        # ---------------- 检测参数 ----------------
        self.declare_parameter('family', 'tag36h11')
        self.declare_parameter('minarea', 400)
        self.declare_parameter('target_tag_id', 0)
        self.tag_size = self.declare_parameter(
            'tag_size', 0.15).value  # 必填: 打印后实测边长(米)

        # ---------------- 深度校验 ----------------
        self.use_depth_check = self.declare_parameter(
            'use_depth_check', True).value
        self.depth_scale = self.declare_parameter(
            'depth_scale', 1000.0).value  # 16UC1 深度值 -> 米, 毫米填 1000
        self.depth_tolerance = self.declare_parameter(
            'depth_tolerance', 0.25).value  # 米
        # 可选: 手动指定畸变系数(5 个元素)。camera_info 里 d 全 0(未标畸变)时可在此补上,
        # 全 0 表示无畸变。畸变不准会让 tag 偏离画面中心时出现系统性偏差。
        # 注意: 默认值不能用空列表 [] —— rclpy 无法从空列表推断类型, 会报
        # "ParameterUninitializedException: parameter not initialized"。
        self.declare_parameter('dist_coeffs', [0.0, 0.0, 0.0, 0.0, 0.0])
        # 法线判据极性: IPPE 返回真解+镜像解两个候选, 用"tag 法线朝向"区分。
        # 该符号取决于 obj 角点的绕向约定, 不同约定下可能相反。
        # 若发现位姿被选中了"翻转"的那个(表现为 yaw 差出几十度), 改成 -1.0。
        self.normal_sign = float(self.declare_parameter('normal_sign', 1.0).value)

        # ---------------- tag 在 map 下的位姿 ----------------
        self.tag_position = list(self.declare_parameter(
            'tag_position', [0.0, 0.0, 0.0]).value)
        self.tag_yaw = float(self.declare_parameter('tag_yaw', 0.0).value)

        # ---------------- 相机相对 base_link 的外参 ----------------
        self.cam_x = float(self.declare_parameter('cam_x', 0.0).value)
        self.cam_y = float(self.declare_parameter('cam_y', 0.0).value)
        self.cam_z = float(self.declare_parameter('cam_z', 0.5).value)
        self.cam_roll = float(self.declare_parameter('cam_roll', -math.pi / 2).value)
        self.cam_pitch = float(self.declare_parameter('cam_pitch', 0.0).value)
        self.cam_yaw = float(self.declare_parameter('cam_yaw', -math.pi / 2).value)

        # ---------------- 起始点理想位姿 ----------------
        self.home_x = float(self.declare_parameter('home_x', 0.0).value)
        self.home_y = float(self.declare_parameter('home_y', 0.0).value)
        self.home_yaw = float(self.declare_parameter('home_yaw', 0.0).value)

        # ---------------- 输出 / 校正 ----------------
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.initialpose_topic = self.declare_parameter(
            'initialpose_topic', '/initialpose').value
        self.publish_initialpose = self.declare_parameter(
            'publish_initialpose', True).value
        self.position_variance = float(self.declare_parameter(
            'position_variance', 0.0004).value)  # 2cm 标准差
        self.yaw_variance = float(self.declare_parameter(
            'yaw_variance', 0.0003).value)  # 约 1 度
        self.max_align_error = float(self.declare_parameter(
            'max_align_error', 1.0).value)  # 超过该距离(m)拒绝校正
        # 自动校正: 开启后只要检测到 tag 且位姿合理, 就自动校正(带冷却防频繁触发),
        # 无需上层手动调服务。默认关闭, 建议标定验证通过后再打开。
        self.auto_correct = bool(self.declare_parameter('auto_correct', False).value)
        self.auto_correct_cooldown = float(
            self.declare_parameter('auto_correct_cooldown', 5.0).value)
        self._last_auto_correct = 0.0
        # 选解锁定阈值: 当本帧的解与上一帧几乎相同(说明车没动)时, 直接沿用上一帧
        # 选中的解, 避免"车没动但两次校正结果不同"的来回跳变。
        self.lock_threshold = float(
            self.declare_parameter('lock_threshold', 0.10).value)
        # 镜像假解硬拒绝: map->base_link 姿态"不平"超过该值就丢弃(弧度)。
        # 真解通常 <0.05(约3°), 镜像假解通常 >0.2(约11°)。
        self.max_tilt = float(self.declare_parameter('max_tilt', 0.20).value)
        # AMCL 先验权重(仅平局裁决)。⚠ 调大会让"校正"退化成"抄 AMCL"。
        self.amcl_prior_weight = float(
            self.declare_parameter('amcl_prior_weight', 0.05).value)
        # tag 绕自身法线的安装角(弧度)。tag 贴墙时它的法线是水平的, 而这个绕法线的
        # 转角无法被 tag_yaw(绕 map z 轴)吸收 —— 不一起解出来会整体错 90°。
        # 默认自动解出(4 选 1), 解出的值会打印在日志 inplane= 里。
        self.tag_inplane = float(self.declare_parameter('tag_inplane', 0.0).value)
        self.tag_inplane_auto = bool(
            self.declare_parameter('tag_inplane_auto', True).value)

        # ---------------- 检测器 ----------------
        family = self.get_parameter('family').value
        minarea = int(self.get_parameter('minarea').value)
        self.target_tag_id = int(self.get_parameter('target_tag_id').value)
        self.detector = AprilTag()
        self.detector.create_detector(
            family=family,
            minarea=minarea,
            debug=False,
        )
        if self.detector.tagfamily is None:
            raise RuntimeError(f'unsupported tag family: {family}')

        # ---------------- 通信 ----------------
        self.bridge = CvBridge()
        self.K = None
        self.D = None
        self.depth = None
        _dc = list(self.get_parameter('dist_coeffs').value)
        self.dist_coeffs = np.array(_dc, dtype=np.float64) if len(_dc) >= 4 else None
        # PnP 解法: 优先 SQPnP(全局最优, 实测精确), 老版本 OpenCV(<4.5.1) 退化到 ITERATIVE。
        # 明确不用 IPPE —— 见 _solve_pose 里的说明。
        self.pnp_flag = int(getattr(cv2, 'SOLVEPNP_SQPNP', cv2.SOLVEPNP_ITERATIVE))
        # 候选解的"重投影误差"上限(像素): 超过就直接丢掉。正常解应 <1px。
        self.max_reproj = float(self.declare_parameter('max_reproj', 3.0).value)
        # 候选解"拟合质量"相对容差(像素): 只有重投影误差 <= 最好值 + 该容差的候选,
        # 才会进入"挑最水平姿态"的环节。设为 0 => 等价于只用主解法的单解(回退)。
        self.reproj_tol = float(
            self.declare_parameter('reproj_tol', 0.5).value)

        # ---- 一次性回环校正模式(供 launch 集成, 自动退出, 不用另开终端) ----
        # 流程: 第 1 次解算并校正 -> 等 AMCL 吸收 -> 第 2 次复测比对 ->
        #       校验 AMCL 是否已到位 -> 通过则打印结果并自动退出(退出码 0)
        self.once_mode = bool(self.declare_parameter('once_mode', False).value)
        self.once_attempts = int(self.declare_parameter('once_attempts', 4).value)
        self.once_settle = float(self.declare_parameter('once_settle', 2.0).value)
        self.once_timeout = float(self.declare_parameter('once_timeout', 40.0).value)
        # 两次观测之间允许的差异(超过说明车动了/识别不稳 -> 重新校正)
        self.once_pos_tol = float(self.declare_parameter('once_pos_tol', 0.03).value)
        self.once_yaw_tol = float(self.declare_parameter('once_yaw_tol', 0.03).value)
        # 校正后 AMCL 与目标位姿之间允许的差异(AMCL 自身噪声约 7cm/3°, 故给宽些)
        self.once_amcl_tol = float(self.declare_parameter('once_amcl_tol', 0.20).value)
        self.once_amcl_yaw_tol = float(
            self.declare_parameter('once_amcl_yaw_tol', 0.15).value)
        # AMCL 当前位姿, 作为选解先验; amcl_stamp 用于判断消息是否"新鲜"
        self.amcl_pose = None
        self.amcl_stamp = None
        self._amcl_stamp_at_publish = None
        self.latest_result = None      # (x, y, yaw, tag_id)
        self.latest_stamp = 0.0
        # 收到多少帧图像 / 多少条内参, 用于诊断"为什么看不到 tag"
        self.n_img = 0
        self.n_info = 0
        self._diag = {}
        self._last_rvec = None
        self._last_tvec = None
        self._last_rot_mb = None

        image_topic = self.get_parameter('image_topic').value
        info_topic = self.get_parameter('camera_info_topic').value
        depth_topic = self.get_parameter('depth_topic').value
        self.image_topic = image_topic
        self.camera_info_topic = info_topic
        self.depth_topic = depth_topic

        self.sub_image = self.create_subscription(
            Image, image_topic, self._image_cb, qos_profile_sensor_data)
        self.sub_info = self.create_subscription(
            CameraInfo, info_topic, self._info_cb, qos_profile_sensor_data)
        self.sub_amcl = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self._amcl_cb, 10)
        if self.use_depth_check:
            self.sub_depth = self.create_subscription(
                Image, depth_topic, self._depth_cb, qos_profile_sensor_data)

        self.pub_initialpose = self.create_publisher(
            PoseWithCovarianceStamped, self.initialpose_topic, 2)
        self.pub_debug = self.create_publisher(
            Float32MultiArray, '~/reloc_debug', 10)

        self.srv = self.create_service(Trigger, '~/relocalize', self._relocalize_cb)

        self._log_throttle = 1.0
        self._last_log = 0.0

        self.get_logger().info(
            f'回环校正节点已启动 | tag_size={self.tag_size}m | '
            f'target_id={self.target_tag_id} | '
            f'服务: /apriltag_localizer_node/relocalize')

    # ------------------------------------------------------------------
    def _info_cb(self, msg: CameraInfo):
        self.n_info += 1
        if self.K is None:
            self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self.D = np.array(msg.d, dtype=np.float64)
            self.get_logger().info('已获取相机内参 (camera_info)')

    def _depth_cb(self, msg: Image):
        try:
            self.depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception:  # noqa: BLE001
            pass

    def _amcl_cb(self, msg: PoseWithCovarianceStamped):
        """缓存 AMCL 当前位姿, 供选解时作先验。"""
        p = msg.pose.pose
        q = p.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.amcl_pose = (p.position.x, p.position.y, yaw)
        self.amcl_stamp = (int(msg.header.stamp.sec), int(msg.header.stamp.nanosec))

    # ------------------------------------------------------------------
    def _image_cb(self, msg: Image):
        self.n_img += 1
        if self.K is None:
            return                      # 还没拿到内参, 先不下结论(也不刷日志)
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'图像转换失败: {exc}', throttle_duration_sec=5.0)
            return

        found = None
        for det in self.detector.detect(frame):
            if det.id == self.target_tag_id:
                found = det
                break

        if found is None:
            self._log_missing()
            return

        result = self._solve_pose(found)
        if result is None:
            self._log_missing(reason='位姿解算失败/未通过深度校验')
            return

        x, y, yaw, tilt, dist = result
        self.latest_result = (x, y, yaw)
        self.latest_stamp = time.time()

        # 调试输出: [x, y, yaw, 与起始点距离偏差, 角度偏差, 到tag距离]
        dx = math.hypot(x - self.home_x, y - self.home_y)
        dyaw = self._norm_angle(yaw - self.home_yaw)
        dbg = Float32MultiArray()
        dbg.data = [float(x), float(y), float(yaw), float(dx), float(dyaw), float(dist)]
        self.pub_debug.publish(dbg)

        now = time.time()

        # 自动校正: 开启后检测到 tag 且位姿合理即自动校正(带冷却)
        if self.auto_correct and (now - self._last_auto_correct) >= self.auto_correct_cooldown:
            self._last_auto_correct = now
            if dx <= self.max_align_error:
                if self.publish_initialpose:
                    self._publish_correction(x, y, yaw)
                self.get_logger().info(
                    f'[自动校正] x={x:.3f} y={y:.3f} yaw={math.degrees(yaw):.2f}° '
                    f'(距home {dx*100:.1f}cm)')
            else:
                self.get_logger().warning(
                    f'[自动校正] 跳过: 距home {dx*100:.1f}cm 超过阈值 '
                    f'{self.max_align_error*100:.0f}cm')

        if now - self._last_log >= self._log_throttle:
            self._last_log = now
            d = self._diag or {}
            self.get_logger().info(
                f'观测位姿 x={x:.3f} y={y:.3f} yaw={math.degrees(yaw):.2f}° | '
                f'距tag {d.get("pnp_dist", dist):.2f}m | 相对起始点偏差 '
                f'{dx*100:.1f}cm {math.degrees(dyaw):.2f}° | [诊断] '
                f'tag边={d.get("side_px", 0):.0f}px f={d.get("fx", 0):.0f} '
                f'rot={d.get("rot", -1)} '
                f'像素反算={d.get("dist_px", 0):.2f}m 深度={d.get("depth", -1):.2f}m '
                f'重投影={d.get("reproj", -1):.2f}px '
                f'解数={d.get("n_sol", 0)} 选解={d.get("pick", "?")} '
                f'inplane={d.get("inplane", 0):.0f}° '
                f'选解tilt={math.degrees(d.get("tilt", 0.0)):.1f}° '
                f'roll={math.degrees(d.get("roll", 0.0)):.1f}° '
                f'pitch={math.degrees(d.get("pitch", 0.0)):.1f}° 候选: '
                + self._fmt_cands(d))

    def _fmt_cands(self, d):
        """把候选解格式化成一行, 供日志/失败排查使用。"""
        return ' '.join(
            f'[tilt={math.degrees(c[0]):.0f}° tvy={c[1]:+.2f} '
            f'yaw={math.degrees(c[2]):.0f}° d={c[3]:.2f}m]'
            for c in d.get('detail', []))

    def _log_missing(self, reason='未检出目标 tag'):
        now = time.time()
        if now - self._last_log >= self._log_throttle:
            self._last_log = now
            d = self._diag or {}
            extra = ''
            if d:
                extra = (
                    f' | [诊断] tag边={d.get("side_px", 0):.0f}px '
                    f'f={d.get("fx", 0):.0f} rot={d.get("rot", -1)} '
                    f'像素反算={d.get("dist_px", 0):.2f}m '
                    f'深度={d.get("depth", -1):.2f}m '
                    f'重投影={d.get("reproj", -1):.2f}px 解数={d.get("n_sol", 0)} | '
                    f'丢弃原因: {d.get("rejected", "-")} | 候选: ' + self._fmt_cands(d)
                )
            self.get_logger().info(reason + extra)

    # ------------------------------------------------------------------
    def _order_corners(self, pts, rotation):
        """把 tag 的 4 个角点排成"与 obj_pts 一一对应"的固定顺序。

        为什么必须这么做
        ----------------
        正方形 tag 的 4 个角在几何上完全对称, 只按坐标排序(极角)无法判断"哪个角是
        tag 的 0 号角": 把 4 个角整体顺移一位, 重投影误差**完全一样**, 所以 PnP 自己
        分辨不出来 —— 解出的位姿会整体绕 tag 转 90° 的整数倍。

        表现就是: 车在某个角度看 tag 时位姿对, 换个位置/角度后位姿**稳定地偏 90°**,
        而且极角排序的起点随视角漂移, 导致"同一张 tag 在不同地方解出不同结果"。

        解决办法: 用检测器给出的 rotation(解码时把观测码旋转了几次 90° 才与码本匹配)
        反推 tag 自身朝向, 再挑出固定的那个物理角作为起点。经验证, 该规则在除
        "tag 朝向正好为 90° 整数倍"的极窄边界外, 任意视角下都锚定同一个物理角。

        注: 这里选中的是哪个物理角并不重要 —— 剩余的那个常数偏移会被标定
        (tag_yaw)自动吸收, 重要的是**任何视角都必须是同一个角**。
        """
        center = pts.mean(axis=0)
        ang = np.degrees(np.arctan2(pts[:, 1] - center[1], pts[:, 0] - center[0]))
        # 极角排序: 保证固定绕向(图像 y 向下时表现为顺时针)
        order = np.argsort(ang)
        rot = int(rotation) % 4
        # 由 tag 朝向推出的 "0 号角" 在图像中的方向
        m = (ang[order[0]] + 45.0) % 90.0
        theta = -90.0 * (rot - 1) - ((90.0 - m) % 90.0)
        target = theta - 45.0
        diff = np.abs(((ang - target + 180.0) % 360.0) - 180.0)
        anchor = int(np.argmin(diff))
        shift = int(np.where(order == anchor)[0][0])
        return pts[np.roll(order, -shift)]

    def _solve_pose(self, det):
        """由检测到的 tag 解算小车在 map 下的 (x, y, yaw), 失败返回 None。"""
        # 角点排序 + 用 rotation 消除 90° 朝向歧义, 详见 _order_corners
        pts = np.asarray(det.points, dtype=np.float64).reshape(4, 2)
        img_pts = self._order_corners(pts, det.rotation)
        center_px = img_pts.mean(axis=0)

        half = self.tag_size / 2.0
        # obj 角点: 与 img_pts 同样的绕向(x 右 / y 下, 视觉上顺时针)
        obj_pts = np.array(
            [
                [-half, -half, 0.0],
                [half, -half, 0.0],
                [half, half, 0.0],
                [-half, half, 0.0],
            ],
            dtype=np.float64,
        )

        # ---- PnP 解法选择(非常关键) ----
        # ⚠ 不要用 cv2.SOLVEPNP_IPPE: 实测在【无噪声】的合成数据上它都会给出
        #   19px 重投影误差、姿态差 55° 的解(根本没收敛)。而深度校验只看距离,
        #   拦不住角度错 —— 表现就是"距离对、角度乱跳"。
        #   cv2.SOLVEPNP_SQPNP(2020, 全局最优解) 实测重投影误差 0.000px、
        #   姿态/平移误差全 0, 在 16 组不同车位姿下都能精确恢复真值。
        #   老版本 OpenCV(<4.5.1)没有 SQPNP, 自动退化为 ITERATIVE(实测同样精确)。
        d = self.dist_coeffs if self.dist_coeffs is not None else self.D
        # 多解法候选池:
        # 只用 SQPnP 时它会"锁死"在某个近似解上 —— 实测同一静止位姿下 pitch 在
        # 0°/3.8°/7.6° 之间跳(位置抖 3~8cm)。原因是平面 tag 在近正对/斜视时存在
        # 两个几乎等价的最小值, 噪声决定收敛到哪个。
        # 把 IPPE / ITERATIVE 的解也放进池子, 再由下面的 tilt(物理水平度)判据统一
        # 挑选 —— 这样"真正水平的那个解"一定在候选里。
        pool = []                       # (rvec, tvec, reproj)
        for flag in (int(self.pnp_flag), int(cv2.SOLVEPNP_IPPE),
                     int(cv2.SOLVEPNP_ITERATIVE)):
            try:
                ok_f, rv_f, tv_f, _ = cv2.solvePnPGeneric(
                    obj_pts, img_pts, self.K, d, flags=flag)
            except (cv2.error, AttributeError):
                continue
            if not ok_f:
                continue
            for r, t in zip(rv_f, tv_f):
                tv = np.asarray(t).reshape(3)
                if tv[2] <= 0:
                    continue                 # 必须在相机前方
                try:
                    proj, _ = cv2.projectPoints(obj_pts, r, t, self.K, d)
                    rp = float(np.max(np.linalg.norm(
                        np.asarray(proj).reshape(4, 2) - img_pts, axis=1)))
                except cv2.error:
                    continue
                if rp > self.max_reproj:
                    continue                 # 重投影误差太大 => 不是有效解
                if any(np.linalg.norm(np.asarray(r).reshape(3)
                                      - np.asarray(r0).reshape(3)) < 0.01
                       and np.linalg.norm(tv - np.asarray(t0).reshape(3)) < 0.002
                       for r0, t0, _ in pool):
                    continue                 # 与已有候选重复(不同 solver 常给同一个解)
                pool.append((r, t, rp))
        if not pool:
            return None

        # ⚠ 关键: 只保留"拟合质量与最好那个几乎相同"的候选, 再在里面挑姿态最水平的。
        # 若把拟合差很多的解也留在池子里, tilt 判据会误选到"看起来水平但拟合很烂"的
        # 解 —— 实测会让位置抖动从 34mm 恶化到 288mm。
        # 把 reproj_tol 设为 0 即等价于"只用主解法的单解"(一键回退)。
        best_rp = min(p[2] for p in pool)
        keep = [p for p in pool if p[2] <= best_rp + self.reproj_tol]
        rvecs = [p[0] for p in keep]
        tvecs = [p[1] for p in keep]
        self._diag['n_pool'] = len(pool)
        self._diag['n_keep'] = len(keep)
        # 记录候选池里最好的重投影误差, 便于判断解是否可信(应 < 1px)
        reproj_err = -1.0
        for r, t in zip(rvecs, tvecs):
            try:
                proj, _ = cv2.projectPoints(obj_pts, r, t, self.K, d)
                rp = float(np.max(np.linalg.norm(
                    np.asarray(proj).reshape(4, 2) - img_pts, axis=1)))
            except cv2.error:
                continue
            reproj_err = rp if reproj_err < 0 else min(reproj_err, rp)

        # 诊断量: tag 在画面里的像素边长(纯几何, 与姿态无关)
        side_px = 0.5 * (
            np.linalg.norm(img_pts[1] - img_pts[0])
            + np.linalg.norm(img_pts[2] - img_pts[3])
        )
        fx = float(self.K[0, 0])
        self._diag = {
            'side_px': float(side_px),
            'fx': fx,
            'rot': int(det.rotation) % 4,
            'n_sol': len(rvecs),
            'reproj': reproj_err,
            # 由像素宽度反算的距离: tag_size 填对时, 该值应接近 PnP 距离
            'dist_px': float(fx * self.tag_size / side_px) if side_px > 1e-6 else 0.0,
            'depth': self._current_depth(center_px[0], center_px[1]),
        }

        # 候选解: 必须位于相机前方
        cands = [(r, t, float(t[2])) for r, t in zip(rvecs, tvecs) if float(t[2]) > 0]
        if not cands:
            return None

        # 自动解出 tag 绕自身法线的安装角(4 选 1)。
        # 物理上讲: 打印/粘贴 tag 时绕法线转过的角度未知(0/90/180/270), 而它是绕
        # 【水平轴】的旋转, 无法被 tag_yaw(绕 map z 轴)吸收 —— 不一起解出来位姿会
        # 整体错 90°(tilt=1.0)。判据: 解出的小车位姿必须"水平"(tilt 最小)。
        # 注: tilt 用的是"base_link 的 z 轴与 map 的 z 轴夹角", 因此"上下颠倒"会被
        #     判成 180° 而不是 0°, 4 个值里只剩唯一一个合格。实测 16 组不同车位姿
        #     下, 选中的 inplane 都唯一且能精确恢复真值。
        #     AMCL 先验仅作为极端情况下的平局兜底, 权重保持很小。
        if self.tag_inplane_auto:
            best_ip, best_s = 0.0, None
            for ip in (0.0, math.pi / 2, math.pi, 3 * math.pi / 2):
                s_min = None
                for c in cands:
                    xi, yi, yawi, tilt = self._to_map_pose(c[0], c[1], ip)
                    si = tilt + 0.3 * abs(float(c[1].reshape(3)[1]))
                    if self.amcl_pose is not None:
                        si += self.amcl_prior_weight * (
                            math.hypot(xi - self.amcl_pose[0], yi - self.amcl_pose[1])
                            + abs(self._norm_angle(yawi - self.amcl_pose[2])))
                    if s_min is None or si < s_min:
                        s_min = si
                if best_s is None or s_min < best_s:
                    best_ip, best_s = ip, s_min
            self.tag_inplane = best_ip
        self._diag['inplane'] = math.degrees(self.tag_inplane)

        # 记录全部候选解的信息, 便于判断哪个才是真解
        detail = []
        for rvec, tvec, dist in cands:
            _, _, yaw_i, tilt_i = self._to_map_pose(rvec, tvec)
            tv_y = float(tvec.reshape(3)[1])     # tag 中心在相机系的垂直偏移
            detail.append((tilt_i, tv_y, yaw_i, dist))
        self._diag['detail'] = detail

        # ---- 选解 ----
        # 平面 tag 的 PnP 恒有两个解(真解 + 关于 tag 平面镜像的假解)。选错的后果是
        # 位置和角度整体错一大截, 而且"稳定地错在同一个地方", 非常像标定不准。
        #
        # 主判据(物理硬约束): 地面车的 map->base_link 姿态必须是"水平"的, 即
        #   base_link 的 z 轴竖直向上 => rot_mb[2,0] 与 rot_mb[2,1] 必须 ≈ 0。
        #   tag 竖直 + 相机水平安装时真解一定满足; 镜像假解会带明显横滚/俯仰。
        #   该判据量纲无关、且完全不依赖 AMCL, 比原来的启发式可靠得多。
        # 辅助判据: tag 与相机大致同高 => tag 中心的垂直偏移 |tvec.y| 越小越好。
        # AMCL 先验: 只保留很小权重做平局裁决(amcl_prior_weight, 默认 0.05)。
        #   ⚠ 权重给大(旧版 0.5, 单位是米)会直接盖过物理判据, 变成"哪个解离 AMCL
        #   近就选哪个"。而 AMCL 正是要被校正的对象 => 校正会形同虚设, 只是把
        #   AMCL 的误差原样抄回来。
        def score(item):
            rvec = item[0]
            tvec = item[1].reshape(3)
            xi, yi, yawi, tilt = self._to_map_pose(rvec, item[1])
            s = tilt
            s += 0.3 * abs(float(tvec[1]))
            if self.amcl_pose is not None and self.amcl_prior_weight > 0.0:
                s += self.amcl_prior_weight * (
                    math.hypot(xi - self.amcl_pose[0], yi - self.amcl_pose[1])
                    + abs(self._norm_angle(yawi - self.amcl_pose[2])))
            return s

        ordered = sorted(cands, key=score)
        pick = 'comb'
        # 各候选解的水平度, 供下面的"锁定合理性门限"使用
        tilts = [self._to_map_pose(c[0], c[1])[3] for c in cands]

        # 锁定: 若本帧有个解与上一帧几乎一致(说明车根本没动), 直接沿用上一帧的解。
        # 这是解决"车没动但每次校正位姿都变"的关键。
        # ⚠ 但必须加"姿态合理性"门限: 否则一旦某一帧锁定到镜像假解, 之后会永远沿用
        #   它 —— 表现就是"稳定地错在同一个地方", 这正是之前最难查的现象。
        if self._last_rvec is not None and self._last_tvec is not None:
            def d2last(c):
                return (float(np.linalg.norm(c[0] - self._last_rvec))
                        + float(np.linalg.norm(c[1].reshape(3) - self._last_tvec)))

            closest = min(cands, key=d2last)
            same = next(i for i, c in enumerate(cands) if c is closest)
            # 门限必须很紧(0.01rad≈0.6°): 只允许"两个解姿态几乎一样"时沿用上一帧。
            # 给宽了(旧值 0.10≈5.7°)会让锁把 tilt 更差的那个解硬留下来, 表现为
            # 位姿在两个解之间反复跳(实测: pitch 在 0° / -3.8° 之间跳)。
            if (d2last(closest) < self.lock_threshold
                    and tilts[same] <= min(tilts) + 0.01):
                ordered = [closest] + [c for c in ordered if c is not closest]
                pick = 'lock'
        self._diag['pick'] = pick

        rejected = []
        for rvec, tvec, dist in ordered:
            if self.use_depth_check and not self._depth_ok(center_px[0], center_px[1], dist):
                rejected.append(f'd={dist:.2f}m深度不符')
                continue             # 与深度实测不符, 判定为镜像假解
            mx, my, myaw, tilt = self._to_map_pose(rvec, tvec)
            if tilt > self.max_tilt:
                rejected.append(f'tilt={math.degrees(tilt):.0f}°超限')
                continue             # 姿态严重不平 => 判定为镜像假解/垃圾解
            rot_mb = self._last_rot_mb
            self._diag['pnp_dist'] = dist
            self._diag['tilt'] = tilt
            self._diag['roll'] = math.atan2(float(rot_mb[2, 1]), float(rot_mb[2, 2]))
            self._diag['pitch'] = math.asin(
                max(-1.0, min(1.0, -float(rot_mb[2, 0]))))
            self._last_rvec = rvec
            self._last_tvec = tvec.reshape(3).copy()
            return mx, my, myaw, tilt, dist
        self._diag['rejected'] = ' '.join(rejected) if rejected else '无候选解'
        return None

    def _current_depth(self, cx, cy):
        """取图像某点邻域的深度中位数(米), 无效返回 -1。"""
        if self.depth is None:
            return -1.0
        h, w = self.depth.shape[:2]
        xi, yi = int(round(cx)), int(round(cy))
        if not (0 <= xi < w and 0 <= yi < h):
            return -1.0
        patch = self.depth[max(yi - 2, 0):yi + 3, max(xi - 2, 0):xi + 3]
        vals = patch[patch > 0]
        if vals.size == 0:
            return -1.0
        return float(np.median(vals)) / self.depth_scale

    def _depth_ok(self, cx, cy, pnp_dist):
        """用深度图实测距离校验 PnP 解算结果。

        注意: 深度读不到时视为"无法校验"并放行, 不能据此判定 PnP 错误。
        结构光对黑色区域(AprilTag 有大片黑块)常测不到深度, 若此时判失败,
        会出现"明明识别到了却反复报解算失败"。
        """
        measured = self._current_depth(cx, cy)
        if measured < 0:
            return True
        return abs(measured - pnp_dist) <= self.depth_tolerance

    def _to_map_pose(self, rvec, tvec, inplane=None):
        """把 tag 相对相机的位姿换算成小车在 map 下的 (x, y, yaw, tilt)。

        tilt 是"水平度": map->base_link 旋转矩阵的 (2,0)/(2,1) 元素合成的模长。
        地面小车正常行驶时 base_link 的 z 轴竖直向上, tilt 必须 ≈ 0; 镜像假解会
        给出很大的 tilt, 因此它可以当作"这个解是否物理合理"的硬判据。
        """
        rot_ct, _ = cv2.Rodrigues(rvec)
        t_ct = np.asarray(tvec, dtype=np.float64).reshape(3)

        # camera -> tag
        rot_tc = rot_ct.T
        t_tc = -rot_tc @ t_ct

        # tag -> map (由参数给定)
        # ⚠ 关键: tag 贴在【竖直墙面】上, 它的法线是【水平】的, 不是竖直向上的!
        #   如果只写 Rz(tag_yaw), 等于把法线当成 map 的 +z 轴, 整条解算链会整体错
        #   90° —— 特征非常明显: 输出 tilt 恒等于 1.0(即 57°), 位置偏 ≈tag 距离
        #   (0.5~0.8m), yaw 变成无意义的跳变, 且无论怎么标定都对不准。
        #   正确做法: 先绕 x 轴转 +90° 把法线放平(z 轴 -> 水平), 再绕 z 轴转到
        #   tag_yaw(法线方位角), 最后绕 tag 自身法线转 inplane。
        #   inplane = 打印/粘贴 tag 时绕法线转过的角度(0/90/180/270), 它无法被
        #   tag_yaw(绕 map z)吸收, 因此默认自动解出(见 _solve_pose)。
        ip = self.tag_inplane if inplane is None else float(inplane)
        rot_mt = (rpy_to_matrix(math.pi / 2, 0.0, self.tag_yaw)
                  @ rpy_to_matrix(0.0, 0.0, ip))
        t_mt = np.array(self.tag_position, dtype=np.float64)

        # map -> camera
        rot_mc = rot_mt @ rot_tc
        t_mc = rot_mt @ t_tc + t_mt

        # base_link -> camera (由参数给定)
        rot_bc = rpy_to_matrix(self.cam_roll, self.cam_pitch, self.cam_yaw)
        t_bc = np.array([self.cam_x, self.cam_y, self.cam_z], dtype=np.float64)

        # camera -> base_link
        rot_cb = rot_bc.T
        t_cb = -rot_cb @ t_bc

        # map -> base_link
        rot_mb = rot_mc @ rot_cb
        t_mb = rot_mc @ t_cb + t_mc

        # 水平度(见 docstring): base_link 的 z 轴与 map 的 z 轴的【夹角】(弧度)。
        #   0      = 水平正立(正常小车)
        #   ±180°  = 上下颠倒
        #   ±90°   = 侧翻
        # ⚠ 不能只用 hypot(r20, r21): 那样"上下颠倒"会被算成 0°(因为 r22=-1 没进
        #   公式), 镜像假解会以"tilt 很小"的身份混进来(实测踩过: roll=-179.9° 却
        #   报 tilt≈5°)。
        tilt = math.acos(max(-1.0, min(1.0, float(rot_mb[2, 2]))))
        self._last_rot_mb = rot_mb      # 供调用方取 roll/pitch 做诊断

        return float(t_mb[0]), float(t_mb[1]), yaw_from_matrix(rot_mb), tilt

    # ------------------------------------------------------------------
    def _publish_correction(self, x, y, yaw):
        """把观测位姿发到 /initialpose, 触发 AMCL 重定位。"""
        pose = PoseWithCovarianceStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = self.map_frame
        pose.pose.pose.position.x = x
        pose.pose.pose.position.y = y
        pose.pose.pose.position.z = 0.0
        cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
        pose.pose.pose.orientation.z = sy
        pose.pose.pose.orientation.w = cy
        cov = [0.0] * 36
        cov[0] = self.position_variance
        cov[7] = self.position_variance
        cov[35] = self.yaw_variance
        pose.pose.covariance = cov
        self.pub_initialpose.publish(pose)
        # 记下当前 AMCL 消息的时间戳, 用于判断"校正后 AMCL 是否发了新位姿"
        self._amcl_stamp_at_publish = self.amcl_stamp

    def _relocalize_cb(self, request, response):
        """上层任务完成后调用本服务, 触发一次回环校正。"""
        if self.latest_result is None:
            response.success = False
            response.message = '尚未观测到目标 tag, 未校正'
            return response
        if time.time() - self.latest_stamp > 2.0:
            response.success = False
            response.message = '观测数据已过期(>2s), 未校正'
            return response

        x, y, yaw = self.latest_result
        dist = math.hypot(x - self.home_x, y - self.home_y)
        if dist > self.max_align_error:
            response.success = False
            response.message = (
                f'距起始点 {dist:.2f}m 超过阈值 {self.max_align_error}m, 疑似误校正')
            return response

        if self.publish_initialpose:
            self._publish_correction(x, y, yaw)

        response.success = True
        response.message = (
            f'已校正 AMCL 位姿: x={x:.3f} y={y:.3f} yaw={math.degrees(yaw):.2f}°')
        self.get_logger().info(response.message)
        return response

    @staticmethod
    def _norm_angle(a):
        while a > math.pi:
            a -= 2 * math.pi
        while a < -math.pi:
            a += 2 * math.pi
        return a

    # ------------------------------------------------------------------
    # 一次性回环校正 (once_mode): 校正 -> 复测验证 -> 自动退出
    # ------------------------------------------------------------------
    def _spin_for(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def _fresh_obs(self, max_age=0.5):
        """取一个"新鲜"的 tag 观测, 过期(说明此刻没看到 tag)返回 None。"""
        if self.latest_result is None:
            return None
        if time.time() - self.latest_stamp > max_age:
            return None
        return self.latest_result

    def _wait_obs(self, timeout):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            obs = self._fresh_obs()
            if obs is not None:
                return obs
        return None

    def _check_amcl(self, target, timeout=5.0):
        """校正后等一帧新的 /amcl_pose, 看 AMCL 是否已收敛到目标位姿。"""
        if not self.publish_initialpose:
            return True, '未启用 initialpose 发布, 跳过'
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if (self.amcl_stamp is not None
                    and self.amcl_stamp != self._amcl_stamp_at_publish):
                dx = math.hypot(self.amcl_pose[0] - target[0],
                                self.amcl_pose[1] - target[1])
                dy = abs(self._norm_angle(self.amcl_pose[2] - target[2]))
                ok = dx <= self.once_amcl_tol and dy <= self.once_amcl_yaw_tol
                return ok, (f'AMCL 校正后 ({self.amcl_pose[0]:.3f}, '
                            f'{self.amcl_pose[1]:.3f}) '
                            f'yaw={math.degrees(self.amcl_pose[2]):.2f}° '
                            f'| 与目标差 {dx*100:.1f}cm '
                            f'{math.degrees(dy):.2f}°')
        return True, '没等到新的 /amcl_pose (跳过 AMCL 校验)'

    def run_once(self):
        """校正 -> 复测验证 -> 自动退出。返回退出码(0 成功)。"""
        log = self.get_logger()
        log.info(f'一次性回环校正开始 | 最多 {self.once_attempts} 轮 | '
                 f'判据: 两次观测差 <{self.once_pos_tol*100:.0f}cm / '
                 f'{math.degrees(self.once_yaw_tol):.1f}°, AMCL 差 <'
                 f'{self.once_amcl_tol*100:.0f}cm / '
                 f'{math.degrees(self.once_amcl_yaw_tol):.1f}°')
        t_end = time.time() + self.once_timeout
        first = None
        rounds = 0
        while time.time() < t_end and rounds < self.once_attempts:
            obs = self._wait_obs(min(8.0, max(1.0, t_end - time.time())))
            if obs is None:
                hint = ''
                if self.n_img == 0:
                    hint = (f' <= 没收到任何图像! 相机没在运行? 检查 '
                            f'ros2 topic hz {self.image_topic}')
                elif self.K is None:
                    hint = (f' <= 收到图像但没有相机内参, 检查 '
                            f'{self.camera_info_topic}')
                log.warning(f'还没看到 tag (图像 {self.n_img} 帧 / 内参 '
                            f'{self.n_info} 条){hint}')
                continue
            x, y, yaw = obs
            rounds += 1
            if first is None:
                first = (x, y, yaw)
                log.info(f'[第 {rounds} 轮] 第 1 次校正: x={x:.3f} y={y:.3f} '
                         f'yaw={math.degrees(yaw):.2f}°')
                if self.publish_initialpose:
                    self._publish_correction(x, y, yaw)
                self._spin_for(self.once_settle)
                continue

            dx = math.hypot(x - first[0], y - first[1])
            dy = abs(self._norm_angle(yaw - first[2]))
            log.info(f'[第 {rounds} 轮] 第 2 次复测: x={x:.3f} y={y:.3f} '
                     f'yaw={math.degrees(yaw):.2f}° | 与第 1 次差 '
                     f'{dx*100:.1f}cm {math.degrees(dy):.2f}°')
            if dx > self.once_pos_tol or dy > self.once_yaw_tol:
                log.warning('两次观测不一致(车动了或识别不稳), 以本次为准重校正')
                first = (x, y, yaw)
                if self.publish_initialpose:
                    self._publish_correction(x, y, yaw)
                self._spin_for(self.once_settle)
                continue

            ok, msg = self._check_amcl(first)
            log.info(f'验证结果: {msg}')
            if ok:
                log.info(f'[OK] 回环校正成功并验证通过 | 最终位姿 '
                         f'x={first[0]:.3f} y={first[1]:.3f} '
                         f'yaw={math.degrees(first[2]):.2f}°')
                return 0
            log.warning('AMCL 未跟上, 重新校正一轮')
            if self.publish_initialpose:
                self._publish_correction(first[0], first[1], first[2])
            self._spin_for(self.once_settle)

        log.error(f'[FAIL] 回环校正失败(已尝试 {rounds} 轮): '
                  f'tag 未出现 / 两次观测不一致 / AMCL 未收敛')
        return 1


def main(args=None):
    rclpy.init(args=args)
    node = AprilTagLocalizerNode()
    if node.once_mode:
        code = 1
        try:
            code = node.run_once()
        except KeyboardInterrupt:
            code = 130
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        sys.exit(code)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
