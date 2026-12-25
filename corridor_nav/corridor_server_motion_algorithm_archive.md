# corridor_server_node 旧运动控制算法归档

> 这是 `corridor_nav/scripts/corridor_server_node.py` 重构前的运动控制核心归档。
> 重构后 `/follow_corridor` 不再执行这些算法，而是编排 `corridor_viz`、`corridor_follower` 和 `corridor_track`。

## 控制核心

```python

def _compute_omega(self, base_omega, commanded_v, time_sec):
    actual_v = self._actual_v if self._has_odom else commanded_v
    straight_now = (abs(actual_v) >= self.dither_min_speed and
                    abs(base_omega) < 0.03)
    if straight_now:
        self._straight_frame_count += 1
    else:
        self._straight_frame_count = 0

    target_omega = base_omega
    if self._straight_frame_count >= self.straight_stable_frames:
        target_omega += self._dither_value(time_sec)
    return self._limit_omega_rate(target_omega)


def _scan_to_robot_points(self):
    with self._scan_lock:
        scan = self.latest_scan
    if scan is None:
        return None
    try:
        tf = self.tf_buffer.lookup_transform(
            self.robot_frame, scan.header.frame_id, rclpy.time.Time(),
            timeout=rclpy.duration.Duration(seconds=0.2))
    except Exception:
        return None

    tx = tf.transform.translation.x
    ty = tf.transform.translation.y
    q = tf.transform.rotation
    yaw = math.atan2(2.0 * q.z * q.w, 1.0 - 2.0 * q.z * q.z)
    c, s = math.cos(yaw), math.sin(yaw)

    rmin = scan.range_min
    rmax = min(scan.range_max, self.max_wall_range)
    points = []
    for i, distance in enumerate(scan.ranges):
        if not math.isfinite(distance) or distance < rmin or distance > rmax:
            continue
        angle = scan.angle_min + i * scan.angle_increment
        lx = distance * math.cos(angle)
        ly = distance * math.sin(angle)
        rx = c * lx - s * ly + tx
        ry = s * lx + c * ly + ty
        points.append((rx, ry))
    if not points:
        return None
    return np.array(points, dtype=float)


@staticmethod
def _fit_wall(points):
    if len(points) < 2:
        return None
    mean = points.mean(axis=0)
    _, _, vt = np.linalg.svd(points - mean)
    direction = vt[0]
    if direction[0] < 0:
        direction = -direction
    normal = vt[1]
    a, b = normal
    c = -normal.dot(mean)
    norm = math.hypot(a, b)
    if norm < 1e-6:
        return None
    signed_distance = c / norm
    phi = math.atan2(direction[1], direction[0])
    return signed_distance, phi


def _compute_corridor_error(self, points):
    left = points[points[:, 1] > 0.0]
    right = points[points[:, 1] < 0.0]
    fit_left = self._fit_wall(left) if len(left) >= self.min_points else None
    fit_right = self._fit_wall(right) if len(right) >= self.min_points else None
    if fit_left is None and fit_right is None:
        return None

    # SVD 法向量方向不固定，所以按左右侧强制 signed distance 符号。
    signed_left = -abs(fit_left[0]) if fit_left else None
    signed_right = abs(fit_right[0]) if fit_right else None
    phi_left = fit_left[1] if fit_left else None
    phi_right = fit_right[1] if fit_right else None

    if signed_left is not None and signed_right is not None:
        error = -(signed_left + signed_right) / 2.0
        phi = (phi_left + phi_right) / 2.0
        distance_left = -signed_left
        distance_right = signed_right
    elif signed_left is not None:
        error = 0.0
        phi = phi_left
        distance_left = -signed_left
        distance_right = float('inf')
    else:
        error = 0.0
        phi = phi_right
        distance_left = float('inf')
        distance_right = signed_right
    return error, phi, distance_left, distance_right


def _run_loop(self, corridor_dir, travel_distance, reverse=False):
    dt = self.dt
    start_time = self.get_clock().now()
    traveled = self._traveled

    if abs(corridor_dir) < 1e-6:
        current_yaw = self._get_yaw_in_map()
        corridor_dir = current_yaw if current_yaw is not None else 0.0

    in_corridor_count = 0
    followed = traveled > 0.0
    log_time = 0.0

    while rclpy.ok():
        if self._stop_event.is_set():
            return False, 'stopped', traveled
        elapsed = (self.get_clock().now() - start_time).nanoseconds / 1e9
        if elapsed > self.timeout:
            return False, 'timeout', traveled

        points = self._scan_to_robot_points()
        error = self._compute_corridor_error(points) if points is not None else None
        command = Twist()

        if error is None:
            yaw = self._get_yaw_in_map()
            yaw = corridor_dir if yaw is None else yaw
            command.linear.x = -self.approach_speed if reverse else self.approach_speed
            base_omega = self.k_head * normalize_angle(corridor_dir - yaw)
            command.angular.z = self._compute_omega(
                base_omega, command.linear.x,
                self.get_clock().now().nanoseconds * 1e-9)
            traveled += abs(command.linear.x) * dt
            self._traveled = traveled
            in_corridor_count = 0
            if followed:
                return True, 'exit_corridor', traveled
        else:
            error_e, phi, distance_left, distance_right = error
            nearest_wall = min(distance_left, distance_right)
            self._last_err = (error_e, phi, nearest_wall)
            in_corridor_count += 1
            if in_corridor_count >= self.confirm_frames:
                followed = True
            if nearest_wall < self.margin_safe:
                return False, 'too_close wall', traveled

            scale = max(min(
                (nearest_wall - self.margin_safe) /
                (self.margin - self.margin_safe), 1.0), 0.0)
            speed = self.follow_speed * scale
            travel_sign = -1.0 if reverse else 1.0
            command.linear.x = travel_sign * speed
            base_omega = travel_sign * self.kp * error_e + self.ktheta * phi
            command.angular.z = self._compute_omega(
                base_omega, command.linear.x,
                self.get_clock().now().nanoseconds * 1e-9)
            traveled += abs(speed) * dt
            self._traveled = traveled

            if 0 < travel_distance <= traveled:
                return True, 'reached_distance', traveled

        self.cmd_pub.publish(command)
        if (self.get_clock().now() - start_time).nanoseconds / 1e9 - log_time > 0.3:
            log_time = (self.get_clock().now() - start_time).nanoseconds / 1e9
            if error is not None:
                self.get_logger().info(
                    'e=%.3f phi=%.3f v=%.3f w=%.3f' % (
                        error_e, phi, command.linear.x, command.angular.z))
            else:
                self.get_logger().info('no wall, approach')
        self._stop_event.wait(dt)

    return False, 'ros_shutdown', traveled
```

## 原调用方式

```text
/follow_corridor
  -> _follow_cb()
  -> _follow_worker()
  -> _run_loop()
  -> /cmd_vel
```

这套路径已经从活动服务端中移除，归档仅用于追溯和必要时回滚。
