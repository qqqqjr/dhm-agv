import os
import sys
import signal
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from nav2_msgs.action import FollowPath, ComputePathThroughPoses
from rclpy.action import ActionClient
from std_msgs.msg import String
import yaml
from nav2_msgs.srv import ClearEntireCostmap, SetPlan
import threading

class PathSender(Node):
    def __init__(self):
        super().__init__('path_sender')

        self.declare_parameter('map_name', 'default_map')
        self.declare_parameter('task_name', 'default_task')
        self.declare_parameter('file_name', 'recorded_path1.yaml')

        map_name = self.get_parameter('map_name').get_parameter_value().string_value
        task_name = self.get_parameter('task_name').get_parameter_value().string_value
        file_name_param = self.get_parameter('file_name').get_parameter_value().string_value
        if not file_name_param.endswith('.yaml'):
            file_name_param += '.yaml'

        base_dir = f'/home/unitree/Share/B2Robot/B2_robot/src/b2_nav/paths/{map_name}/{task_name}'
        self.path_file = os.path.join(base_dir, file_name_param)
        self.get_logger().info(f'PathSender will load path from: {self.path_file}')

        self.keypoints = self.load_keypoints_from_yaml(self.path_file)
        if not self.keypoints:
            self.get_logger().error('No keypoints loaded, exiting.')
            rclpy.shutdown()
            sys.exit(1)

        self.clear_global_entire_costmap_client = self.create_client(
            ClearEntireCostmap,
            '/global_costmap/clear_entirely_global_costmap'
        )
        self.get_logger().info('Waiting for /global_costmap/clear_entirely_global_costmap service...')
        while not self.clear_global_entire_costmap_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('Waiting for /global_costmap/clear_entirely_global_costmap service...')
        self.get_logger().info('/global_costmap/clear_entirely_global_costmap service available.')
        self.clear_global_entire_costmap_once()

        self._follow_path_client = ActionClient(self, FollowPath, '/follow_path')
        self.get_logger().info('Waiting for follow_path action server...')
        self._follow_path_client.wait_for_server()
        self.get_logger().info('Connected to follow_path action server')

        self._planner_client = ActionClient(self, ComputePathThroughPoses, 'compute_path_through_poses')
        self.get_logger().info('Waiting for compute_path_through_poses action server...')
        self._planner_client.wait_for_server()
        self.get_logger().info('Connected to compute_path_through_poses action server')

        self.set_plan_client = self.create_client(SetPlan, '/set_plan')
        self.get_logger().info('Waiting for /set_plan service...')
        while not self.set_plan_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('Waiting for /set_plan service...')
        self.get_logger().info('/set_plan service available.')

        self.current_goal_handle = None
        self.nav_status_pub = self.create_publisher(String, '/robot_nav_status', 10)
        self.plan_pub = self.create_publisher(Path, '/plan', 10)

        self.is_shutting_down = False
        self.navigation_started = False

        self.planner_busy = False
        self.retry_count = 0
        self.max_retries = 5

        # 新增：缓存首次路径，初始化为 None
        self.first_path = None

        signal.signal(signal.SIGINT, self.signal_handler)

        self.planner_timer = self.create_timer(0.5, self.periodic_call_planner_action)
        self.costmap_clear_timer = self.create_timer(8.0, self.periodic_clear_costmap)

        self.call_planner_action()

    def periodic_call_planner_action(self):
        if self.planner_busy:
            self.get_logger().debug('Planner busy, skipping periodic call')
            return
        self.get_logger().debug('Periodic call to global path planner')
        self.call_planner_action()

    def periodic_clear_costmap(self):
        self.get_logger().debug('Periodic clearing of entire global costmap')
        self.clear_global_entire_costmap_once()

    def clear_global_entire_costmap_once(self):
        self.get_logger().info('Calling clear_entirely_global_costmap service asynchronously...')
        req = ClearEntireCostmap.Request()
        future = self.clear_global_entire_costmap_client.call_async(req)
        future.add_done_callback(self.clear_costmap_response_callback)

    def clear_costmap_response_callback(self, future):
        try:
            result = future.result()
            self.get_logger().info('Global entire costmap cleared successfully.')
        except Exception as e:
            self.get_logger().error(f'Failed to clear entire global costmap: {e}')

    def load_keypoints_from_yaml(self, filepath):
        try:
            with open(filepath, 'r') as f:
                data = yaml.safe_load(f)
            path_points = data.get('path_points', [])
            keypoints = []
            for item in path_points:
                pos = item.get('position', {})
                ori = item.get('orientation', {})
                keypoints.append({
                    'position': {
                        'x': float(pos.get('x', 0.0)),
                        'y': float(pos.get('y', 0.0)),
                        'z': float(pos.get('z', 0.0)),
                    },
                    'orientation': {
                        'x': float(ori.get('x', 0.0)),
                        'y': float(ori.get('y', 0.0)),
                        'z': float(ori.get('z', 0.0)),
                        'w': float(ori.get('w', 1.0)),
                    }
                })
            self.get_logger().info(f'Loaded {len(keypoints)} keypoints from {filepath}')
            return keypoints
        except Exception as e:
            self.get_logger().error(f'Failed to load path file: {e}')
            return []

    def create_pose_from_keypoint(self, keypoint):
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.pose.position.x = keypoint['position']['x']
        p.pose.position.y = keypoint['position']['y']
        p.pose.position.z = keypoint['position'].get('z', 0.0)
        p.pose.orientation.x = keypoint['orientation']['x']
        p.pose.orientation.y = keypoint['orientation']['y']
        p.pose.orientation.z = keypoint['orientation']['z']
        p.pose.orientation.w = keypoint['orientation']['w']
        return p

    def call_planner_action(self):
        self.planner_busy = True
        goal_msg = ComputePathThroughPoses.Goal()
        goal_msg.start = self.create_pose_from_keypoint(self.keypoints[0])
        goal_msg.goals = [self.create_pose_from_keypoint(kp) for kp in self.keypoints[1:]]
        goal_msg.use_start = True

        self.get_logger().debug(f'Sending ComputePathThroughPoses goal with {len(goal_msg.goals)} waypoints...')
        send_goal_future = self._planner_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.planner_response_callback)

    def planner_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('ComputePathThroughPoses goal rejected by server')
            self.planner_busy = False
            return
        self.get_logger().debug('ComputePathThroughPoses goal accepted, waiting for result...')
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self.planner_result_callback)

    def planner_result_callback(self, future):
        self.planner_busy = False
        result = future.result().result
        path = result.path
        self.get_logger().info(f'Received planned path with {len(path.poses)} poses')

        if not self.navigation_started:
            self.send_path_via_action(path)
            self.navigation_started = True
        else:
            self.publish_path(path)

    def send_path_via_action(self, path: Path):
        if not path or not path.poses:
            self.get_logger().error('Empty path received, cannot send goal')
            return

        # 缓存路径，后续在回调中调用 /set_plan
        self.first_path = path

        goal_msg = FollowPath.Goal()
        goal_msg.path = path

        self.get_logger().info(f'Sending FollowPath goal with {len(path.poses)} poses')
        send_goal_future = self._follow_path_client.send_goal_async(
            goal_msg,
            feedback_callback=self.feedback_callback
        )
        send_goal_future.add_done_callback(self.follow_path_goal_response_callback)

        # 不在这里调用 update_local_plan，改为在回调中调用

    def follow_path_goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('FollowPath goal rejected by server')
            return
        self.get_logger().info('FollowPath goal accepted, waiting for result...')
        self.current_goal_handle = goal_handle

        # 这里调用 /set_plan，确保 controller_server 已准备好
        if self.first_path is not None:
            self.update_local_plan(self.first_path)

        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self.follow_path_result_callback)

    def update_local_plan(self, path: Path):
        self.get_logger().info('Calling /set_plan service to update local planner path...')
        req = SetPlan.Request()
        req.plan = path
        future = self.set_plan_client.call_async(req)
        future.add_done_callback(self.set_plan_response_callback)

    def set_plan_response_callback(self, future):
        try:
            response = future.result()
            if response.success:
                self.get_logger().info('Local planner path updated successfully via /set_plan.')
            else:
                self.get_logger().error('Failed to update local planner path via /set_plan.')
        except Exception as e:
            self.get_logger().error(f'Exception calling /set_plan service: {e}')

    def publish_path(self, path: Path):
        path.header.stamp = self.get_clock().now().to_msg()
        self.plan_pub.publish(path)
        self.get_logger().info('Published new global path to /plan topic')

    def follow_path_result_callback(self, future):
        result = future.result()
        status = future.result().status

        self.current_goal_handle = None

        if status == 4:  # SUCCEEDED
            self.get_logger().info('Navigation succeeded!')
            success_msg = String()
            success_msg.data = 'Navigation succeeded'
            self.nav_status_pub.publish(success_msg)
            self.shutdown_and_exit()
        else:
            self.get_logger().error(f'Navigation failed with status: {status}')
            fail_msg = String()
            fail_msg.data = f'Navigation failed with status: {status}'
            self.nav_status_pub.publish(fail_msg)

            if self.retry_count < self.max_retries:
                self.retry_count += 1
                self.get_logger().info(f'Retrying navigation, attempt {self.retry_count}/{self.max_retries} after 1 second delay')
                self.navigation_started = False
                threading.Timer(1.0, self.call_planner_action).start()
            else:
                self.get_logger().error('Reached max retry attempts, giving up.')
                final_fail_msg = String()
                final_fail_msg.data = 'Navigation failed'
                self.nav_status_pub.publish(final_fail_msg)
                self.shutdown_and_exit()

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        distance = feedback.distance_to_goal
        speed = feedback.speed

        self.get_logger().info(f"Feedback message: Distance to goal: {distance:.2f} m, Speed: {speed:.2f} m/s")

        msg = String()
        msg.data = f"distance_to_goal: {distance:.2f}, speed: {speed:.2f}"
        self.nav_status_pub.publish(msg)

    def signal_handler(self, sig, frame):
        if self.is_shutting_down:
            self.get_logger().warn('Shutdown already in progress, ignoring signal.')
            return
        self.is_shutting_down = True

        self.get_logger().info('SIGINT received, cancelling navigation and shutting down...')

        cancel_msg = String()
        cancel_msg.data = 'Navigation task cancelled by user'
        self.nav_status_pub.publish(cancel_msg)

        if self.current_goal_handle is not None:
            cancel_future = self.current_goal_handle.cancel_goal_async()
            cancel_future.add_done_callback(self.cancel_done_and_shutdown)
        else:
            self.get_logger().info('No active goal to cancel, shutting down immediately.')
            self.shutdown_and_exit()

    def cancel_done_and_shutdown(self, future):
        cancel_response = future.result()
        if len(cancel_response.goals_canceling) > 0:
            self.get_logger().info('Navigation goal cancel request accepted')
        else:
            self.get_logger().warn('Navigation goal cancel request rejected or no goals to cancel')
        self.shutdown_and_exit()

    def shutdown_and_exit(self):
        self.get_logger().info('Shutting down rclpy and exiting...')
        rclpy.shutdown()
        sys.exit(0)

def main(args=None):
    rclpy.init(args=args)
    node = PathSender()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
