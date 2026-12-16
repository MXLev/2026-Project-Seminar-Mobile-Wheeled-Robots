"""Send one route when Nav2 is active and measure it with Webots ground truth."""

import csv
import json
import math
import time
from pathlib import Path

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseArray, PoseStamped
from message_filters import Subscriber, TimeSynchronizer
from nav2_msgs.action import NavigateThroughPoses
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import PointCloud
from std_srvs.srv import Trigger
from tf_transformations import euler_from_quaternion

from .results import evaluate


def make_pose(x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.z = math.sin(yaw / 2)
    pose.pose.orientation.w = math.cos(yaw / 2)
    return pose


class Experiment(Node):
    def __init__(self):
        super().__init__('experiment')
        self.output = Path(self.declare_parameter('output_dir', 'results').value)
        share = Path(get_package_share_directory('practice6_nav2'))
        self.route = yaml.safe_load((share / 'config/route.yaml').read_text())
        self.navigator = ActionClient(self, NavigateThroughPoses, 'navigate_through_poses')
        self.active = self.create_client(Trigger, 'lifecycle_manager_navigation/is_active')
        self.finish = self.create_client(Trigger, 'finish_experiment')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.waypoints = self.create_publisher(PoseArray, 'waypoints', qos)

        poses = Subscriber(self, PoseStamped, 'ground_truth', qos_profile=100)
        contacts = Subscriber(self, PointCloud, 'contacts', qos_profile=100)
        self.sync = TimeSynchronizer([poses, contacts], queue_size=100)
        self.sync.registerCallback(self.record)
        self.samples = []
        self.start_ms = None
        self.end_ms = None
        self.recoveries = 0
        self.status = None
        self.error_code = None

    def now_ms(self):
        return round(self.get_clock().now().nanoseconds / 1e6)

    def record(self, pose, contacts):
        stamp = round(Time.from_msg(pose.header.stamp).nanoseconds / 1e6)
        position = pose.pose.position
        q = pose.pose.orientation
        yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
        self.samples.append((stamp, round(position.x, 6), round(position.y, 6),
                             round(yaw, 6), len(contacts.points)))

    def wait_for_navigation(self):
        deadline = time.monotonic() + 70
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if not (self.samples and self.now_ms() and self.navigator.server_is_ready()
                    and self.active.service_is_ready()):
                continue
            request = self.active.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(self, request, timeout_sec=2.0)
            if request.done() and request.result().success:
                return
        raise TimeoutError('Nav2, clock or supervisor not ready after 70 s')

    def feedback(self, message):
        self.recoveries = message.feedback.number_of_recoveries

    def navigate(self):
        self.wait_for_navigation()
        poses = [make_pose(*point) for point in self.route['poses']]
        self.waypoints.publish(PoseArray(header=poses[0].header, poses=[p.pose for p in poses]))
        self.get_logger().info(f'Sending {len(poses)} poses to Nav2')
        self.start_ms = self.now_ms()
        request = self.navigator.send_goal_async(
            NavigateThroughPoses.Goal(poses=poses), feedback_callback=self.feedback)
        rclpy.spin_until_future_complete(self, request, timeout_sec=10.0)
        if not request.done():
            raise TimeoutError('No goal acknowledgement')
        goal = request.result()
        if not goal.accepted:
            raise RuntimeError('Nav2 rejected the route')

        result = goal.get_result_async()
        deadline = time.monotonic() + 210
        while not result.done():
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.now_ms() - self.start_ms > self.route['time_limit'] * 1000:
                goal.cancel_goal_async()
                raise TimeoutError('Route time limit exceeded')
            if time.monotonic() > deadline:
                goal.cancel_goal_async()
                raise TimeoutError('Navigation wall time limit exceeded')

        self.end_ms = self.now_ms()
        response = result.result()
        self.status = response.status
        self.error_code = response.result.error_code
        if self.status != GoalStatus.STATUS_SUCCEEDED or self.error_code:
            raise RuntimeError(f'Nav2 status {self.status}, error {self.error_code}: '
                               f'{response.result.error_msg}')

    def save(self, error):
        if self.end_ms is None:
            self.end_ms = self.now_ms()
        rows = []
        if self.start_ms is not None:
            # The clock and the two supervisor topics can arrive in different orders.
            deadline = time.monotonic() + 3
            while self.samples[-1][0] < self.end_ms and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.05)
            for stamp, x, y, yaw, contacts in self.samples:
                if self.start_ms <= stamp <= self.end_ms:
                    rows.append(((stamp - self.start_ms) / 1000, x, y, yaw, contacts))

        elapsed = (self.end_ms - self.start_ms) / 1000 if self.start_ms is not None else None
        summary = {
            'route': self.route, 'start_ms': self.start_ms, 'end_ms': self.end_ms,
            'duration_s': elapsed, 'action_status': self.status, 'error_code': self.error_code,
            'nav2_success': not error, 'error': error,
            'recoveries': self.recoveries,
        }
        summary.update(evaluate(rows, summary))
        with (self.output / 'trajectory.csv').open('w', newline='') as stream:
            writer = csv.writer(stream, lineterminator='\n')
            writer.writerow(['t_s', 'x_m', 'y_m', 'yaw_rad', 'contact_points'])
            for t, x, y, yaw, count in rows:
                writer.writerow([f'{t:.3f}', f'{x:.6f}', f'{y:.6f}', f'{yaw:.6f}', count])
        (self.output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
        status = 'PASS' if summary['success'] else 'FAIL'
        self.get_logger().info(
            f"{status} | {elapsed} s | targets: {summary['reached_s']} | "
            f"collisions: {summary['collisions']} | saved to {self.output}")
        return summary['success']


def main(args=None):
    rclpy.init(args=args)
    node = Experiment()
    try:
        node.output.mkdir(parents=True, exist_ok=False)
        error = ''
        try:
            node.navigate()
        except (RuntimeError, TimeoutError) as exc:
            error = str(exc)
            node.get_logger().error(error)
        return 0 if node.save(error) else 1
    except (KeyboardInterrupt, ExternalShutdownException):
        return 1
    finally:
        if rclpy.ok() and node.finish.service_is_ready():
            request = node.finish.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, request, timeout_sec=2.0)
        node.destroy_node()
        rclpy.try_shutdown()
