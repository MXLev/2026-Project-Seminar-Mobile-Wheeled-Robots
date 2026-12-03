"""Drive four laps; use the supervisor only to measure progress."""
import math
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_msgs.msg import TFMessage


class Experiment(Node):
    def __init__(self):
        super().__init__('circle_experiment')
        self.cmd = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.create_subscription(TFMessage, '/tf', self.on_tf, 100)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.create_timer(0.1, self.tick)
        self.point = None
        self.has_odom = False
        self.map_received = False
        self.has_map_tf = False
        self.started = False
        self.last_angle = None
        self.travel_angle = 0.0
        self.laps = 0
        self.stopped_at = None
        self.map_deadline = None
        self.final_map_received = False
        self.done = False

    def on_odom(self, msg):
        self.has_odom = True

    def on_tf(self, message):
        for t in message.transforms:
            if (t.header.frame_id, t.child_frame_id) == ('map', 'odom'):
                self.has_map_tf = True
            if (t.header.frame_id, t.child_frame_id) != ('world', 'base_link_gt'):
                continue
            x, y = t.transform.translation.x, t.transform.translation.y
            self.point = (x, y)
            if self.started and self.stopped_at is None:
                angle = math.atan2(y, x)
                delta = angle - self.last_angle
                self.travel_angle += math.atan2(math.sin(delta), math.cos(delta))
                self.last_angle = angle

    def on_map(self, msg):
        self.map_received = msg.info.width > 0 and msg.info.height > 0
        if self.stopped_at is not None and self.map_received:
            # The map publisher can restamp the most recent accepted scan.
            # Wait for a map actually published with a post-lap lidar timestamp.
            stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
            if stamp >= self.stopped_at:
                self.final_map_received = True

    def recorder_ready(self):
        topics = ('/cmd_vel', '/tf', '/tf_static', '/map', '/odom', '/clock')
        return all(any(s.node_name == 'practice_bag' for s in
                       self.get_subscriptions_info_by_topic(topic)) for topic in topics)

    def publish_command(self, moving):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        if moving:
            msg.twist.linear.x = 0.18
            msg.twist.angular.z = 0.10
        self.cmd.publish(msg)

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if not self.started:
            if (self.point is None or not self.has_odom or not self.map_received
                    or not self.has_map_tf or not self.recorder_ready()):
                return
            self.last_angle = math.atan2(self.point[1], self.point[0])
            self.started = True
            self.get_logger().info(f'Bag and SLAM ready, starting motion at t={now:.2f} s')

        laps = min(4, int(self.travel_angle / math.tau))
        if laps > self.laps:
            self.laps = laps
            self.get_logger().info(f'Lap {laps}/4 at t={now:.2f} s')
        if self.stopped_at is None and self.travel_angle >= 4 * math.tau:
            self.stopped_at = now
            # SLAM publishes maps on a wall timer, even when Webots runs fast.
            self.map_deadline = time.monotonic() + 45.0
        self.publish_command(self.stopped_at is None)
        if self.final_map_received and now - self.stopped_at > 1.0:
            self.get_logger().info('Four laps and final map recorded.')
            self.done = True
        elif self.map_deadline is not None and time.monotonic() > self.map_deadline:
            raise RuntimeError('Timed out waiting for a post-lap map')


def main(args=None):
    rclpy.init(args=args)
    node = Experiment()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.publish_command(False)
        node.destroy_node()
        rclpy.try_shutdown()
