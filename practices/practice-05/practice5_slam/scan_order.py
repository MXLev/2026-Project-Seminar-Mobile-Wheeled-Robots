"""Present clockwise Webots scans in the counterclockwise order used by Karto."""
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan


def counterclockwise(scan):
    if scan.angle_increment >= 0 or not scan.ranges:
        return scan
    last = len(scan.ranges) - 1
    first_angle = scan.angle_min
    scan.angle_min = first_angle + last * scan.angle_increment
    scan.angle_max = first_angle
    scan.angle_increment = -scan.angle_increment
    scan.ranges.reverse()
    scan.intensities.reverse()
    if scan.time_increment:
        # The first output ray was the last input ray.
        first_stamp = Time.from_msg(scan.header.stamp)
        scan.header.stamp = (first_stamp + Duration(seconds=last * scan.time_increment)).to_msg()
        scan.time_increment = -scan.time_increment
    return scan


class ScanOrder(Node):
    def __init__(self):
        super().__init__('scan_order')
        self.output = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan_raw', self.on_scan, qos_profile_sensor_data)

    def on_scan(self, msg):
        self.output.publish(counterclockwise(msg))


def main(args=None):
    rclpy.init(args=args)
    node = ScanOrder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
