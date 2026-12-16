"""Webots supervisor for the flat arena. Both streams use the same step stamp."""

import numpy as np
import rclpy
from geometry_msgs.msg import Point32, PoseStamped, TransformStamped
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState, PointCloud
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster
from tf_transformations import quaternion_from_matrix


class GroundTruth:
    def init(self, webots_node, properties):
        self.supervisor = webots_node.robot
        self.robot = self.supervisor.getFromDef('TURTLEBOT')
        if self.robot is None:
            raise RuntimeError('Missing DEF TURTLEBOT in the world')
        self.start_position = self.robot.getField('translation').getSFVec3f()
        self.start_rotation = self.robot.getField('rotation').getSFRotation()
        step_ms = int(self.supervisor.getBasicTimeStep())
        self.robot.enableContactPointsTracking(step_ms, True)
        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node('ground_truth')
        self.clock = self.node.create_publisher(Clock, '/clock', 10)
        self.pose = self.node.create_publisher(PoseStamped, '/ground_truth', 50)
        self.contacts = self.node.create_publisher(PointCloud, '/contacts', 50)
        self.tf = TransformBroadcaster(self.node)
        self.wheels = self.node.create_subscription(
            JointState, '/joint_states', self.prepare_start, qos_profile_sensor_data)
        self.finish_at = None
        self.node.create_service(Trigger, 'finish_experiment', self.finish)

    def prepare_start(self, joints):
        # Restore the world pose once after motor initialization, before sending the goal.
        if not {'left wheel motor', 'right wheel motor'}.issubset(joints.name):
            return
        self.robot.getField('translation').setSFVec3f(self.start_position)
        self.robot.getField('rotation').setSFRotation(self.start_rotation)
        self.robot.resetPhysics()
        self.node.destroy_subscription(self.wheels)
        self.wheels = None

    def finish(self, request, response):
        # Return the acknowledgement before Webots closes both external controllers.
        self.finish_at = self.supervisor.getTime() + 1.5
        response.success = True
        return response

    def step(self):
        rclpy.spin_once(self.node, timeout_sec=0.0)
        if self.finish_at is not None and self.supervisor.getTime() >= self.finish_at:
            self.supervisor.simulationQuit(0)
            return
        stamp = Time(seconds=self.supervisor.getTime()).to_msg()
        self.clock.publish(Clock(clock=stamp))
        if self.wheels is not None:
            return

        matrix = np.array(self.robot.getPose()).reshape(4, 4)
        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = 'map'
        p = pose.pose.position
        p.x, p.y, p.z = map(float, matrix[:3, 3])
        q = pose.pose.orientation
        q.x, q.y, q.z, q.w = map(float, quaternion_from_matrix(matrix))
        self.pose.publish(pose)

        transform = TransformStamped(header=pose.header, child_frame_id='base_link_gt')
        t = transform.transform.translation
        t.x, t.y, t.z = p.x, p.y, p.z
        transform.transform.rotation = q
        self.tf.sendTransform(transform)

        # The floor is at z=0. Include descendants (both wheels and the caster).
        contacts = PointCloud(header=pose.header)
        for contact in self.robot.getContactPoints(True):
            x, y, z = contact.getPoint()
            if z > 0.001:
                contacts.points.append(Point32(x=x, y=y, z=z))
        self.contacts.publish(contacts)
