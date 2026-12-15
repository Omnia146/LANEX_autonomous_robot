#!/usr/bin/env python3
"""Real robot only: wheel odometry from the encoders, so the robot provides the same /odom + TF that the
Gazebo DiffDrive plugin provides in simulation.

Subscribes  /joint_states   sensor_msgs/JointState  left/right_wheel_joint position [rad] (from base_driver), 50 Hz
Publishes   /odom           nav_msgs/Odometry       odom -> base_footprint, pose [m, rad], twist [m/s, rad/s], 50 Hz
            TF odom -> base_footprint (publish_tf)
"""
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster


class WheelOdometry(Node):
    def __init__(self):
        super().__init__('wheel_odometry')
        p = lambda n, d: self.declare_parameter(n, d).value
        self.lj, self.rj = p('left_joint', 'left_wheel_joint'), p('right_joint', 'right_wheel_joint')
        self.r = p('wheel_radius', 0.0445)
        self.b = p('wheel_separation', 0.2608)
        self.ls, self.rs = p('left_scale', 1.0), p('right_scale', 1.0)
        self.of, self.bf = p('odom_frame', 'odom'), p('base_frame', 'base_footprint')
        self.publish_tf = p('publish_tf', True)
        self.prev = None
        self.x = self.y = self.th = 0.0
        self.pub = self.create_publisher(Odometry, '/odom', 20)
        self.tfb = TransformBroadcaster(self)
        self.create_subscription(JointState, p('joint_topic', '/joint_states'), self.on_js, 50)

    def on_js(self, m):
        try:
            il, ir = m.name.index(self.lj), m.name.index(self.rj)
        except ValueError:
            return
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        pl, pr = m.position[il], m.position[ir]
        if self.prev is None:
            self.prev = (t, pl, pr)
            return
        t0, pl0, pr0 = self.prev
        dt = t - t0
        if dt <= 0.0:
            return
        self.prev = (t, pl, pr)
        dl, dr = (pl - pl0) * self.r * self.ls, (pr - pr0) * self.r * self.rs
        ds, dth = (dl + dr) / 2, (dr - dl) / self.b
        self.x += ds * math.cos(self.th + dth / 2)
        self.y += ds * math.sin(self.th + dth / 2)
        self.th = math.atan2(math.sin(self.th + dth), math.cos(self.th + dth))
        qz, qw = math.sin(self.th / 2), math.cos(self.th / 2)

        o = Odometry()
        o.header.stamp = m.header.stamp
        o.header.frame_id, o.child_frame_id = self.of, self.bf
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = qz, qw
        o.twist.twist.linear.x, o.twist.twist.angular.z = ds / dt, dth / dt
        o.pose.covariance[0] = o.pose.covariance[7] = 0.01
        o.pose.covariance[35] = 0.05
        o.twist.covariance[0], o.twist.covariance[35] = 0.002, 0.01
        self.pub.publish(o)
        if self.publish_tf:
            tf = TransformStamped()
            tf.header = o.header
            tf.child_frame_id = self.bf
            tf.transform.translation.x, tf.transform.translation.y = self.x, self.y
            tf.transform.rotation.z, tf.transform.rotation.w = qz, qw
            self.tfb.sendTransform(tf)


def main():
    rclpy.init()
    node = WheelOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
