#!/usr/bin/env python3
"""Wheel odometry from the encoders, like the real robot's encoder node.

  /joint_states (wheel angles)  ->  encoder ticks  ->  dead reckoning  ->  /odom  +  TF odom -> base_footprint

The wheel angle is turned into whole encoder counts (ticks_per_rev), so the odometry has the quantisation of a real
encoder. It uses the NOMINAL wheel radius and wheel separation: if the real wheels differ (wheel-size error in the URDF)
or slip, the odometry drifts exactly as it would on the robot. The perfect odometry of the Gazebo plugin is not used.
"""
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
import tf2_ros


class WheelOdometry(Node):
    def __init__(self):
        super().__init__('wheel_odometry')
        p = lambda n, d: self.declare_parameter(n, d).value
        self.r = p('wheel_radius', 0.0445)
        self.b = p('wheel_separation', 0.22)
        self.cpr = p('ticks_per_rev', 374)            # JGA25-370: 11 pulses/rev Hall x 34:1 gear (1x decoding)
        self.joints = (p('left_joint', 'left_wheel_joint'), p('right_joint', 'right_wheel_joint'))
        self.odom_f, self.base_f = p('odom_frame', 'odom'), p('base_frame', 'base_footprint')
        self.publish_tf = p('publish_tf', True)
        self.x = self.y = self.th = 0.0
        self.ticks0 = None
        self.last = None
        self.pub = self.create_publisher(Odometry, '/odom', 20)
        self.tf = tf2_ros.TransformBroadcaster(self)
        self.create_subscription(JointState, '/joint_states', self.on_js, 50)
        self.get_logger().info(f'wheel odometry: r {self.r} m, b {self.b} m, {self.cpr} ticks/rev')

    def on_js(self, m):
        try:
            i, j = m.name.index(self.joints[0]), m.name.index(self.joints[1])
        except ValueError:
            return
        k = self.cpr / (2 * math.pi)
        ticks = (math.floor(m.position[i] * k), math.floor(m.position[j] * k))
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.last is None:
            self.last = (ticks, t)
            return
        (tl, tr), t0 = self.last
        dt = t - t0
        if dt <= 0.0:
            return
        self.last = (ticks, t)
        dl = (ticks[0] - tl) * 2 * math.pi * self.r / self.cpr
        dr = (ticks[1] - tr) * 2 * math.pi * self.r / self.cpr
        ds, dth = (dl + dr) / 2, (dr - dl) / self.b
        thm = self.th + dth / 2
        self.x += ds * math.cos(thm)
        self.y += ds * math.sin(thm)
        self.th = math.atan2(math.sin(self.th + dth), math.cos(self.th + dth))
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = m.header.stamp, self.odom_f, self.base_f
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(self.th / 2), math.cos(self.th / 2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = ds / dt, dth / dt
        self.pub.publish(o)
        if self.publish_tf:
            tf = TransformStamped()
            tf.header.stamp, tf.header.frame_id, tf.child_frame_id = m.header.stamp, self.odom_f, self.base_f
            tf.transform.translation.x, tf.transform.translation.y = self.x, self.y
            tf.transform.rotation.z, tf.transform.rotation.w = o.pose.pose.orientation.z, o.pose.pose.orientation.w
            self.tf.sendTransform(tf)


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
