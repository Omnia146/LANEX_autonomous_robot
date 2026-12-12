"""Differential-drive wheel odometry from encoder joint states.

Sub:  /wheel/joint_states  sensor_msgs/JointState  (position [rad], velocity [rad/s]), ~50 Hz
Pub:  /odom/wheel          nav_msgs/Odometry  (odom -> base_footprint, twist in base frame), same rate
TF is NOT published here: the EKF (robot_localization) owns odom -> base_footprint.
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


class WheelOdometry(Node):
    def __init__(self):
        super().__init__('wheel_odometry')
        p = self.declare_parameter
        p('left_joint', 'left_wheel_joint')
        p('right_joint', 'right_wheel_joint')
        p('wheel_radius', 0.0325)          # [m]
        p('wheel_separation', 0.236)       # [m]
        p('left_scale', 1.0)               # calibration factors
        p('right_scale', 1.0)
        p('odom_frame', 'odom')
        p('base_frame', 'base_footprint')
        p('twist_cov_vx', 0.002)
        p('twist_cov_wz', 0.01)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.lj, self.rj = g('left_joint'), g('right_joint')
        self.r, self.b = g('wheel_radius'), g('wheel_separation')
        self.ls, self.rs = g('left_scale'), g('right_scale')
        self.of, self.bf = g('odom_frame'), g('base_frame')
        self.cov = (g('twist_cov_vx'), g('twist_cov_wz'))
        self.prev = None
        self.x = self.y = self.th = 0.0
        self.pub = self.create_publisher(Odometry, '/odom/wheel', 20)
        self.create_subscription(JointState, '/wheel/joint_states', self.on_js, qos_profile_sensor_data)

    def on_js(self, m: JointState):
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
        dl = (pl - pl0) * self.r * self.ls
        dr = (pr - pr0) * self.r * self.rs
        ds, dth = (dl + dr) / 2, (dr - dl) / self.b
        self.x += ds * math.cos(self.th + dth / 2)
        self.y += ds * math.sin(self.th + dth / 2)
        self.th = math.atan2(math.sin(self.th + dth), math.cos(self.th + dth))

        o = Odometry()
        o.header.stamp = m.header.stamp
        o.header.frame_id = self.of
        o.child_frame_id = self.bf
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        o.pose.pose.orientation.z = math.sin(self.th / 2)
        o.pose.pose.orientation.w = math.cos(self.th / 2)
        o.pose.covariance[0] = o.pose.covariance[7] = 0.01
        o.pose.covariance[35] = 0.05
        o.twist.twist.linear.x = ds / dt
        o.twist.twist.angular.z = dth / dt
        o.twist.covariance[0] = self.cov[0]
        o.twist.covariance[7] = 1e-4          # non-holonomic: vy ~ 0
        o.twist.covariance[35] = self.cov[1]
        for i in (14, 21, 28):
            o.twist.covariance[i] = 1e3
        self.pub.publish(o)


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
