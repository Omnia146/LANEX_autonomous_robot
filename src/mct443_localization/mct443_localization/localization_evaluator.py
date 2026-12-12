"""Sim-only: compares /odometry/filtered and /odom/wheel against /sim/ground_truth.

Pub: /localization/error  std_msgs/Float32MultiArray
     [ekf_pos_err_m, ekf_yaw_err_rad, wheel_pos_err_m, wheel_yaw_err_rad], 5 Hz
Both estimates start at (0,0,0) in `odom`; the ground truth start pose is used as
the offset so the errors are comparable.
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Evaluator(Node):
    def __init__(self):
        super().__init__('localization_evaluator')
        self.gt0 = None
        self.gt = self.ekf = self.wheel = None
        self.create_subscription(Odometry, '/sim/ground_truth', self.on_gt, 10)
        self.create_subscription(Odometry, '/odometry/filtered', lambda m: setattr(self, 'ekf', m), 10)
        self.create_subscription(Odometry, '/odom/wheel', lambda m: setattr(self, 'wheel', m), 10)
        self.pub = self.create_publisher(Float32MultiArray, '/localization/error', 10)
        self.create_timer(0.2, self.tick)

    def on_gt(self, m):
        p = m.pose.pose
        if self.gt0 is None:
            self.gt0 = (p.position.x, p.position.y, yaw_of(p.orientation))
        x0, y0, th0 = self.gt0
        dx, dy = p.position.x - x0, p.position.y - y0
        c, s = math.cos(-th0), math.sin(-th0)
        self.gt = (c * dx - s * dy, s * dx + c * dy, wrap(yaw_of(p.orientation) - th0))

    def err(self, m):
        if m is None or self.gt is None:
            return math.nan, math.nan
        p = m.pose.pose
        return (math.hypot(p.position.x - self.gt[0], p.position.y - self.gt[1]),
                abs(wrap(yaw_of(p.orientation) - self.gt[2])))

    def tick(self):
        e1, e2 = self.err(self.ekf), self.err(self.wheel)
        self.pub.publish(Float32MultiArray(data=[float(e1[0]), float(e1[1]), float(e2[0]), float(e2[1])]))


def main():
    rclpy.init()
    node = Evaluator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
