#!/usr/bin/env python3
"""IMU error model: the MPU6050 of the real LANEX robot, applied to Gazebo's ideal IMU.

  Gazebo /imu/data_ideal  ->  [this node]  ->  /imu/data   (what the EKF and the dashboard read)

Errors, from the real-robot runs (2026-12-22):
  gyro_bias            residual z bias after the start-up calibration: 0.0003 rad/s
  gyro_speed_coeff     vibration-induced z drift that grows with speed squared. Real robot: about -12 deg of
                       false turn in a 4 m run at 0.50 m/s (8 s), i.e. -1.5 deg/s at 0.5 m/s -> -6 (deg/s)/(m/s)^2.
                       At 0.17 m/s that gives -0.17 deg/s, which matches the slow run staying within a few degrees.
  gyro_noise           white noise, deg/s (vibration)
  bias_walk            random walk of the bias, deg/s per sqrt(s)
  no magnetometer      the MPU6050 has none: the orientation is marked unknown (orientation_covariance[0] = -1),
                       so nothing can read an absolute heading from it
The speed comes from the true wheel joint speeds (vibration depends on how fast the wheels really turn).
enabled:=false passes the IMU through unchanged (orientation included).
"""
import math
import random

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState


class ImuError(Node):
    def __init__(self):
        super().__init__('imu_error')
        p = lambda n, d: self.declare_parameter(n, d).value
        self.enabled = p('enabled', True)
        self.bias = p('gyro_bias', 0.0003)                       # rad/s
        self.k_speed = math.radians(p('gyro_speed_coeff', -6.0))  # rad/s per (m/s)^2
        self.noise = math.radians(p('gyro_noise', 0.3))
        self.walk = math.radians(p('bias_walk', 0.01))
        self.accel_noise = p('accel_noise', 0.05)                  # m/s2
        self.r = p('wheel_radius', 0.0445)
        self.joints = (p('left_joint', 'left_wheel_joint'), p('right_joint', 'right_wheel_joint'))
        self.v = 0.0
        self.t_last = None
        self.drift_sum = 0.0                                       # integrated gyro error, rad (for the log)
        self.pub = self.create_publisher(Imu, '/imu/data', 50)
        self.create_subscription(Imu, '/imu/data_ideal', self.on_imu, 50)
        self.create_subscription(JointState, '/joint_states', self.on_js, 50)
        self.create_timer(5.0, self.log)
        self.get_logger().info(
            f'IMU errors {"ON" if self.enabled else "OFF"}: bias {self.bias:.4f} rad/s, '
            f'{math.degrees(self.k_speed):.1f} (deg/s)/(m/s)^2 vibration drift, noise {math.degrees(self.noise):.2f} deg/s, '
            'no magnetometer')

    def on_js(self, m):
        try:
            i, j = m.name.index(self.joints[0]), m.name.index(self.joints[1])
            self.v = 0.5 * (m.velocity[i] + m.velocity[j]) * self.r
        except (ValueError, IndexError):
            pass

    def on_imu(self, m):
        if not self.enabled:
            self.pub.publish(m)
            return
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        dt = 0.0 if self.t_last is None else min(0.1, max(0.0, t - self.t_last))
        self.t_last = t
        self.bias += self.walk * math.sqrt(dt) * random.gauss(0, 1)
        err = self.bias + self.k_speed * self.v * self.v
        self.drift_sum += err * dt
        m.angular_velocity.z += err + self.noise * random.gauss(0, 1)
        m.linear_acceleration.x += self.accel_noise * random.gauss(0, 1)
        m.linear_acceleration.y += self.accel_noise * random.gauss(0, 1)
        m.orientation.x = m.orientation.y = m.orientation.z = 0.0
        m.orientation.w = 1.0
        m.orientation_covariance[0] = -1.0
        self.pub.publish(m)

    def log(self):
        if self.enabled and self.t_last is not None:
            self.get_logger().info(f'gyro error so far: {math.degrees(self.drift_sum):+.1f} deg of false turn '
                                   f'(speed {self.v:.2f} m/s)')


def main():
    rclpy.init()
    n = ImuError()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
