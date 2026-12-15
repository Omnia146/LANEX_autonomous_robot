"""Jetson-side driver for the ESP32 base controller (micro-ROS over USB serial).

The ESP32 (firmware/esp32_base) talks to micro_ros_agent and exposes raw topics
under /esp32/*. This node converts them into the driver-layer topics that the rest of
the stack uses - exactly the topics the Gazebo bridge + sonar_range_node publish in sim.

Sub:  /cmd_vel              geometry_msgs/Twist        [m/s, rad/s]
      /esp32/wheel_ticks    std_msgs/Int32MultiArray   [left, right] cumulative encoder counts, 50 Hz
      /esp32/imu            sensor_msgs/Imu            BNO085 game-rotation-vector + gyro + accel, 100 Hz
      /esp32/sonar          std_msgs/Float32MultiArray [left, center, right] [m], <0 = no echo, 20 Hz
Pub:  /esp32/wheel_cmd      std_msgs/Float32MultiArray [left, right] wheel speed setpoints [rad/s], 20 Hz
      /joint_states         sensor_msgs/JointState     position [rad], velocity [rad/s]
      /imu/data             sensor_msgs/Imu            frame imu_link, with covariances
      /sonar/{left,center,right}/range  sensor_msgs/Range  [m], max_range = no echo
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState, Range
from std_msgs.msg import Float32MultiArray, Int32MultiArray


class BaseDriver(Node):
    def __init__(self):
        super().__init__('base_driver')
        p = self.declare_parameter
        p('wheel_radius', 0.0445)             # [m]
        p('wheel_separation', 0.2608)          # [m]
        p('ticks_per_rev', 1496.0)            # encoder counts per WHEEL revolution (x4 quadrature x gear ratio) - measure
        p('invert_left', False)
        p('invert_right', True)               # mirrored motor
        p('max_wheel_speed', 15.0)            # [rad/s] (25GA370 ~ 140 rpm at 12 V)
        p('cmd_rate', 20.0)                   # [Hz]
        p('cmd_timeout', 0.5)                 # [s] zero the wheels if /cmd_vel stops
        p('imu_frame', 'imu_link')
        p('imu_orientation_cov', 0.0012)      # [rad^2] ~2 deg
        p('imu_gyro_cov', 1.2e-5)             # [(rad/s)^2]
        p('imu_accel_cov', 0.0025)            # [(m/s^2)^2]
        p('sonar_frames', ['sonar_left_link', 'sonar_center_link', 'sonar_right_link'])
        p('sonar_fov', 0.26)                  # [rad] HC-SR04 ~15 deg
        p('sonar_min', 0.02)
        p('sonar_max', 4.0)
        self.g = lambda n: self.get_parameter(n).value

        self.last_cmd = Twist()
        self.last_cmd_t = -1e9
        self.prev_ticks = None
        self.js_pub = self.create_publisher(JointState, '/joint_states', 20)
        self.imu_pub = self.create_publisher(Imu, '/imu/data', 50)
        self.sonar_pubs = [self.create_publisher(Range, f'/sonar/{n}/range', 10) for n in ('left', 'center', 'right')]
        self.wheel_pub = self.create_publisher(Float32MultiArray, '/esp32/wheel_cmd', 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_subscription(Int32MultiArray, '/esp32/wheel_ticks', self.on_ticks, qos_profile_sensor_data)
        self.create_subscription(Imu, '/esp32/imu', self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Float32MultiArray, '/esp32/sonar', self.on_sonar, qos_profile_sensor_data)
        self.create_timer(1.0 / self.g('cmd_rate'), self.send_cmd)

    def now(self):
        return self.get_clock().now()

    def on_cmd(self, m: Twist):
        self.last_cmd, self.last_cmd_t = m, self.now().nanoseconds * 1e-9

    def send_cmd(self):
        v, w = self.last_cmd.linear.x, self.last_cmd.angular.z
        if self.now().nanoseconds * 1e-9 - self.last_cmd_t > self.g('cmd_timeout'):
            v = w = 0.0
        r, b = self.g('wheel_radius'), self.g('wheel_separation')
        wl, wr = (v - w * b / 2) / r, (v + w * b / 2) / r
        lim = self.g('max_wheel_speed')
        scale = max(1.0, abs(wl) / lim, abs(wr) / lim)       # keep the turn radius when saturating
        wl, wr = wl / scale, wr / scale
        if self.g('invert_left'):
            wl = -wl
        if self.g('invert_right'):
            wr = -wr
        self.wheel_pub.publish(Float32MultiArray(data=[float(wl), float(wr)]))

    def on_ticks(self, m: Int32MultiArray):
        if len(m.data) < 2:
            return
        t = self.now()
        k = 2 * math.pi / self.g('ticks_per_rev')
        pl = m.data[0] * k * (-1 if self.g('invert_left') else 1)
        pr = m.data[1] * k * (-1 if self.g('invert_right') else 1)
        vl = vr = 0.0
        if self.prev_ticks is not None:
            dt = (t - self.prev_ticks[0]).nanoseconds * 1e-9
            if dt > 0:
                vl, vr = (pl - self.prev_ticks[1]) / dt, (pr - self.prev_ticks[2]) / dt
        self.prev_ticks = (t, pl, pr)
        js = JointState()
        js.header.stamp = t.to_msg()
        js.name = ['left_wheel_joint', 'right_wheel_joint']
        js.position = [pl, pr]
        js.velocity = [vl, vr]
        self.js_pub.publish(js)

    def on_imu(self, m: Imu):
        m.header.stamp = self.now().to_msg()        # ESP32 clock is not synced; stamp on arrival
        m.header.frame_id = self.g('imu_frame')
        oc, gc, ac = self.g('imu_orientation_cov'), self.g('imu_gyro_cov'), self.g('imu_accel_cov')
        m.orientation_covariance = [oc, 0., 0., 0., oc, 0., 0., 0., oc]
        m.angular_velocity_covariance = [gc, 0., 0., 0., gc, 0., 0., 0., gc]
        m.linear_acceleration_covariance = [ac, 0., 0., 0., ac, 0., 0., 0., ac]
        self.imu_pub.publish(m)

    def on_sonar(self, m: Float32MultiArray):
        stamp = self.now().to_msg()
        frames = self.g('sonar_frames')
        for i, pub in enumerate(self.sonar_pubs):
            if i >= len(m.data):
                break
            r = Range()
            r.header.stamp = stamp
            r.header.frame_id = frames[i]
            r.radiation_type = Range.ULTRASOUND
            r.field_of_view = self.g('sonar_fov')
            r.min_range, r.max_range = self.g('sonar_min'), self.g('sonar_max')
            d = m.data[i]
            r.range = float(d) if r.min_range <= d < r.max_range else r.max_range   # same as sim: max = no echo
            pub.publish(r)


def main():
    rclpy.init()
    node = BaseDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.wheel_pub.publish(Float32MultiArray(data=[0.0, 0.0]))
        node.destroy_node()
        rclpy.try_shutdown()
