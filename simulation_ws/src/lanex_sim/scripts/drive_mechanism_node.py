#!/usr/bin/env python3
"""Drive mechanism model: what the motors really do with a velocity command (the "motor driver + motors" of the robot).

  /cmd_vel (controller)  ->  [this node]  ->  /motor/cmd_vel  ->  Gazebo DiffDrive (wheels)

The controller asks for (v, w). The node turns that into left/right wheel speeds and adds the errors a real
L298N + JGA25-370 drive has, then sends what the wheels will actually do:
  left_gain, right_gain   motors that are not identical (same PWM, different speed)          -> the robot curves
  deadband                below this wheel speed the motor does not turn (static friction)
  time_constant           first-order motor lag: the wheel speed follows the command with tau
  speed_noise             random wheel-speed variation (load, PWM ripple, battery), correlated over noise_corr_time
On top of this the URDF can make the wheels physically different in size (left/right_wheel_radius_scale) and the
physics adds real slip. None of these are known to the controller or to the odometry.
enabled:=false passes the command through unchanged (ideal drive).
"""
import math
import random

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray


class DriveMechanism(Node):
    def __init__(self):
        super().__init__('drive_mechanism')
        p = lambda n, d: self.declare_parameter(n, d).value
        self.enabled = p('enabled', True)
        self.b = p('wheel_separation', 0.22)
        self.left_gain = p('left_gain', 0.97)
        self.right_gain = p('right_gain', 1.02)
        self.deadband = p('deadband', 0.02)
        self.tau = p('time_constant', 0.12)
        self.sigma = p('speed_noise', 0.005)
        self.tc = p('noise_corr_time', 0.3)
        self.timeout = p('cmd_timeout', 0.5)
        self.rate = p('rate', 50.0)
        self.target = (0.0, 0.0)
        self.t_cmd = None
        self.vw = [0.0, 0.0]            # actual wheel speeds (left, right) m/s
        self.noise = [0.0, 0.0]
        self.t_last = None
        self.pub = self.create_publisher(Twist, '/motor/cmd_vel', 10)
        self.pub_dbg = self.create_publisher(Float32MultiArray, '/motor/wheel_speeds', 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_timer(1.0 / self.rate, self.step)
        self.get_logger().info(
            f'drive mechanism {"WITH errors" if self.enabled else "ideal"}: gains L {self.left_gain} R {self.right_gain}, '
            f'deadband {self.deadband} m/s, tau {self.tau} s, noise {self.sigma} m/s')

    def on_cmd(self, m):
        self.target = (m.linear.x, m.angular.z)
        self.t_cmd = self.get_clock().now()

    def step(self):
        now = self.get_clock().now()
        dt = 1.0 / self.rate if self.t_last is None else (now - self.t_last).nanoseconds * 1e-9
        self.t_last = now
        if dt <= 0.0:
            return
        v, w = self.target
        if self.t_cmd is None or (now - self.t_cmd).nanoseconds * 1e-9 > self.timeout:
            v = w = 0.0                                    # no command: motors stop
        out = Twist()
        if not self.enabled:
            out.linear.x, out.angular.z = float(v), float(w)
            self.pub.publish(out)
            return
        cmd = [v - w * self.b / 2, v + w * self.b / 2]     # wheel speeds the controller wants
        gain = [self.left_gain, self.right_gain]
        a = min(1.0, dt / max(self.tau, 1e-3))
        for i in range(2):
            tgt = cmd[i] * gain[i]
            if abs(cmd[i]) < self.deadband:
                tgt = 0.0
            self.vw[i] += (tgt - self.vw[i]) * a          # motor lag
            # Ornstein-Uhlenbeck (coloured) noise, std sigma, correlation time tc
            self.noise[i] += -self.noise[i] * dt / self.tc + self.sigma * math.sqrt(2 * dt / self.tc) * random.gauss(0, 1)
        moving = [abs(x) > 1e-3 for x in self.vw]
        vl = self.vw[0] + (self.noise[0] if moving[0] else 0.0)
        vr = self.vw[1] + (self.noise[1] if moving[1] else 0.0)
        out.linear.x, out.angular.z = (vl + vr) / 2, (vr - vl) / self.b
        self.pub.publish(out)
        self.pub_dbg.publish(Float32MultiArray(data=[float(cmd[0]), float(cmd[1]), float(vl), float(vr)]))


def main():
    rclpy.init()
    node = DriveMechanism()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.pub.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
