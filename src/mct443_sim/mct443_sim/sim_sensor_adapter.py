"""Makes the simulated sensors look like the real robot's driver layer.

- sonar ray cones (LaserScan) -> sensor_msgs/Range, like the ESP32 HC-SR04 readings
- wheel joint states (500 Hz, every physics step) -> 50 Hz, like the ESP32 encoder topic

Sub: /sim/sonar_{left,center,right}/scan  sensor_msgs/LaserScan
     /sim/wheel_joint_states              sensor_msgs/JointState
Pub: /sonar/{left,center,right}           sensor_msgs/Range  [m], 20 Hz
     /wheel/joint_states                  sensor_msgs/JointState [rad, rad/s], 50 Hz
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, LaserScan, Range


class SimSensorAdapter(Node):
    def __init__(self):
        super().__init__('sim_sensor_adapter')
        self.declare_parameter('sonars', ['left', 'center', 'right'])
        self.declare_parameter('field_of_view', 0.26)
        self.declare_parameter('min_range', 0.02)
        self.declare_parameter('max_range', 4.0)
        self.declare_parameter('joint_state_rate', 50.0)
        self.js_period = 1.0 / self.get_parameter('joint_state_rate').value
        self.js_last = -1.0
        self.js_pub = self.create_publisher(JointState, '/wheel/joint_states', 20)
        self.create_subscription(JointState, '/sim/wheel_joint_states', self.on_js, qos_profile_sensor_data)
        self.fov = self.get_parameter('field_of_view').value
        self.rmin = self.get_parameter('min_range').value
        self.rmax = self.get_parameter('max_range').value
        self.pubs = {}
        for name in self.get_parameter('sonars').value:
            self.pubs[name] = self.create_publisher(Range, f'/sonar/{name}', 10)
            self.create_subscription(LaserScan, f'/sim/sonar_{name}/scan',
                                     lambda m, n=name: self.on_scan(n, m), qos_profile_sensor_data)

    def on_js(self, m: JointState):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if t - self.js_last >= self.js_period - 1e-4 or t < self.js_last:
            self.js_last = t
            self.js_pub.publish(m)

    def on_scan(self, name, scan: LaserScan):
        valid = [r for r in scan.ranges if math.isfinite(r) and self.rmin <= r <= self.rmax]
        out = Range()
        out.header = scan.header
        out.radiation_type = Range.ULTRASOUND
        out.field_of_view = self.fov
        out.min_range = self.rmin
        out.max_range = self.rmax
        out.range = min(valid) if valid else math.inf   # REP-117: +inf = nothing in range
        self.pubs[name].publish(out)


def main():
    rclpy.init()
    node = SimSensorAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
