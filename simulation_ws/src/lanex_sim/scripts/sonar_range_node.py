#!/usr/bin/env python3
"""Turns the simulated sonar ray fans (/sonar/<name>/scan, LaserScan) into sensor_msgs/Range on /sonar/<name>/range,
like an HC-SR04 driver: the nearest echo in the cone, or max range when nothing is seen."""
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, Range


class SonarRange(Node):
    def __init__(self):
        super().__init__('sonar_range_node')
        names = self.declare_parameter('sonars', ['left', 'center', 'right']).value
        self.fov = self.declare_parameter('field_of_view', math.radians(15.0)).value
        self.min_r = self.declare_parameter('min_range', 0.02).value
        self.max_r = self.declare_parameter('max_range', 4.0).value
        self.pubs = {}
        for n in names:
            self.pubs[n] = self.create_publisher(Range, f'/sonar/{n}/range', 10)
            self.create_subscription(LaserScan, f'/sonar/{n}/scan', lambda m, n=n: self.on_scan(n, m), 10)

    def on_scan(self, name, scan):
        hits = [r for r in scan.ranges if math.isfinite(r) and self.min_r <= r <= self.max_r]
        out = Range()
        out.header = scan.header
        out.radiation_type = Range.ULTRASOUND
        out.field_of_view = self.fov
        out.min_range = self.min_r
        out.max_range = self.max_r
        out.range = min(hits) if hits else self.max_r
        self.pubs[name].publish(out)


def main():
    rclpy.init()
    rclpy.spin(SonarRange())


if __name__ == '__main__':
    main()
