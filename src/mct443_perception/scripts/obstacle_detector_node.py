#!/usr/bin/env python3
"""Perception node: obstacle detection from the three front HC-SR04 sonars.

Subscribes
  /sonar/{left,center,right}/range   sensor_msgs/Range   [m], max_range = no echo (sim: sonar_range_node, robot: base_driver)
Publishes
  /obstacle/ahead                    sensor_msgs/Range   [m] nearest obstacle in front, 20 Hz.
                                     range = max_range when the way is clear. frame = sonar of the nearest echo.

Each sonar is median-filtered over the last `median_window` readings (HC-SR04 gives single spurious echoes),
readings older than `timeout` s are ignored, and the nearest of the three cones is reported.
"""
import math
import statistics
import time
from collections import deque

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range


class ObstacleDetector(Node):
    def __init__(self):
        super().__init__('obstacle_detector')
        p = lambda n, d: self.declare_parameter(n, d).value
        self.names = p('sonars', ['left', 'center', 'right'])
        self.window = p('median_window', 3)
        self.timeout = p('timeout', 0.5)
        self.max_r = p('max_range', 4.0)
        rate = p('rate', 20.0)
        self.hist = {n: deque(maxlen=self.window) for n in self.names}
        self.t_last = {n: 0.0 for n in self.names}
        self.frame = {n: f'sonar_{n}_link' for n in self.names}
        self.pub = self.create_publisher(Range, '/obstacle/ahead', 10)
        for n in self.names:
            self.create_subscription(Range, f'/sonar/{n}/range', lambda m, n=n: self.on_sonar(n, m), 10)
        self.create_timer(1.0 / rate, self.tick)

    def on_sonar(self, name, m):
        r = m.range if (math.isfinite(m.range) and m.min_range <= m.range < m.max_range - 1e-3) else self.max_r
        self.hist[name].append(r)
        self.t_last[name] = time.monotonic()
        if m.header.frame_id:
            self.frame[name] = m.header.frame_id

    def tick(self):
        now = time.monotonic()
        best, best_name = self.max_r, None
        for n in self.names:
            if self.hist[n] and now - self.t_last[n] < self.timeout:
                r = statistics.median(self.hist[n])
                if r < best:
                    best, best_name = r, n
        out = Range()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.frame[best_name] if best_name else 'base_footprint'
        out.radiation_type = Range.ULTRASOUND
        out.field_of_view = math.radians(15.0)
        out.min_range, out.max_range = 0.02, self.max_r
        out.range = float(best)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = ObstacleDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
