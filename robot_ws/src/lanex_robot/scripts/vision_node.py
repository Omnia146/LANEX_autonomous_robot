#!/usr/bin/env python3
"""Camera (zed_uvc) and lane detector (lane_detector) in one program, for the Raspberry Pi.

As two programs every picture (758 kB) went through DDS: too big for its shared memory, so a third of them got lost and the
rest came late. Here the detector gets the newest picture directly. The nodes, topics and parameters keep their names.
"""
import os
import sys

import cv2
import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor

sys.path.insert(0, os.path.join(get_package_prefix('lanex_autonomy'), 'lib', 'lanex_autonomy'))
from lane_detector_node import LaneDetector    # noqa: E402
from zed_uvc_node import ZedUvc                # noqa: E402


def main():
    cv2.setNumThreads(2)
    rclpy.init()
    detector = LaneDetector(direct=True)
    camera = ZedUvc(sink=detector.feed)
    ex = SingleThreadedExecutor()
    ex.add_node(detector)
    ex.add_node(camera)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if camera.cap is not None:
            camera.cap.release()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
