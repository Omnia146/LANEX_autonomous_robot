#!/usr/bin/env python3
"""Control node: keeps the robot in the centre of its lane, between the two tape lines, from the lines the camera sees.
Task 2 adds sonar-triggered lane changes around obstacles. No path, no timing and no Gazebo pose: every command is
computed from the latest camera frame (/lane/lines), the sonars and the wheel odometry (/odom).

Subscribes
  /lane/lines                std_msgs/Float32MultiArray  tape lines from lane_detector ([a, b, x_lo, x_hi, n] per line)
  /sonar/{left,center,right}/range  sensor_msgs/Range    front ultrasonic sensors
  /odom                      nav_msgs/Odometry  wheel odometry (pose x, y, yaw): distance driven, end-of-track position
  /lanex/command            std_msgs/String    start | stop | reset | manual | change (from the dashboard)
  /lanex/manual_cmd         geometry_msgs/Twist  dashboard driving, passed on only in MANUAL
Publishes
  /cmd_vel                   geometry_msgs/Twist
  /lane_follower/target      geometry_msgs/PointStamped  aim point in base_footprint (drawn by the detector)
  /lane_follower/state       std_msgs/String  JSON status

States
  IDLE     waiting for "start" (autostart:=true skips it)
  FOLLOW   pure pursuit to the centre of the current lane at the lookahead distance, plus a slow integral term that
           cancels a constant steering bias of the drive (motor / wheel mismatch)
  CHANGE   (lane_change_enabled) an obstacle is ahead in the lane: aim at the centre of the other lane until the robot
           is centred and straight in it
  BLOCKED  (lane changes disabled, Task 1) an obstacle is closer than stop_distance: wait until it is gone
  DONE     the camera saw every tape line end at the same distance (the finish), the robot drove up to it (odometry)
           and stopped. Fallback: no tape at all for line_lost_stop seconds.
  STOPPED  stopped by the user
  MANUAL   the user drives from the dashboard (W A S D); no command for 0.4 s -> stop
"""
import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Range
from std_msgs.msg import Float32MultiArray, String

from lane_vision import lane_centres


class SeenLine:
    def __init__(self, a, b, x_lo, x_hi, n):
        self.a, self.b, self.x_lo, self.x_hi, self.n = a, b, x_lo, x_hi, n

    def y_at(self, x):
        return self.a + self.b * x


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class LaneFollower(Node):
    def __init__(self):
        super().__init__('lane_follower')
        p = lambda n, d: self.declare_parameter(n, d).value
        self.task = p('task', 'task1')
        self.lane_change_enabled = p('lane_change_enabled', False)
        self.lane_pitch = p('lane_pitch', 0.448)
        self.start_lane = p('start_lane', 'right')
        self.autostart = p('autostart', True)
        self.speed = p('speed', 0.25)
        self.change_speed = p('change_speed', 0.20)
        self.lookahead = p('lookahead', 0.70)
        self.change_lookahead = p('change_lookahead', 0.70)
        self.max_w = p('max_angular', 1.5)
        self.ki_lateral = p('ki_lateral', 1.0)        # integral of the lane offset: cancels a steady steering bias
        self.max_k_integral = p('max_k_integral', 1.2)
        self.k_int = 0.0                               # learned curvature correction, 1/m
        self.obstacle_trigger = p('obstacle_trigger', 1.5)
        self.stop_distance = p('stop_distance', 0.35)
        self.change_cooldown = p('change_cooldown', 1.2)
        self.line_lost_stop = p('line_lost_stop', 1.0)
        self.view_far = p('view_far', 2.0)            # far edge of the detector's bird's-eye view (m)
        self.end_margin = p('end_margin', 0.30)       # a line ending this much before view_far = the tape ends
        self.stop_before_end = p('stop_before_end', 0.25)   # stop when the finish is this far ahead of base_footprint
        odom_topic = p('odom_topic', '/odom')
        self.max_manual_v = p('max_manual_speed', 0.6)
        self.add_on_set_parameters_callback(self.on_params)   # live tuning from the dashboard
        self.t_manual = 0.0
        self.fps, self.t_last = 0.0, None

        self.state = 'FOLLOW' if self.autostart else 'IDLE'
        self.lane = self.start_lane
        self.target_y = 0.0
        self.lost_since = None
        self.sonar = {'left': math.inf, 'center': math.inf, 'right': math.inf}
        self.odom = None                 # (x, y, yaw) from /odom
        self.lane_anchor = None          # last lane centre line seen, in the odom frame: (x, y, yaw)
        self.acquired = False            # False until the robot has found the lane it stands in (start, reset)
        self.align_start = math.radians(p('align_start_deg', 15.0))   # turned more than this against the lane:
        self.align_stop = math.radians(p('align_stop_deg', 5.0))      # turn on the spot until within this
        self.align_rate = p('align_rate', 0.8)                        # rad/s, max turn rate while aligning
        self.aligning = False
        self.dist = 0.0
        self.dist_at_change = -1e9
        self.n_changes = 0
        self.end_votes = 0
        self.finish = None               # finish line position in the odom frame (x, y), from the camera + odometry
        self.v = self.w = 0.0
        self.lateral_err = 0.0
        self.t_start = time.monotonic()

        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_target = self.create_publisher(PointStamped, '/lane_follower/target', 10)
        self.pub_state = self.create_publisher(String, '/lane_follower/state', 10)
        self.create_subscription(Float32MultiArray, '/lane/lines', self.on_lines, 10)
        for n in self.sonar:
            self.create_subscription(Range, f'/sonar/{n}/range', lambda m, n=n: self.on_sonar(n, m), 10)
        self.create_subscription(Odometry, odom_topic, self.on_odom, 20)
        self.create_subscription(String, '/lanex/command', self.on_command, 10)
        self.create_subscription(Twist, '/lanex/manual_cmd', self.on_manual, 10)
        self.create_timer(0.1, self.manual_watchdog)
        self.get_logger().info(f'{self.task}: lane follower ready, state {self.state}, lane {self.lane}, '
                               f'lane changes {"on" if self.lane_change_enabled else "off"}')

    # ---------------- inputs ----------------
    def on_params(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for prm in params:
            if hasattr(self, prm.name) and prm.name not in ('state', 'lane', 'task'):
                setattr(self, prm.name, prm.value)
        return SetParametersResult(successful=True)

    def on_manual(self, msg):
        if self.state != 'MANUAL':
            return
        self.t_manual = time.monotonic()
        self.send(float(np.clip(msg.linear.x, -self.max_manual_v, self.max_manual_v)),
                  float(np.clip(msg.angular.z, -3.0, 3.0)))

    def manual_watchdog(self):
        if self.state == 'MANUAL' and (self.v, self.w) != (0.0, 0.0) and time.monotonic() - self.t_manual > 0.4:
            self.send(0.0, 0.0)

    def on_sonar(self, name, msg):
        self.sonar[name] = msg.range if msg.range < msg.max_range - 1e-3 else math.inf

    def on_odom(self, msg):
        p = msg.pose.pose.position
        pose = (p.x, p.y, yaw_of(msg.pose.pose.orientation))
        if self.odom is not None:
            self.dist += math.hypot(pose[0] - self.odom[0], pose[1] - self.odom[1])
        self.odom = pose

    def on_command(self, msg):
        c = msg.data.strip().lower()
        if c == 'start' and self.state not in ('FOLLOW', 'CHANGE'):
            self.state, self.target_y, self.lost_since, self.finish, self.end_votes = 'FOLLOW', 0.0, None, None, 0
            self.acquired = self.aligning = False
        elif c == 'stop':
            self.state = 'STOPPED'
        elif c == 'manual':
            self.state = 'MANUAL'
        elif c == 'change':
            if self.state in ('FOLLOW', 'CHANGE') and self.lane_change_enabled:
                self.begin_change()
            return
        elif c == 'reset':
            self.state, self.lane, self.target_y, self.n_changes = 'IDLE', self.start_lane, 0.0, 0
            self.dist, self.dist_at_change, self.finish, self.end_votes = 0.0, -1e9, None, 0
            self.k_int, self.lane_anchor, self.acquired = 0.0, None, False
        self.send(0.0, 0.0)
        self.get_logger().info(f'command "{c}" -> {self.state}')

    def send(self, v, w):
        self.v, self.w = float(v), float(w)
        t = Twist()
        t.linear.x, t.angular.z = self.v, self.w
        self.pub_cmd.publish(t)

    # ---------------- helpers ----------------
    def obstacle_range(self):
        return min(self.sonar.values())

    def finish_ahead(self):
        """Distance of the finish line ahead of the robot, from the odometry pose (None if not seen yet)."""
        if self.finish is None or self.odom is None:
            return None
        x, y, yaw = self.odom
        return (self.finish[0] - x) * math.cos(yaw) + (self.finish[1] - y) * math.sin(yaw)

    def look_for_finish(self, lines, heading):
        """All tape lines end at the same distance, clearly before the far edge of the view: that is the finish."""
        if self.state != 'FOLLOW' or len(lines) < 2 or abs(heading) > 0.12 or self.odom is None:
            self.end_votes = 0
            return
        ends = [l.x_hi for l in lines if l.x_lo < 0.9]
        if len(ends) < 2 or max(ends) > self.view_far - self.end_margin or np.ptp(ends) > 0.15:
            self.end_votes = 0
            return
        self.end_votes += 1
        if self.end_votes >= 5:
            d = float(np.mean(ends))
            x, y, yaw = self.odom
            new = (x + d * math.cos(yaw), y + d * math.sin(yaw))
            if self.finish is None:
                self.get_logger().info(f'finish line seen {d:.2f} m ahead (odom x {new[0]:.2f})')
                self.finish = new
            else:   # refine as it gets closer (nearer = more accurate)
                self.finish = (0.5 * self.finish[0] + 0.5 * new[0], 0.5 * self.finish[1] + 0.5 * new[1])

    def begin_change(self):
        to_left = self.lane == 'right'
        self.lane = 'left' if to_left else 'right'
        self.target_y += self.lane_pitch if to_left else -self.lane_pitch
        self.state = 'CHANGE'
        self.dist_at_change = self.dist
        self.n_changes += 1
        self.get_logger().info(f'obstacle {self.obstacle_range():.2f} m ahead: lane change #{self.n_changes} '
                               f'-> {self.lane} lane (odom x {self.odom[0] if self.odom else 0:.2f})')

    def acquire_lane(self, lines, L, pitch, heading):
        """Start / after a reset: the lane the robot stands in is the one whose tapes are left and right of the
        robot itself (x = 0), not the one nearest the aim point: a robot put down at an angle looks across lanes.
        Returns (centre y at the lookahead, strength) or None."""
        at0 = sorted(((l.y_at(0.0), l) for l in lines), key=lambda t: t[0])
        left = [t for t in at0 if t[0] > 0]
        right = [t for t in at0 if t[0] <= 0]
        if left and right:
            yl, ll = left[0]
            yr, lr = right[-1]
            if abs((yl - yr) - pitch) < 0.15:
                return ((ll.y_at(L) + lr.y_at(L)) / 2, 2)
        # one tape only: the lane is on the side of the robot away from that tape
        if left and (not right or left[0][0] < -right[-1][0]):
            return (left[0][1].y_at(L) - pitch / 2, 1)
        if right:
            return (right[-1][1].y_at(L) + pitch / 2, 1)
        return None

    # ---------------- control loop: one step per camera frame ----------------
    def on_lines(self, msg):
        now = time.monotonic()
        dt = min(0.2, now - self.t_last) if self.t_last else 0.0
        if self.t_last:
            self.fps = 0.9 * self.fps + 0.1 / max(1e-3, now - self.t_last)
        self.t_last = now
        d = list(msg.data)
        lines = [SeenLine(*d[i:i + 5]) for i in range(0, len(d) - 4, 5)]
        driving = self.state in ('FOLLOW', 'CHANGE', 'BLOCKED')
        L = self.change_lookahead if self.state == 'CHANGE' else self.lookahead

        # the robot may be turned against the lane (e.g. put down at an angle): seen along the robot's y axis the tape
        # lines are then 1/cos(heading) further apart than the real pitch
        heading = math.atan(float(np.median([l.b for l in lines]))) if lines else 0.0
        pitch = self.lane_pitch / max(0.5, math.cos(heading))
        best = None
        if (not self.acquired or self.aligning) and driving and lines:
            # while turning on the spot the lane moves across the image: keep picking the lane the robot stands in
            best = self.acquire_lane(lines, L, pitch, heading)
            if best is not None and self.acquired:
                self.target_y = best[0]
            elif best is not None:
                self.acquired = True
                self.target_y = best[0]
                self.get_logger().info(f'lane found: robot turned {math.degrees(heading):+.1f} deg against it, '
                                       f'aim {best[0]:+.2f} m at {L:.1f} m ahead')
        # lane centre at the lookahead, nearest to where we expect our lane to be
        cands = lane_centres(lines, L, pitch)
        if cands and best is None:
            best = min(cands, key=lambda c: abs(c[0] - self.target_y) - 0.05 * c[1])
            if abs(best[0] - self.target_y) > self.lane_pitch * 0.45 and driving:
                best = None
        if best is not None:
            self.target_y = best[0] if self.state == 'CHANGE' else 0.6 * best[0] + 0.4 * self.target_y
            self.lost_since = None
        elif not driving:
            self.target_y = 0.0
        elif self.lost_since is None:
            self.lost_since = now
        # lateral offset of the lane centre at the robot (x = 0), for display
        near = lane_centres(lines, 0.0, pitch)
        if near:
            self.lateral_err = min(near, key=lambda c: abs(c[0] - (self.target_y - L * math.tan(heading))) - 0.05 * c[1])[0]
            if best is not None and self.state == 'FOLLOW' and self.odom:
                # remember the lane centre line in the odom frame, to keep following it for a moment when the tape
                # goes out of view (finish line, a gap): over a few dm the wheel odometry is accurate enough
                ox, oy, oth = self.odom
                self.lane_anchor = (ox - self.lateral_err * math.sin(oth), oy + self.lateral_err * math.cos(oth),
                                    oth + heading)
        if best is None and driving and self.state == 'FOLLOW' and self.lane_anchor and self.odom:
            ax, ay, ath = self.lane_anchor
            ox, oy, oth = self.odom
            c, s_ = math.cos(oth), math.sin(oth)
            dx, dy = c * (ax - ox) + s_ * (ay - oy), -s_ * (ax - ox) + c * (ay - oy)
            a = math.atan2(math.sin(ath - oth), math.cos(ath - oth))
            self.target_y = dy + (L - dx) * math.tan(a)      # remembered lane centre at the lookahead

        obstacle = self.obstacle_range()
        if self.state == 'FOLLOW':
            self.look_for_finish(lines, heading)
            if self.lane_change_enabled:
                if obstacle < self.obstacle_trigger and self.dist - self.dist_at_change > self.change_cooldown:
                    self.begin_change()
            elif obstacle < self.stop_distance:
                self.state = 'BLOCKED'
                self.get_logger().warn(f'obstacle {obstacle:.2f} m ahead and no lane change in {self.task}: waiting')
        elif self.state == 'BLOCKED' and obstacle > self.stop_distance + 0.1:
            self.state = 'FOLLOW'
        if self.state == 'CHANGE' and abs(self.target_y) < 0.04 and abs(heading) < 0.10:
            self.state = 'FOLLOW'
            self.get_logger().info(f'in the {self.lane} lane (odom x {self.odom[0] if self.odom else 0:.2f})')

        ahead = self.finish_ahead()
        if self.state in ('FOLLOW', 'CHANGE') and ahead is not None and ahead < self.stop_before_end:
            self.state = 'DONE'
            self.get_logger().info(f'finish reached: {self.dist:.2f} m driven (odom), {self.n_changes} lane changes')
        if (self.state in ('FOLLOW', 'CHANGE') and self.lost_since and now - self.lost_since > self.line_lost_stop
                and self.finish is None):
            self.state = 'DONE'
            self.get_logger().info(f'no tape in view: stop after {self.dist:.2f} m, {self.n_changes} lane changes')

        # corner case: robot turned far against the lane (put down at an angle). Driving forward would swing its front
        # corner over the tape, so first turn on the spot (about the rear axle, which is at the back of the body)
        if self.state == 'FOLLOW' and lines and not self.lost_since:
            if not self.aligning and abs(heading) > self.align_start:
                self.aligning = True
                self.get_logger().info(f'turned {math.degrees(heading):+.1f} deg against the lane: aligning on the spot')
            elif self.aligning and abs(heading) < self.align_stop:
                self.aligning = False
                self.get_logger().info('aligned with the lane: driving')
        elif self.state != 'FOLLOW':
            self.aligning = False

        v = w = 0.0
        if self.state == 'MANUAL':
            v, w = self.v, self.w              # sent by on_manual / manual_watchdog
        elif self.state in ('FOLLOW', 'CHANGE'):
            v = self.change_speed if self.state == 'CHANGE' else self.speed
            if self.lost_since:
                v *= 0.5
            if ahead is not None and ahead < 0.8:   # slow down for the finish
                v = max(0.08, v * ahead / 0.8)
            Ld2 = L * L + self.target_y * self.target_y          # pure pursuit to (L, target_y)
            # integral action (FOLLOW only, while the lane is seen): unequal motors or wheels make the robot curve
            # by itself; pure pursuit alone would then hold a constant offset. The integral learns that bias as a
            # curvature (1/m), because a motor/wheel mismatch bends the path by the same curvature at any speed.
            if self.state == 'FOLLOW' and not self.lost_since:
                self.k_int = float(np.clip(self.k_int + self.ki_lateral * self.target_y * dt,
                                           -self.max_k_integral, self.max_k_integral))
            w = float(np.clip(v * (2.0 * self.target_y / Ld2 + self.k_int), -self.max_w, self.max_w))
            if not self.acquired:
                v = w = 0.0                   # never move before the camera has found the lane (force stop if it never does)
            elif self.aligning:
                v = 0.0
                w = float(np.clip(1.5 * heading, -self.align_rate, self.align_rate))
                w = math.copysign(max(abs(w), 0.3), heading)      # stay above the motors' deadband
        if self.state != 'MANUAL':
            self.send(v, w)

        t = PointStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'base_footprint'
        t.point.x, t.point.y = float(L), float(self.target_y)
        self.pub_target.publish(t)
        st = {'task': self.task, 'state': self.state, 'lane': self.lane, 'lines': len(lines),
              'target_y': round(self.target_y, 3), 'lateral_err': round(self.lateral_err, 3),
              'heading_deg': round(math.degrees(heading), 1), 'v': round(v, 3), 'w': round(w, 3),
              'sonar': {k: (round(x, 3) if math.isfinite(x) else None) for k, x in self.sonar.items()},
              'odom': [round(c, 3) for c in self.odom] if self.odom else [0, 0, 0], 'dist': round(self.dist, 2),
              'finish_ahead': None if ahead is None else round(ahead, 2), 'changes': self.n_changes,
              'line_y': [round(l.y_at(L), 3) for l in lines], 'lookahead': L, 'fps': round(self.fps, 1),
              'k_int': round(self.k_int, 4), 'aligning': self.aligning}
        self.pub_state.publish(String(data=json.dumps(st)))


def main():
    rclpy.init()
    node = LaneFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.pub_cmd.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
