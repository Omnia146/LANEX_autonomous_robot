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
  HOME     drives the path of the last run back in reverse, to the start point (no sensor looks backwards)
  MANUAL   the user drives from the dashboard (W A S D); no command for 0.4 s -> stop
"""
import collections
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

from lane_keeper import LaneKeeper, PathHome, wrap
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
        self.change_angle = p('change_angle', 24.0)      # deg, how steep it crosses to the other lane
        self.max_w = p('max_angular', 1.5)
        self.max_wheel_v = p('max_wheel_v', 1.0)         # m/s the slower motor still reaches on the floor
        self.half_track = p('half_track', 0.11)          # m, half the distance between the wheels
        self.steer_strength = p('steer_strength', 1.0)   # >1: aim closer and steer harder back to the lane centre
        self.ki_lateral = p('ki_lateral', 1.0)        # integral of the lane offset: cancels a steady steering bias
        self.max_k_integral = p('max_k_integral', 1.2)
        self.k_int = 0.0                               # learned curvature correction, 1/m
        self.exposure_lag = p('exposure_lag', 0.05)    # s from the light on the sensor to the picture in the Pi
        self.keeper = LaneKeeper(p('cam_delay', 0.15), p('motor_delay', 0.12), p('lane_margin', 0.07))
        self.home_speed = p('home_speed', 0.30)          # m/s, in reverse
        self.home = PathHome(self.lane_pitch, p('home_motor_delay', 0.12))
        self.v_set, self.t_tick = 0.0, None            # speed for the fast steering loop (on_odom), 0 = not following
        self.obstacle_trigger = p('obstacle_trigger', 1.5)
        self.stop_distance = p('stop_distance', 0.35)
        self.obstacle_sensor = p('obstacle_sensor', 'tof')      # tof | camera (ZED depth) | both (the nearer one)
        self.near = 0.0                                  # 0..1, how close the obstacle was when the lane change began
        self.t_seen = -1e9                               # last time a single reading showed an obstacle in range
        self.block_at = 0.0                              # m, distance that made it wait
        self.change_cooldown = p('change_cooldown', 1.2)
        self.line_lost_stop = p('line_lost_stop', 1.0)
        self.view_far = p('view_far', 2.0)            # far edge of the detector's bird's-eye view (m)
        self.end_margin = p('end_margin', 0.30)       # a line ending this much before view_far = the tape ends
        self.stop_before_end = p('stop_before_end', 0.25)   # stop when the finish is this far ahead of base_footprint
        self.no_change_after = p('no_change_after', 0.0)     # m from the start: no new lane change after it; 0 = no limit
        self.blind_max = p('blind_max', 0.08)            # m it may drive without seeing lane lines, after finish_from (slider on the page)
        self.finish_from = p('finish_from', 7.5)         # m driven before it looks for the end line
        self.target_distance = p('target_distance', 0.0)     # m from the start, stop there; 0 = drive to the finish line
        odom_topic = p('odom_topic', '/odom')
        self.max_manual_v = p('max_manual_speed', 0.6)
        self.add_on_set_parameters_callback(self.on_params)   # live tuning from the dashboard
        self.t_manual = 0.0
        self.fps, self.t_last = 0.0, None

        self.state = 'FOLLOW' if self.autostart else 'IDLE'
        self.lane = self.start_lane
        self.target_y = 0.0
        self.lost_since = None
        self.sonar_last = {}
        self.sonar = {'left': math.inf, 'center': math.inf, 'right': math.inf, 'camera': math.inf}
        self.odom = None                 # (x, y, yaw) from /odom
        self.lane_anchor = None          # last lane centre line seen, in the odom frame: (x, y, yaw)
        self.dist = 0.0
        self.dist_at_change = -1e9
        self.n_changes = 0
        self.end_votes = 0
        self.beyond = 0                  # pictures in a row that show tape beyond the finish
        self.why = ''                    # why the robot stopped, for the page
        self.finish = None               # finish line position in the odom frame (x, y), from the camera + odometry
        self.v = self.w = 0.0
        self.lateral_err = 0.0
        self.t_start = time.monotonic()

        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_target = self.create_publisher(PointStamped, '/lane_follower/target', 10)
        self.pub_state = self.create_publisher(String, '/lane_follower/state', 10)
        self.create_subscription(Float32MultiArray, '/lane/lines', self.on_lines, 10)
        for n in self.sonar:
            topic = '/camera/obstacle/range' if n == 'camera' else f'/sonar/{n}/range'
            self.create_subscription(Range, topic, lambda m, n=n: self.on_sonar(n, m), 10)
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
                if prm.name == 'obstacle_sensor':
                    self.sonar_last.clear()
                    self.sonar = dict.fromkeys(self.sonar, math.inf)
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
        r = self.sonar_last.setdefault(name, collections.deque(maxlen=3))
        r.append(msg.range if msg.range < msg.max_range - 1e-3 else math.inf)
        self.sonar[name] = sorted(r)[len(r) // 2]           # middle one of three: a single wrong echo does nothing
        if name not in self.used():
            return
        if r[-1] < self.start_distance():
            self.t_seen = time.monotonic()                  # but it already brakes, until the next readings confirm it
        # confirmed: turn at once, without waiting for the next picture
        if (self.state == 'FOLLOW' and self.v_set > 0.0 and self.stop_distance <= self.obstacle_range() < self.start_distance()):
            self.begin_change()

    def changes_over(self):
        return 0.0 < self.no_change_after <= self.dist

    def start_distance(self):
        """Obstacles closer than this (the slider on the page) start a lane change."""
        if not self.lane_change_enabled or self.obstacle_trigger <= 0.0 or self.changes_over() or self.dist - self.dist_at_change <= self.change_cooldown:
            return 0.0
        return self.obstacle_trigger

    def change_plan(self):
        """(speed, angle, near) of the running lane change: slower and steeper the closer the obstacle was"""
        v = min(self.speed, self.change_speed)
        slow, steep = min(v, 0.18), max(self.change_angle, 42.0)
        n = self.near * min(1.0, max(0.0, (abs(self.keeper.e) - 0.08) / 0.12))       # past the obstacle: normal again
        return v + (slow - v) * n, math.radians(self.change_angle + (steep - self.change_angle) * n), n

    def on_odom(self, msg):
        p = msg.pose.pose.position
        pose = (p.x, p.y, yaw_of(msg.pose.pose.orientation))
        if self.odom is not None:
            step = math.hypot(pose[0] - self.odom[0], pose[1] - self.odom[1])
            self.dist += step
            if step > 0.5:                              # the odometry started again
                self.home.clear()
        self.odom = pose
        now = time.monotonic()
        self.keeper.odom(now, *pose, msg.twist.twist.linear.x, msg.twist.twist.angular.z)
        if self.state in ('FOLLOW', 'CHANGE') and now - (self.t_tick or 0.0) > 0.012:
            self.keep_lane(now)
        if self.state in ('FOLLOW', 'CHANGE', 'BLOCKED', 'STOPPED', 'DONE'):          # also while it rolls to a stop
            seen = self.state in ('FOLLOW', 'CHANGE') and self.keeper.lane is not None and self.lost_since is None
            self.home.add(pose, self.keeper.relative(pose) if seen else None)
        elif self.state == 'HOME' and now - (self.t_tick or 0.0) > 0.012:
            self.drive_home(now, pose, msg.twist.twist.angular.z)

    def drive_home(self, now, pose, w):
        dt = min(0.1, now - self.t_tick) if self.t_tick else 0.0
        self.t_tick = now
        if self.t_last is None or now - self.t_last > 0.4:           # no pictures: stand still
            self.send(0.0, 0.0)
            return
        out = self.home.steer(pose, w, min(self.speed, self.home_speed), dt)
        if out is not None and now - getattr(self, 't_trace', 0.0) > 0.5:                # for finding out later why it left the path
            self.t_trace, h = now, self.home
            print(
                f'home trace: {h.left():.2f} m left, {h.lat * 100:+.0f} cm beside, heading {math.degrees(wrap(h.corrected(pose)[2] - h.pts[h.i][2])):+.0f}, '
                f'fix {h.fix[0]:+.3f} {h.fix[1]:+.3f} {h.fix[2]:+.3f}, asked {out[1]:+.2f} turned {w:+.2f} pull {h.pull:+.2f}', flush=True)
        if out is None:
            self.state, self.why = 'DONE', 'Home: back at the start point.'
        elif abs(self.home.lat) > self.home.FAR:
            self.state, self.why = 'STOPPED', ''
            self.get_logger().warn('Home stopped: the car is too far from its path')
        if self.state != 'HOME':
            self.home.end()
            self.send(0.0, 0.0)
            self.get_logger().info(f'home: {self.state}, {self.home.left():.2f} m from the start')
            return
        self.send(*self.limit(*out))

    def keep_lane(self, now):
        """Fast steering loop between the pictures (50 per second, from the wheel odometry)."""
        dt = min(0.1, now - self.t_tick) if self.t_tick else 0.0
        self.t_tick = now
        if self.t_last is None or now - self.t_last > 0.4 or self.v_set <= 0.0:      # no pictures: stand still
            self.send(0.0, 0.0)
            return
        ki = 0.0 if self.lost_since else self.ki_lateral
        if self.state == 'CHANGE':
            v, angle, near = self.change_plan()
            out = self.keeper.steer(min(v, self.v_set), self.steer_strength, ki, dt, angle, near)
        else:
            v = min(self.v_set, 0.18) if now - self.t_seen < 0.25 and self.start_distance() else self.v_set
            out = self.keeper.steer(v, self.steer_strength, ki, dt)
        self.send(*self.limit(*out))
        self.k_int = self.keeper.bias

    def limit(self, v, w):
        w = float(np.clip(w, -self.max_w, self.max_w))
        # a motor at full power cannot steer: slow down on the same curve until the faster wheel has power left
        fast = abs(v) + abs(w) * self.half_track
        return (v, w) if fast <= self.max_wheel_v else (v * self.max_wheel_v / fast, w * self.max_wheel_v / fast)

    def on_command(self, msg):
        c = msg.data.strip().lower()
        if self.state == 'HOME' and c in ('stop', 'manual', 'reset'):
            self.home.end()
        if c == 'start' and self.state not in ('FOLLOW', 'CHANGE'):
            self.state, self.target_y, self.lost_since, self.finish, self.end_votes = 'FOLLOW', 0.0, None, None, 0
            self.v_set, self.why, self.beyond = 0.0, '', 0
            self.keeper.reset()
            self.home.clear()
        elif c == 'home':
            if self.state in ('FOLLOW', 'CHANGE', 'BLOCKED', 'MANUAL', 'HOME') or self.odom is None:
                return
            if self.home.begin(self.odom):
                self.state, self.why, self.v_set, self.finish = 'HOME', '', 0.0, None
            else:
                self.get_logger().warn('Home is not possible: the car does not stand on the path of its last run')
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
            self.k_int, self.lane_anchor = 0.0, None
            self.keeper.reset()
        self.send(0.0, 0.0)
        self.get_logger().info(f'command "{c}" -> {self.state}')

    def send(self, v, w):
        self.v, self.w = float(v), float(w)
        t = Twist()
        t.linear.x, t.angular.z = self.v, self.w
        self.pub_cmd.publish(t)

    # ---------------- helpers ----------------
    def used(self):
        """the distance sensors chosen on the page"""
        return {'camera': ('camera',), 'both': ('left', 'center', 'right', 'camera')}.get(self.obstacle_sensor, ('left', 'center', 'right'))

    def obstacle_range(self):
        return min(self.sonar[n] for n in self.used())

    def finish_ahead(self):
        """Distance of the finish line ahead of the robot, from the odometry pose (None if not seen yet)."""
        if self.finish is None or self.odom is None:
            return None
        x, y, yaw = self.odom
        return (self.finish[0] - x) * math.cos(yaw) + (self.finish[1] - y) * math.sin(yaw)

    def look_for_finish(self, lines, heading):
        """Both lines of the lane end at the same distance, clearly before the far edge of the view: that is the finish."""
        if self.state != 'FOLLOW' or self.dist < self.finish_from or len(lines) < 2 or abs(heading) > 0.12 or self.odom is None:
            self.end_votes = 0
            return
        # the two lines left and right of the lane the robot drives in
        side = lambda l: l.y_at(l.x_lo) - self.lateral_err - math.tan(heading) * l.x_lo
        ends = []
        for y in (self.lane_pitch / 2, -self.lane_pitch / 2):
            near = [l for l in lines if l.x_lo < 0.9 and abs(side(l) - y) < 0.12]
            if near:
                ends.append(max(l.x_hi for l in near))
        # a gap or a reflection can look like the end of the tape: two lines seen well past it = it was not the finish
        ahead = self.finish_ahead()
        self.beyond = self.beyond + 1 if ahead is not None and sum(e > ahead + 0.4 for e in ends) >= 2 else 0
        if self.beyond >= 4:
            self.get_logger().info(f'not the finish: the tape goes on {max(ends) - ahead:.1f} m further')
            self.finish, self.end_votes, self.beyond = None, 0, 0
            return
        if len(ends) < 2 or max(ends) > self.view_far - self.end_margin or np.ptp(ends) > 0.15:
            self.end_votes = 0
            return
        self.end_votes += 1
        if self.end_votes >= 8:
            d = float(np.mean(ends))
            x, y, yaw = self.odom
            new = (x + d * math.cos(yaw), y + d * math.sin(yaw))
            if self.finish is None:
                self.get_logger().info(f'finish line seen {d:.2f} m ahead (odom x {new[0]:.2f})')
                self.finish = new
            else:   # refine as it gets closer (nearer = more accurate)
                self.finish = (0.5 * self.finish[0] + 0.5 * new[0], 0.5 * self.finish[1] + 0.5 * new[1])

    def begin_change(self):
        if self.keeper.lane is None:               # no lane seen yet
            return
        to_left = self.lane == 'right'
        self.lane = 'left' if to_left else 'right'
        side = self.lane_pitch if to_left else -self.lane_pitch
        self.target_y += side
        self.keeper.shift(side)
        self.state = 'CHANGE'
        room = self.obstacle_range()
        self.near = min(1.0, max(0.0, (1.1 - room) / 0.5))       # from 1.1 m gently to 0.6 m and closer: as hard as it can
        self.dist_at_change = self.dist
        self.n_changes += 1
        self.get_logger().info(f'obstacle {self.obstacle_range():.2f} m ahead: lane change #{self.n_changes} '
                               f'-> {self.lane} lane (odom x {self.odom[0] if self.odom else 0:.2f})')

    # ---------------- control loop: one step per camera frame ----------------
    def on_lines(self, msg):
        now = time.monotonic()
        dt = min(0.2, now - self.t_last) if self.t_last else 0.0
        if self.t_last:
            self.dt_avg = 0.95 * getattr(self, 'dt_avg', 0.1) + 0.05 * (now - self.t_last)
            self.fps = 1.0 / max(1e-3, self.dt_avg)
        self.t_last = now
        if msg.layout.data_offset:          # the real age of this picture, ms
            self.keeper.cam_delay = 0.9 * self.keeper.cam_delay + 0.1 * (self.exposure_lag + msg.layout.data_offset * 1e-3)
        d = list(msg.data)
        lines = [SeenLine(*d[i:i + 5]) for i in range(0, len(d) - 4, 5)]
        driving = self.state in ('FOLLOW', 'CHANGE', 'BLOCKED')
        L = self.lookahead
        moving = self.state in ('FOLLOW', 'CHANGE')

        # lane centre at the lookahead, nearest to where we expect our lane to be
        best = None
        cands = lane_centres(lines, L, self.lane_pitch)
        if moving:
            y = self.keeper.expected(now, L)
            if y is None and lines:        # first picture: the lane the robot stands in, not the one it points at
                y = L * float(np.median([l.b for l in lines]))
            self.target_y = self.target_y if y is None else y
        if cands:
            best = min(cands, key=lambda c: abs(c[0] - self.target_y) - 0.05 * c[1])
            if abs(best[0] - self.target_y) > self.lane_pitch * 0.45 and driving:
                best = None
        if best is not None:
            self.target_y = 0.8 * best[0] + 0.2 * self.target_y
            self.lost_since = None
        elif not driving:
            self.target_y = 0.0
        elif self.lost_since is None:
            self.lost_since = now
        heading = math.atan(float(np.median([l.b for l in lines]))) if lines else 0.0
        if best is not None and moving:
            self.keeper.see(now, L, best[0], heading, 0.5 if best[1] > 1 else 0.25)      # both lines seen / only one
        # lateral offset of the lane centre at the robot (x = 0), for display
        near = lane_centres(lines, 0.0, self.lane_pitch)
        if self.state == 'HOME' and cands and self.keeper.poses:
            y, n = max(cands, key=lambda c: (c[1], -abs(c[0])))
            self.home.see(self.keeper.pose_at(now - self.keeper.cam_delay), -(y - L * math.tan(heading)) * math.cos(heading), -heading,
                          0.15 if n > 1 else 0.06)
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
                if self.stop_distance <= obstacle < self.start_distance():
                    self.begin_change()
            late = self.lane_change_enabled and not self.changes_over() and self.obstacle_trigger > 0.0 and self.dist - self.dist_at_change > self.change_cooldown
            limit = self.stop_distance
            if self.state == 'FOLLOW' and obstacle < limit:
                self.state, self.block_at = 'BLOCKED', limit
                self.why = (f'Obstacle {obstacle * 100:.0f} cm ahead, closer than {limit * 100:.0f} cm. ' + ('That is too close to drive around it. Move the robot back or '
                            'take the obstacle away.' if late else (f'No lane changes after {self.no_change_after:.1f} m. ' if self.lane_change_enabled and self.changes_over() else '') + 'The robot goes on by itself when it is gone.'))
                self.get_logger().warn(f'obstacle {obstacle:.2f} m ahead: waiting')
        elif self.state == 'CHANGE' and obstacle < self.stop_distance:
            self.state, self.block_at = 'BLOCKED', self.stop_distance
            self.why = (f'Obstacle {obstacle * 100:.0f} cm ahead in the middle of the lane change, closer than the limit of {self.stop_distance * 100:.0f} cm. '
                        'Start avoiding earlier or avoid slower.')
        elif self.state == 'BLOCKED' and obstacle > self.block_at + 0.1:
            self.state = 'FOLLOW'
        if self.state == 'CHANGE' and abs(self.keeper.e) < 0.06 and abs(self.keeper.psi) < 0.15 and self.dist - self.dist_at_change > 0.3:
            self.state, self.dist_at_change = 'FOLLOW', self.dist       # the pause before the next change starts now
            self.get_logger().info(f'in the {self.lane} lane (odom x {self.odom[0] if self.odom else 0:.2f})')

        ahead = self.finish_ahead()
        # after finish_from the end line is only drawn. The robot stops when it drove blind_max without seeing any lane line
        if self.lost_since is None or not hasattr(self, 'lost_at'):
            self.lost_at = self.dist
        near_end = self.dist >= self.finish_from
        blind = self.dist - self.lost_at
        blind_max = max(self.blind_max, 0.5) if self.state == 'CHANGE' else self.blind_max        # crossing steeply it sees them late
        if self.state in ('FOLLOW', 'CHANGE') and ahead is not None and ahead < self.stop_before_end and not near_end:
            self.state = 'DONE'
            self.why = (f'Finish: the camera saw both lane lines end {max(0.0, ahead) * 100:.0f} cm ahead of the wheels. '
                        'If the tape goes on there, it was not seen well.')
            self.get_logger().info(f'finish reached: {self.dist:.2f} m driven (odom), {self.n_changes} lane changes')
        left = self.target_distance - self.dist if self.target_distance > 0.0 else None
        if self.state in ('FOLLOW', 'CHANGE') and left is not None and left < 0.02:
            self.state = 'DONE'
            self.why = f'Target distance of {self.target_distance:.1f} m reached.'
            self.get_logger().info(f'target reached: {self.dist:.2f} m driven, target {self.target_distance:.1f} m')
        if (self.state in ('FOLLOW', 'CHANGE') and self.lost_since and now - self.lost_since > self.line_lost_stop * (3.0 if self.state == 'CHANGE' else 1.0)
                and self.finish is None and not near_end) or (self.state in ('FOLLOW', 'CHANGE') and near_end and blind > blind_max and self.lost_since and now - self.lost_since > 0.1):
            self.state = 'DONE'
            self.why = (f'No lane lines: the car drove {blind * 100:.0f} cm without seeing any. The limit is {blind_max * 100:.0f} cm.' if near_end else
                        f'Lane lost: the camera saw no lines of this lane for {self.line_lost_stop:.0f} second.')
            self.get_logger().info(f'no tape in view: stop after {self.dist:.2f} m, {self.n_changes} lane changes')

        v = w = 0.0
        if self.state == 'MANUAL':
            v, w = self.v, self.w              # sent by on_manual / manual_watchdog
        elif self.state in ('FOLLOW', 'CHANGE'):
            v = self.change_plan()[0] if self.state == 'CHANGE' else self.speed
            if self.lost_since and self.state != 'CHANGE':       # crossing steeply, the lines leave the view for a moment
                v *= 0.5
            if ahead is not None and ahead < 0.8 and not near_end:   # slow down for the finish
                v = max(0.08, v * ahead / 0.8)
            if self.state == 'FOLLOW' and self.lane_change_enabled and self.stop_distance > 0.0 and self.changes_over():
                v = min(v, max(0.10, 1.3 * (obstacle - self.stop_distance)))      # it will not drive around it: brake smoothly
            if left is not None:                    # brake smoothly to stop at the target distance
                v = min(v, max(0.08, 1.1 * left))
        self.v_set = 0.0
        if self.state in ('FOLLOW', 'CHANGE'):
            self.v_set = v                     # keep_lane() steers
            v, w = self.v, self.w
        elif self.state == 'HOME':
            v, w = self.v, self.w              # drive_home() steers
        elif self.state != 'MANUAL':
            self.send(v, w)

        # the picture and the page need no more than 15 states per second; every state change is sent at once
        if self.state == getattr(self, 'sent_state', None) and now - getattr(self, 't_sent', 0.0) < 0.06:
            return
        self.sent_state, self.t_sent = self.state, now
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
              'line_y': [round(l.y_at(L), 3) for l in lines], 'lookahead': self.lookahead, 'edge': round(self.keeper.edge, 2), 'fps': round(self.fps, 1), 'delay_ms': round(self.keeper.cam_delay * 1000),
              'k_int': round(self.k_int, 4),
              # settings in use, shown and changed by the control page
              'lane_change': bool(self.lane_change_enabled), 'stop_distance': self.stop_distance,
              'obstacle_trigger': self.obstacle_trigger, 'obstacle_sensor': self.obstacle_sensor, 'change_speed': self.change_speed, 'change_angle': self.change_angle, 'speed': self.speed, 'lane_pitch': round(self.lane_pitch, 3), 'start_lane': self.start_lane,
              'home': round(self.home.left() if self.state == 'HOME' else self.home.pts[-1][3] if self.home.pts else 0.0, 2),
              'why': self.why, 'target_distance': self.target_distance, 'no_change_after': self.no_change_after, 'blind_max': self.blind_max, 'ki_lateral': self.ki_lateral, 'steer_strength': self.steer_strength}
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
