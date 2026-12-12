"""Motion controller: lane following (pure pursuit) + obstacle lane change.

State machine
  IDLE ──start──▶ FOLLOW ──obstacle ahead & other lane clear──▶ CHANGE_LEFT/RIGHT ──in target lane──▶ FOLLOW
  FOLLOW ──obstacle closer than stop_distance, no lane free──▶ STOP_OBSTACLE ──path clear──▶ FOLLOW
  FOLLOW (not in preferred lane, travelled return_after_m, side clear) ──▶ CHANGE back
  any ──lane lost > lane_timeout──▶ NO_LANE (stop) ──lane found──▶ FOLLOW
  any ──manual──▶ MANUAL (forwards /cmd_vel_teleop)

Sub:  /perception/lane       mct443_interfaces/LaneState
      /perception/obstacles  mct443_interfaces/ObstacleState
      /odometry/filtered     nav_msgs/Odometry   (distance travelled, for lane return)
      /cmd_vel_teleop        geometry_msgs/Twist (MANUAL mode only)
Pub:  /cmd_vel               geometry_msgs/Twist [m/s, rad/s]   20 Hz
      /control/state         mct443_interfaces/ControllerState  10 Hz
Srv:  /control/start, /control/stop, /control/manual   std_srvs/Trigger
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from mct443_interfaces.msg import ControllerState, LaneState, ObstacleState
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_srvs.srv import Trigger

L_RIGHT, L_LEFT = LaneState.LANE_RIGHT, LaneState.LANE_LEFT


class LaneController(Node):
    def __init__(self):
        super().__init__('lane_controller')
        p = self.declare_parameter
        p('autostart', False)
        p('rate', 20.0)
        p('cruise_speed', 0.35)          # [m/s]
        p('change_speed', 0.25)          # [m/s] during lane change
        p('max_angular', 2.0)            # [rad/s]
        p('lookahead', 0.60)             # [m] pure-pursuit lookahead (same as detector)
        p('heading_gain', 0.4)           # extra yaw-rate per rad of lane heading error, x v
        p('change_lookahead', 1.1)       # [m] longer lookahead = smoother lane change
        p('change_heading_gain', 1.2)
        p('max_rel_heading', 0.45)       # [rad] never turn further than this away from the lane
        p('curve_slowdown', 0.5)         # v *= 1/(1 + k*|curvature|)
        p('change_distance', 1.20)       # [m] start lane change when obstacle closer
        p('stop_distance', 0.35)         # [m] stop if nothing else possible
        p('preferred_lane', 'right')     # 'right' | 'left' | 'none'
        p('return_after_m', 1.2)         # [m] after a change before returning
        p('lane_done_tolerance', 0.08)   # [m] |offset| to call a change complete
        p('lane_timeout', 0.6)           # [s]
        p('teleop_timeout', 0.5)         # [s]
        self.g = lambda n: self.get_parameter(n).value

        self.mode = 'FOLLOW' if self.g('autostart') else 'IDLE'
        self.lane = None
        self.lane_t = -1.0
        self.obs = None
        self.target = None
        self.changes = 0
        self.dist = 0.0
        self.dist_at_change = 0.0
        self.last_xy = None
        self.teleop = Twist()
        self.teleop_t = -1.0
        self.cmd = Twist()

        self.create_subscription(LaneState, '/perception/lane', self.on_lane, 10)
        self.create_subscription(ObstacleState, '/perception/obstacles', lambda m: setattr(self, 'obs', m), 10)
        self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 10)
        self.create_subscription(Twist, '/cmd_vel_teleop', self.on_teleop, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.state_pub = self.create_publisher(ControllerState, '/control/state', 10)
        self.create_service(Trigger, '/control/start', self.srv_start)
        self.create_service(Trigger, '/control/stop', self.srv_stop)
        self.create_service(Trigger, '/control/manual', self.srv_manual)
        self.create_timer(1.0 / self.g('rate'), self.tick)
        self.create_timer(0.1, self.publish_state)

    # ---------------------------------------------------------------- inputs
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_lane(self, m: LaneState):
        self.lane = m
        if m.valid:
            self.lane_t = self.now()

    def on_odom(self, m: Odometry):
        xy = (m.pose.pose.position.x, m.pose.pose.position.y)
        if self.last_xy is not None:
            self.dist += math.hypot(xy[0] - self.last_xy[0], xy[1] - self.last_xy[1])
        self.last_xy = xy

    def on_teleop(self, m: Twist):
        self.teleop, self.teleop_t = m, self.now()

    def set_mode(self, mode):
        if mode != self.mode:
            self.get_logger().info(f'{self.mode} -> {mode}')
            self.mode = mode

    def srv_start(self, _req, res):
        self.target = None
        self.set_mode('FOLLOW')
        res.success, res.message = True, 'autonomous driving started'
        return res

    def srv_stop(self, _req, res):
        self.set_mode('IDLE')
        res.success, res.message = True, 'stopped'
        return res

    def srv_manual(self, _req, res):
        self.set_mode('MANUAL')
        res.success, res.message = True, 'manual: publish geometry_msgs/Twist on /cmd_vel_teleop'
        return res

    # ---------------------------------------------------------------- logic
    def lane_offset(self, lane_id):
        ln = self.lane
        off = ln.right_lane_offset_m if lane_id == L_RIGHT else ln.left_lane_offset_m
        return ln.center_offset_m if math.isnan(off) else off

    def tick(self):
        v = w = 0.0
        if self.mode == 'MANUAL':
            if self.now() - self.teleop_t < self.g('teleop_timeout'):
                v, w = self.teleop.linear.x, self.teleop.angular.z
        elif self.mode != 'IDLE':
            v, w = self.autonomous()
        self.cmd = Twist()
        self.cmd.linear.x = float(v)
        self.cmd.angular.z = float(max(-self.g('max_angular'), min(self.g('max_angular'), w)))
        self.cmd_pub.publish(self.cmd)

    def autonomous(self):
        lane, obs = self.lane, self.obs
        if lane is None or self.now() - self.lane_t > self.g('lane_timeout'):
            self.set_mode('NO_LANE')
            return 0.0, 0.0
        if self.mode == 'NO_LANE':
            self.set_mode('FOLLOW')
        cur = lane.current_lane
        if self.target is None and cur in (L_RIGHT, L_LEFT):
            self.target = cur
        other = {L_RIGHT: L_LEFT, L_LEFT: L_RIGHT}.get(self.target)
        ahead = obs.ahead_distance_m if obs else math.inf

        # --- lane change decisions
        if self.mode in ('FOLLOW', 'STOP_OBSTACLE') and other is not None:
            other_clear = obs is None or (obs.left_clear if other == L_LEFT else obs.right_clear)
            pref = {'right': L_RIGHT, 'left': L_LEFT}.get(self.g('preferred_lane'))
            if ahead < self.g('change_distance') and other_clear:
                self.start_change(other)
            elif (pref is not None and self.target != pref and pref == other and other_clear
                  and ahead > self.g('change_distance')
                  and abs(lane.heading_error_rad) < 0.15        # not in a curve
                  and self.dist - self.dist_at_change > self.g('return_after_m')):
                self.start_change(other)
            elif ahead < self.g('stop_distance'):
                self.set_mode('STOP_OBSTACLE')
            elif self.mode == 'STOP_OBSTACLE':
                self.set_mode('FOLLOW')
        if self.mode.startswith('CHANGE') and cur == self.target \
                and abs(lane.center_offset_m) < self.g('lane_done_tolerance'):
            self.dist_at_change = self.dist
            self.set_mode('FOLLOW')

        if self.mode == 'STOP_OBSTACLE':
            return 0.0, 0.0

        # --- pure pursuit towards the target lane centre at the lookahead
        y = self.lane_offset(self.target) if self.target else lane.center_offset_m
        changing = self.mode.startswith('CHANGE')
        L = self.g('change_lookahead') if changing else self.g('lookahead')
        k = 2.0 * y / (L * L + y * y)
        v = self.g('change_speed') if changing else self.g('cruise_speed')
        v /= (1.0 + self.g('curve_slowdown') * abs(k))
        if ahead < self.g('change_distance') and not changing:
            v *= max(0.3, (ahead - self.g('stop_distance')) / self.g('change_distance'))
        kh = self.g('change_heading_gain') if changing else self.g('heading_gain')
        hd = lane.heading_error_rad
        w = v * k + v * kh * hd
        mh = self.g('max_rel_heading')
        if abs(hd) > mh:                     # pointing too far off the lane direction:
            if w * hd < 0:                   # ...do not turn further away
                w = 0.0
            w += 2.0 * v * (hd - math.copysign(mh, hd))
        return v, w

    def start_change(self, lane_id):
        self.target = lane_id
        self.changes += 1
        self.set_mode('CHANGE_LEFT' if lane_id == L_LEFT else 'CHANGE_RIGHT')

    def publish_state(self):
        s = ControllerState()
        s.header.stamp = self.get_clock().now().to_msg()
        s.mode = self.mode
        s.current_lane = self.lane.current_lane if self.lane else 0
        s.target_lane = self.target or 0
        s.lane_changes = self.changes
        s.cmd_linear_mps = self.cmd.linear.x
        s.cmd_angular_radps = self.cmd.angular.z
        self.state_pub.publish(s)


def main():
    rclpy.init()
    node = LaneController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()
