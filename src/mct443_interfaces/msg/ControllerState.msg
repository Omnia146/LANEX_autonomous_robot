# Motion controller status, 10 Hz on /control/state (for dashboards and logging).
std_msgs/Header header

string mode                # IDLE | FOLLOW | CHANGE_LEFT | CHANGE_RIGHT | STOP_OBSTACLE | NO_LANE | MANUAL
uint8 current_lane         # LaneState.LANE_*
uint8 target_lane          # LaneState.LANE_*
uint32 lane_changes        # lane changes since start
float32 cmd_linear_mps     # commanded forward speed [m/s]
float32 cmd_angular_radps  # commanded yaw rate [rad/s]
