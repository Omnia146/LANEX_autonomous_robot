# Output of the lane detector (base_link frame, X forward, Y left).
# Published at the camera frame rate (~15-30 Hz) on /perception/lane.
std_msgs/Header header

bool valid                 # false when no lane line was found this frame
float32 confidence         # 0..1, fraction of expected line points found

uint8 LANE_UNKNOWN = 0
uint8 LANE_RIGHT = 1
uint8 LANE_LEFT = 2
uint8 current_lane         # lane the robot is in (LANE_*)

float32 lookahead_m        # X distance at which the offsets below are measured [m]
float32 center_offset_m    # lateral offset of the current lane centre [m], +Y = centre is left of robot
float32 left_lane_offset_m   # lateral offset of the LEFT lane centre [m] (NaN if unknown)
float32 right_lane_offset_m  # lateral offset of the RIGHT lane centre [m] (NaN if unknown)
float32 heading_error_rad  # angle of the lane direction relative to robot X [rad], + = lane turns left
float32 lane_width_m       # measured lane width [m]
