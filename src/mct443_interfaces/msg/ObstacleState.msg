# Output of the obstacle detector (fused sonars + optional depth camera).
# Published at 20 Hz on /perception/obstacles.
std_msgs/Header header

bool blocked_ahead         # obstacle in the robot's path closer than the detector's warn distance
float32 ahead_distance_m   # distance to nearest obstacle straight ahead [m] (inf if none)
float32 left_distance_m    # nearest obstacle in the left sonar cone [m] (inf if none)
float32 right_distance_m   # nearest obstacle in the right sonar cone [m] (inf if none)
bool left_clear            # left side free for a lane change
bool right_clear           # right side free for a lane change
string source              # "sonar", "depth" or "sonar+depth"
