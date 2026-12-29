# One detector result per cloud. Pose fields are valid only while confirmed is true.
std_msgs/Header header     # cloud time, world frame
string status
bool confirmed
bool inconsistent          # camera and lidar disagree
bool corridor_clear        # no other supported wire within corridor_radius
geometry_msgs/Point foot   # wire point nearest the robot top
float64 yaw                # wire direction, modulo pi
float64 gap
float64 lateral
float32 core_ms
