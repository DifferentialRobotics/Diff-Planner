std_msgs/Header header
string phase               # idle search align ascend hover retreat done
string reason              # why the last approach ended or is retreating
bool active                # setpoints are being published
bool limited               # the final gap or fence limiter altered this setpoint
float64 gap
float64 lateral
float64 yaw_error
