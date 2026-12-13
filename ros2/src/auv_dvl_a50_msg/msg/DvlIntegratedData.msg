# Combined DVL velocity and position_local data
std_msgs/Header header # ROS reception time

# Velocity data from DVL.msg
geometry_msgs/Vector3 velocity     # vx, vy, vz [m/s]
uint32 time_ms                   # DVL "time" field in ms for computing dt
float32 fom                      # Figure of Merit
bool velocity_valid              # DVL velocity validity flag
float64 altitude                 # For reference only

# Attitude from DVLPose.msg, converted to radians
float64 roll_rad
float64 pitch_rad
float64 yaw_rad

# Position for reference only
float64 x
float64 y
float64 z
