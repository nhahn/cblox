# Map unique ID
int16 id
bool is_submap

# Interval in which the map was active
builtin_interfaces/Time start_time
builtin_interfaces/Time end_time

# Current estimate of the pose of the map's base frame
cblox_msgs/MapPoseEstimate pose_estimate
