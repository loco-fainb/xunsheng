# Observation available to the estimator. It intentionally contains no
# source truth or reflection/direct-path label.
std_msgs/Header header
uint32 observation_id
bool detected
xunsheng_interfaces/AcousticPeak[] peaks
float32 quality
float32 listen_duration_s
float32 robot_linear_speed_mps
float32 robot_angular_speed_rps
