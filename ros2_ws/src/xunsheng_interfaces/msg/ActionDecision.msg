uint8 LISTEN=0
uint8 WAIT=1
uint8 ROTATE=2
uint8 NAVIGATE=3

std_msgs/Header header
uint32 decision_id
uint8 action_type
geometry_msgs/Pose target_pose
float32 duration_s
float32 expected_information_gain
float32 expected_time_cost
float32 expected_path_cost
float32 expected_risk_cost
float32 expected_noise_cost
float32 utility
