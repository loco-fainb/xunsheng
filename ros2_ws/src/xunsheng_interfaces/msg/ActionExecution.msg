uint8 ACCEPTED=0
uint8 RUNNING=1
uint8 SUCCEEDED=2
uint8 FAILED=3
uint8 CANCELED=4

std_msgs/Header header
uint32 decision_id
uint8 action_type
uint8 status
string reason
float32 elapsed_s
geometry_msgs/Pose final_pose
