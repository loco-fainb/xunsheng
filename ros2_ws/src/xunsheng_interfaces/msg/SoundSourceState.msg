# Ground truth for simulation control and evaluation only.
uint8 STATIC=0
uint8 MOVING=1

std_msgs/Header header
uint32 source_id
uint32 sequence_id
geometry_msgs/Point position
bool active
uint8 motion_state
float32 activity_elapsed_s
