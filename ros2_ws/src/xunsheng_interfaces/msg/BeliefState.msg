# Full estimator output used by active planners. Probabilities at the same
# index refer to the corresponding candidate position.
std_msgs/Header header
uint32 update_id
geometry_msgs/Point[] positions
float64[] silent_probabilities
float64[] active_probabilities
