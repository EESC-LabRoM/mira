# Filtered correction applied to the surveyed obstacle position, in the map frame.
std_msgs/Header header

string element_id
geometry_msgs/Vector3 offset    # clamped to the corrector's bound
bool frozen                     # held through a detection dropout, not decaying
uint32 outlier_count            # samples rejected by the outlier gate so far
