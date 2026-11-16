# What the mission layer is doing, for logging and the ground station.
std_msgs/Header header

uint8 STATE_RUNNING=0
uint8 STATE_SUCCEEDED=1
uint8 STATE_FAILED=2
uint8 STATE_SKIPPED=3

string phase
string element_id   # element being attempted, empty between elements
uint8 state
