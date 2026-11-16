# Liveness and quality for one node. Absence of this message means dead.
std_msgs/Header header

uint8 LEVEL_OK=0
uint8 LEVEL_DEGRADED=1
uint8 LEVEL_FAILED=2

string node
uint8 level
string detail       # human-readable reason when level is not OK
