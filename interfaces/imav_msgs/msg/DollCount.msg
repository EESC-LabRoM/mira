# How many dolls one dark-room sweep found. Published once per count request.
#
# header.stamp is the CAPTURE time of the last frame in the sweep, never the
# publish time: the count belongs to the sweep, not to when inference finished.
std_msgs/Header header

uint32 count
float32 confidence      # 0..1, peak score of the weakest track that was kept
uint32 frames           # frames the sweep contributed to the count
string prompt           # concept phrase the count was solved from
