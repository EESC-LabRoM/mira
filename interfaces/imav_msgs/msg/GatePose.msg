# One obstacle's solved pose. Output of PnP, input to the waypoint corrector.
#
# header.stamp is the CAPTURE time of the detection this was solved from, and
# header.frame_id is the camera optical frame.
std_msgs/Header header

string element_id
geometry_msgs/Point position    # translation only: PnP rotation is discarded
float32[3] position_stddev      # metres, per axis
float32 confidence              # 0..1
