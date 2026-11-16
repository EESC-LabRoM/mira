# One hot spot projected onto the arena floor by the down camera colour filter.
#
# header.stamp is the CAPTURE time of the image it was found in, and
# header.frame_id the world frame the position is expressed in.
std_msgs/Header header

uint8 SOURCE_RGB=0
uint8 SOURCE_THERMAL=1

geometry_msgs/Point position    # on the floor plane, world frame
float32 confidence              # 0..1, blob area against the frame
uint8 source
