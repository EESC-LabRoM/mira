# Raw detector output for one obstacle, before PnP. Image space only.
#
# header.stamp is the CAPTURE time, never the publish time. Consumers look the
# transform up at this stamp; using the publish time silently adds the whole
# pipeline latency to the position error.
std_msgs/Header header

uint8 KIND_WINDOW_BLUE=0
uint8 KIND_WINDOW_RED=1
uint8 KIND_BAR_RED=2
uint8 KIND_BAR_BLUE=3
uint8 KIND_TUBE_QUAD=4
uint8 KIND_TUBE_VERTICAL=5

string element_id       # key into the surveyed obstacle table
uint8 kind
float32[8] corners      # 4 image corners, (x,y) each, clockwise from top-left
float32 confidence      # 0..1
