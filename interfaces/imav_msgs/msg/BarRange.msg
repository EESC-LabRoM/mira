# What a lidar knows about a horizontal bar: that it is there, how far, and
# where. Not a pose: the remaining axes come from the survey.
std_msgs/Header header

string element_id
bool valid                      # false: fields below are meaningless
float32 range                   # metres, along bearing
float32 range_stddev            # metres
float32 bearing                 # radians, positive left
float32 confidence              # 0..1, falls off approaching the band edges
