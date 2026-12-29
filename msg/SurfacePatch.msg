# The surface of the map as seen from above, one height per column of voxels, for displays. A sweep changes little of it, so
# a patch only has the columns that the sweep touched. Now and then one has them all, for those who missed some.

std_msgs/Header header  # in the odom frame, at the time of the sweep
float32 resolution      # the side of a column (m)
bool is_complete        # whether these are all columns that there are

# Column (x, y) covers x * resolution to (x + 1) * resolution, the same for y. One entry per column in each:
int16[] x
int16[] y
int16[] height          # of the ground or what stands on it (mm), or NO_SURFACE if there is nothing left
uint8[] num_hits        # points that it is made from, at most 255: few of them may be an error

int16 NO_SURFACE=-32768
