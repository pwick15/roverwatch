# What the supervisor did on one tick (SR-08). Published every tick, so a run
# can be analysed and replayed tick by tick.
std_msgs/Header header
bool enabled                 # false: logging only, commands passed through unchanged
geometry_msgs/Twist requested
geometry_msgs/Twist output   # what was (or, if not enabled, would have been) sent
uint32 reasons               # bitmask of roverwatch::Reason; 0 = unchanged
string[] reason_names
float64 nearest_obstacle     # m, gap to anything in the robot's path (inf = none)
float64 nearest_person       # m, gap to the nearest likely person ahead (inf = none)
