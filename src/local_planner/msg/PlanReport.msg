# Published by localPlanner right after every /path. /path itself does not say
# which goal it was planned for; a mission supervisor needs that before it may
# let the robot move.

Header header                 # stamp of the /path this report belongs to
time goal_stamp               # header.stamp of the /way_point in use, 0: none yet
geometry_msgs/Point goal
bool autonomy_mode            # false: the path follows the joystick, not the goal
bool footprint_check_active   # false: check disabled or overridden by the operator
bool data_fresh               # false: stop path, terrain or odometry is stale
bool path_found               # false: stop path
string state
