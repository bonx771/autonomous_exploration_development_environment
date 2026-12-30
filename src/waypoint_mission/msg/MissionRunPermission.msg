# /mission/run_permission: heartbeat of waypointMissionManager. The velocity
# bridge blocks autonomous motion unless a recent message says allowed=true.

Header header
string mission_id
bool allowed
