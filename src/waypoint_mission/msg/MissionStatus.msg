# /mission/status: progress report of waypointMissionManager. For display and
# bookkeeping only, it never permits motion (see MissionRunPermission).

uint8 IDLE=0        # no mission, robot locked
uint8 READY=1       # mission accepted, waiting for a safe path to the current waypoint
uint8 RUNNING=2
uint8 PAUSED=3      # robot locked, waypoints and progress kept
uint8 STOPPING=4    # last waypoint reached, waiting for the robot to stand still
uint8 COMPLETED=5
uint8 CANCELLED=6
uint8 FAULT=7       # robot locked, the mission cannot be resumed

Header header                    # frame of waypoints and robot_position
uint8 state
string state_name
string message                   # reason for the state or for not moving
string mission_id                # latest mission, empty: none since start-up
uint32 last_sequence             # RESUME needs a higher sequence than this
string map_id
bool motion_allowed              # what the last run permission said
uint32 current_waypoint          # index from 0, equals the number of waypoints reached
geometry_msgs/Point[] waypoints  # in driving order
bool[] via                       # same length: waypoint only leads around a wall
float64 distance_to_waypoint     # m to the current waypoint, -1: unknown
bool robot_position_valid
geometry_msgs/Point robot_position  # control centre (base_link), z on the ground
