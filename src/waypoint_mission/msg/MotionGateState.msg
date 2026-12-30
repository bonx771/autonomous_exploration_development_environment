# Published by cmdVelSafetyBridge: why the velocity output is open or blocked.

Header header
bool enabled             # ~set_enabled service / command_output_enabled
bool output_locked       # permanently locked by the launch configuration
bool emergency_stop
bool mission_permitted   # a fresh MissionRunPermission allows motion
bool manual_control      # the operator drives with the joystick
bool blocked             # sum of the above: the output is held at zero
