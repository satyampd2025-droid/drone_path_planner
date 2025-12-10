# Waypoint.msg
# Output from path planner - the next point the drone should fly to

builtin_interfaces/Time timestamp

# Position in NED frame (meters)
float32 position_n      # North
float32 position_e      # East
float32 position_d      # Down (negative = up)

# Optional: desired velocity at this waypoint
float32 velocity_n
float32 velocity_e
float32 velocity_d

# Optional: desired heading (radians, NED frame)
float32 yaw
bool yaw_valid

# Waypoint type
uint8 TYPE_NORMAL = 0       # Normal waypoint
uint8 TYPE_HOLD = 1         # Hold at current position
uint8 TYPE_EMERGENCY = 2    # Emergency stop
uint8 TYPE_RETURN_HOME = 3  # Return to start
uint8 waypoint_type

# Sequence number (for tracking)
uint32 seq

# Is this waypoint valid/safe to execute?
bool valid

