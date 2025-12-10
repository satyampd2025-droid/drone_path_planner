# Mission.msg
# Defines source and destination for the path planner

builtin_interfaces/Time timestamp

# Start position (NED frame, meters)
float32 start_n
float32 start_e
float32 start_d

# Goal position (NED frame, meters)  
float32 goal_n
float32 goal_e
float32 goal_d

# Use current position as start?
bool use_current_position_as_start

# Mission parameters
float32 cruise_altitude       # Desired flight altitude (positive = meters AGL)
float32 max_velocity          # Maximum allowed velocity (m/s)
float32 safety_distance       # Minimum distance from obstacles (m)

# Mission ID for tracking
uint32 mission_id

