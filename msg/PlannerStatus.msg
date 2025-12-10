# PlannerStatus.msg
# Overall health and status of the path planner

builtin_interfaces/Time timestamp

# Overall planner state
uint8 STATE_IDLE = 0          # No mission active
uint8 STATE_PLANNING = 1      # Actively planning path
uint8 STATE_EXECUTING = 2     # Mission in progress
uint8 STATE_PAUSED = 3        # Paused (e.g., waiting for obstacle to clear)
uint8 STATE_COMPLETED = 4     # Mission completed
uint8 STATE_ABORTED = 5       # Mission aborted
uint8 STATE_ERROR = 6         # Error state
uint8 state

# Health status
uint8 HEALTH_OK = 0           # All systems nominal
uint8 HEALTH_DEGRADED = 1     # Some issues but can continue
uint8 HEALTH_CRITICAL = 2     # Critical issue - should stop
uint8 HEALTH_UNKNOWN = 3      # Cannot determine health
uint8 health

# Flags for specific conditions
bool lidar_healthy            # LiDAR sensor is working
bool position_valid           # Have valid position estimate
bool obstacle_detected        # Obstacle currently detected
bool path_blocked             # No clear path to goal
bool at_altitude              # At safe cruise altitude

# Current progress
float32 distance_to_goal      # Meters to destination
float32 mission_progress      # 0.0 to 1.0 (percentage complete)

# Diagnostic message (human readable)
string message

