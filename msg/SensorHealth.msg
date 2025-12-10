# SensorHealth.msg
# Health status of individual sensors

builtin_interfaces/Time timestamp

# LiDAR health
uint8 LIDAR_OK = 0
uint8 LIDAR_STALE = 1         # Data too old
uint8 LIDAR_INVALID = 2       # Getting invalid readings
uint8 LIDAR_OFFLINE = 3       # No data received
uint8 lidar_status
float32 lidar_update_rate     # Hz
float32 lidar_last_update_age # Seconds since last update

# Position estimate health
uint8 POSITION_OK = 0
uint8 POSITION_STALE = 1
uint8 POSITION_INVALID = 2
uint8 POSITION_OFFLINE = 3
uint8 position_status
float32 position_update_rate
float32 position_last_update_age

# Drone connection health
uint8 DRONE_CONNECTED = 0
uint8 DRONE_DEGRADED = 1
uint8 DRONE_DISCONNECTED = 2
uint8 drone_status

# Battery (if available)
float32 battery_voltage
float32 battery_remaining     # 0.0 to 1.0

# Overall sensor health score (0-100)
uint8 overall_score

