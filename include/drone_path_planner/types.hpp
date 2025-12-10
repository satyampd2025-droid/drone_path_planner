#pragma once

#include <Eigen/Core>
#include <cstdint>

namespace drone_path_planner {

// =============================================================================
// CONFIGURATION DEFAULTS
// =============================================================================

struct PlannerConfig {
  // Altitude settings
  float cruise_altitude_m = 6.0f;       // Default cruise altitude
  float max_altitude_m = 20.0f;         // Maximum allowed altitude
  float min_altitude_m = 2.0f;          // Minimum safe altitude
  float body_clearance_m = 0.5f;        // Drone body height below LiDAR
  
  // Speed limits
  float max_velocity_mps = 5.0f;        // Maximum horizontal speed
  float cruise_velocity_mps = 4.0f;     // Normal cruise speed
  float slow_velocity_mps = 1.0f;       // Speed when near obstacles
  float climb_velocity_mps = 2.0f;      // Vertical climb rate
  
  // Safety distances
  float critical_distance_m = 1.5f;     // Emergency - immediate action
  float caution_distance_m = 3.0f;      // Slow down zone
  float safe_distance_m = 5.0f;         // All clear
  
  // Health monitoring
  float lidar_timeout_s = 0.5f;         // LiDAR data stale after this
  float position_timeout_s = 0.5f;      // Position data stale after this
  float heartbeat_rate_hz = 1.0f;       // Status publish rate
  
  // Waypoint generation
  float waypoint_rate_hz = 10.0f;       // How often to publish waypoints
  float goal_threshold_m = 2.0f;        // Consider goal reached at this distance
};

// =============================================================================
// POSITION / VELOCITY TYPES
// =============================================================================

struct PositionNED {
  float n = 0.0f;  // North (meters)
  float e = 0.0f;  // East (meters)
  float d = 0.0f;  // Down (meters, negative = up)
  
  Eigen::Vector3f toEigen() const { return {n, e, d}; }
  static PositionNED fromEigen(const Eigen::Vector3f& v) { return {v.x(), v.y(), v.z()}; }
  
  float altitude() const { return -d; }  // Convert to altitude (positive up)
  float distanceTo(const PositionNED& other) const {
    return (toEigen() - other.toEigen()).norm();
  }
  float horizontalDistanceTo(const PositionNED& other) const {
    return std::sqrt((n - other.n)*(n - other.n) + (e - other.e)*(e - other.e));
  }
};

struct VelocityNED {
  float vn = 0.0f;  // North velocity (m/s)
  float ve = 0.0f;  // East velocity (m/s)
  float vd = 0.0f;  // Down velocity (m/s)
  
  Eigen::Vector3f toEigen() const { return {vn, ve, vd}; }
  float magnitude() const { return toEigen().norm(); }
};

// =============================================================================
// OBSTACLE REPRESENTATION
// =============================================================================

struct ObstacleInfo {
  float distance_m = 100.0f;        // Distance to closest obstacle
  float angle_rad = 0.0f;           // Angle to obstacle (body frame)
  bool detected = false;            // Was an obstacle detected?
  
  // Sector distances (relative to goal direction)
  float front_distance = 100.0f;    // Forward sector (±45°)
  float left_distance = 100.0f;     // Left 90°
  float right_distance = 100.0f;    // Right 90°
  float rear_distance = 100.0f;     // Behind
  
  // Downward sensor (ground/below obstacle distance)
  float down_distance = 100.0f;     // Distance to ground/obstacle below
  bool down_valid = false;          // Is downward sensor data valid?
};

// =============================================================================
// HEALTH STATUS ENUMS
// =============================================================================

enum class SensorStatus : uint8_t {
  OK = 0,
  STALE = 1,
  INVALID = 2,
  OFFLINE = 3
};

enum class PlannerState : uint8_t {
  IDLE = 0,
  PLANNING = 1,
  EXECUTING = 2,
  PAUSED = 3,
  COMPLETED = 4,
  ABORTED = 5,
  ERROR = 6
};

enum class HealthLevel : uint8_t {
  OK = 0,
  DEGRADED = 1,
  CRITICAL = 2,
  UNKNOWN = 3
};

// =============================================================================
// WAYPOINT TYPE
// =============================================================================

enum class WaypointType : uint8_t {
  NORMAL = 0,
  HOLD = 1,
  EMERGENCY = 2,
  RETURN_HOME = 3
};

struct Waypoint {
  PositionNED position;
  VelocityNED velocity;
  float yaw = 0.0f;
  bool yaw_valid = false;
  WaypointType type = WaypointType::NORMAL;
  uint32_t seq = 0;
  bool valid = false;
};

// =============================================================================
// MISSION DEFINITION
// =============================================================================

struct Mission {
  PositionNED start;
  PositionNED goal;
  float cruise_altitude_m = 6.0f;
  float max_velocity_mps = 3.0f;
  float safety_distance_m = 4.0f;
  uint32_t id = 0;
  bool active = false;
};

}  // namespace drone_path_planner

