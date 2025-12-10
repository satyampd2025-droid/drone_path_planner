#include "drone_path_planner/health_monitor.hpp"
#include <sstream>

namespace drone_path_planner {

HealthMonitor::HealthMonitor(rclcpp::Node* node)
  : node_(node)
{
  // Initialize timestamps to now - gives grace period for data to arrive
  auto now_time = now();
  last_lidar_update_ = now_time;
  last_position_update_ = now_time;
  last_drone_status_update_ = now_time;
  startup_time_ = now_time;
}

rclcpp::Time HealthMonitor::now() const {
  return node_->get_clock()->now();
}

void HealthMonitor::updateLidarTimestamp() {
  last_lidar_update_ = now();
}

void HealthMonitor::updatePositionTimestamp() {
  last_position_update_ = now();
}

void HealthMonitor::updateDroneStatus(const px4_msgs::msg::VehicleStatus& status) {
  last_drone_status_update_ = now();
  drone_armed_ = status.arming_state == 2;  // ARMING_STATE_ARMED
  drone_nav_state_ = status.nav_state;
}

void HealthMonitor::updateBatteryStatus(const px4_msgs::msg::BatteryStatus& status) {
  battery_remaining_ = status.remaining;
  battery_voltage_ = status.voltage_v;
}

float HealthMonitor::getLidarUpdateAge() const {
  return (now() - last_lidar_update_).seconds();
}

float HealthMonitor::getPositionUpdateAge() const {
  return (now() - last_position_update_).seconds();
}

SensorStatus HealthMonitor::getLidarStatus() const {
  float age = getLidarUpdateAge();
  if (age > lidar_timeout_s_ * 4.0f) {
    return SensorStatus::OFFLINE;
  } else if (age > lidar_timeout_s_) {
    return SensorStatus::STALE;
  }
  return SensorStatus::OK;
}

SensorStatus HealthMonitor::getPositionStatus() const {
  float age = getPositionUpdateAge();
  if (age > position_timeout_s_ * 4.0f) {
    return SensorStatus::OFFLINE;
  } else if (age > position_timeout_s_) {
    return SensorStatus::STALE;
  }
  return SensorStatus::OK;
}

bool HealthMonitor::isDroneConnected() const {
  return (now() - last_drone_status_update_).seconds() < drone_timeout_s_;
}

float HealthMonitor::getBatteryRemaining() const {
  return battery_remaining_;
}

HealthLevel HealthMonitor::getOverallHealth() const {
  // Grace period at startup - don't be critical for first 5 seconds
  float time_since_startup = (now() - startup_time_).seconds();
  bool in_grace_period = time_since_startup < 5.0f;
  
  auto lidar = getLidarStatus();
  auto pos = getPositionStatus();
  
  // During grace period, be lenient
  if (in_grace_period) {
    // Only critical if we've received NO data at all and grace period almost over
    if (time_since_startup > 3.0f && 
        lidar == SensorStatus::OFFLINE && pos == SensorStatus::OFFLINE) {
      return HealthLevel::CRITICAL;
    }
    return HealthLevel::DEGRADED;  // Assume degraded during startup
  }
  
  // Critical if any sensor is offline
  if (lidar == SensorStatus::OFFLINE || pos == SensorStatus::OFFLINE) {
    return HealthLevel::CRITICAL;
  }
  
  // Critical if not connected to drone
  if (!isDroneConnected()) {
    return HealthLevel::CRITICAL;
  }
  
  // Critical if battery very low
  if (battery_remaining_ < 0.1f && battery_remaining_ > 0.0f) {
    return HealthLevel::CRITICAL;
  }
  
  // Degraded if any sensor is stale
  if (lidar == SensorStatus::STALE || pos == SensorStatus::STALE) {
    return HealthLevel::DEGRADED;
  }
  
  // Degraded if battery low
  if (battery_remaining_ < 0.2f && battery_remaining_ > 0.0f) {
    return HealthLevel::DEGRADED;
  }
  
  return HealthLevel::OK;
}

uint8_t HealthMonitor::getHealthScore() const {
  uint8_t score = 100;
  
  // Deduct for LiDAR issues
  switch (getLidarStatus()) {
    case SensorStatus::STALE: score -= 20; break;
    case SensorStatus::INVALID: score -= 30; break;
    case SensorStatus::OFFLINE: score -= 50; break;
    default: break;
  }
  
  // Deduct for position issues
  switch (getPositionStatus()) {
    case SensorStatus::STALE: score -= 20; break;
    case SensorStatus::INVALID: score -= 30; break;
    case SensorStatus::OFFLINE: score -= 50; break;
    default: break;
  }
  
  // Deduct for drone connection
  if (!isDroneConnected()) {
    score -= 40;
  }
  
  // Deduct for battery
  if (battery_remaining_ < 0.1f && battery_remaining_ > 0.0f) {
    score -= 30;
  } else if (battery_remaining_ < 0.2f && battery_remaining_ > 0.0f) {
    score -= 10;
  }
  
  return std::max(0, static_cast<int>(score));
}

std::string HealthMonitor::getStatusMessage() const {
  std::ostringstream ss;
  
  auto health = getOverallHealth();
  switch (health) {
    case HealthLevel::OK:
      ss << "All systems nominal";
      break;
    case HealthLevel::DEGRADED:
      ss << "Degraded: ";
      if (getLidarStatus() == SensorStatus::STALE) ss << "LiDAR stale ";
      if (getPositionStatus() == SensorStatus::STALE) ss << "Position stale ";
      if (battery_remaining_ < 0.2f) ss << "Battery low ";
      break;
    case HealthLevel::CRITICAL:
      ss << "CRITICAL: ";
      if (getLidarStatus() == SensorStatus::OFFLINE) ss << "LiDAR offline! ";
      if (getPositionStatus() == SensorStatus::OFFLINE) ss << "Position offline! ";
      if (!isDroneConnected()) ss << "Drone disconnected! ";
      if (battery_remaining_ < 0.1f) ss << "Battery critical! ";
      break;
    default:
      ss << "Unknown health state";
  }
  
  return ss.str();
}

}  // namespace drone_path_planner

