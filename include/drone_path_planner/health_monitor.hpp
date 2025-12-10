#pragma once

#include "drone_path_planner/types.hpp"
#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/battery_status.hpp>
#include <chrono>

namespace drone_path_planner {

/**
 * @brief Monitors health of all sensors and drone systems
 * 
 * Tracks:
 * - LiDAR data freshness and validity
 * - Position estimate freshness and validity
 * - Drone connection status
 * - Battery status (optional)
 */
class HealthMonitor {
public:
  explicit HealthMonitor(rclcpp::Node* node);
  
  // Call these when data is received to update timestamps
  void updateLidarTimestamp();
  void updatePositionTimestamp();
  void updateDroneStatus(const px4_msgs::msg::VehicleStatus& status);
  void updateBatteryStatus(const px4_msgs::msg::BatteryStatus& status);
  
  // Health queries
  SensorStatus getLidarStatus() const;
  SensorStatus getPositionStatus() const;
  HealthLevel getOverallHealth() const;
  
  // Detailed status
  float getLidarUpdateAge() const;       // Seconds since last LiDAR update
  float getPositionUpdateAge() const;    // Seconds since last position update
  bool isDroneConnected() const;
  float getBatteryRemaining() const;     // 0.0 to 1.0
  
  // Get overall health score (0-100)
  uint8_t getHealthScore() const;
  
  // Human-readable status message
  std::string getStatusMessage() const;
  
  // Configuration
  void setLidarTimeout(float seconds) { lidar_timeout_s_ = seconds; }
  void setPositionTimeout(float seconds) { position_timeout_s_ = seconds; }

private:
  rclcpp::Node* node_;
  
  // Timestamps of last updates
  rclcpp::Time last_lidar_update_;
  rclcpp::Time last_position_update_;
  rclcpp::Time last_drone_status_update_;
  rclcpp::Time startup_time_;  // For grace period at startup
  
  // Cached statuses
  bool drone_armed_ = false;
  uint8_t drone_nav_state_ = 0;
  float battery_remaining_ = 1.0f;
  float battery_voltage_ = 0.0f;
  
  // Timeout thresholds
  float lidar_timeout_s_ = 0.5f;
  float position_timeout_s_ = 0.5f;
  float drone_timeout_s_ = 2.0f;
  
  // Helper to get current time
  rclcpp::Time now() const;
};

}  // namespace drone_path_planner

