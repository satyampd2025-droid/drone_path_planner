#pragma once

#include "drone_path_planner/types.hpp"
#include "drone_path_planner/health_monitor.hpp"
#include "drone_path_planner/lidar_processor.hpp"
#include "drone_path_planner/collision_avoidance.hpp"

#include <rclcpp/rclcpp.hpp>

// PX4 messages (inputs)
#include <px4_msgs/msg/obstacle_distance.hpp>
#include <px4_msgs/msg/distance_sensor.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/battery_status.hpp>

// Custom messages (outputs)
#include "drone_path_planner/msg/waypoint.hpp"
#include "drone_path_planner/msg/planner_status.hpp"
#include "drone_path_planner/msg/sensor_health.hpp"

// Custom services
#include "drone_path_planner/srv/set_mission.hpp"
#include "drone_path_planner/srv/emergency_stop.hpp"
#include "drone_path_planner/srv/get_status.hpp"

#include <memory>
#include <mutex>

namespace drone_path_planner {

/**
 * @brief Main path planner ROS 2 node
 * 
 * This node:
 * - Subscribes to LiDAR, position, and drone status from PX4
 * - Runs collision avoidance algorithm
 * - Publishes safe waypoints for the flight mode to follow
 * - Monitors sensor health and publishes status
 * - Provides services to set missions and emergency stop
 */
class PathPlannerNode : public rclcpp::Node {
public:
  explicit PathPlannerNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

private:
  // ==========================================================================
  // SUBSCRIPTIONS (from PX4)
  // ==========================================================================
  rclcpp::Subscription<px4_msgs::msg::ObstacleDistance>::SharedPtr obstacle_sub_;
  rclcpp::Subscription<px4_msgs::msg::DistanceSensor>::SharedPtr distance_sensor_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr position_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<px4_msgs::msg::BatteryStatus>::SharedPtr battery_sub_;
  
  void onObstacleDistance(const px4_msgs::msg::ObstacleDistance::SharedPtr msg);
  void onDistanceSensor(const px4_msgs::msg::DistanceSensor::SharedPtr msg);
  void onVehicleLocalPosition(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg);
  void onVehicleStatus(const px4_msgs::msg::VehicleStatus::SharedPtr msg);
  void onBatteryStatus(const px4_msgs::msg::BatteryStatus::SharedPtr msg);
  
  // ==========================================================================
  // PUBLISHERS (outputs)
  // ==========================================================================
  rclcpp::Publisher<drone_path_planner::msg::Waypoint>::SharedPtr waypoint_pub_;
  rclcpp::Publisher<drone_path_planner::msg::PlannerStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<drone_path_planner::msg::SensorHealth>::SharedPtr health_pub_;
  
  void publishWaypoint(const Waypoint& wp);
  void publishStatus();
  void publishSensorHealth();
  
  // ==========================================================================
  // SERVICES
  // ==========================================================================
  rclcpp::Service<drone_path_planner::srv::SetMission>::SharedPtr set_mission_srv_;
  rclcpp::Service<drone_path_planner::srv::EmergencyStop>::SharedPtr emergency_stop_srv_;
  rclcpp::Service<drone_path_planner::srv::GetStatus>::SharedPtr get_status_srv_;
  
  void onSetMission(
    const std::shared_ptr<drone_path_planner::srv::SetMission::Request> request,
    std::shared_ptr<drone_path_planner::srv::SetMission::Response> response);
  
  void onEmergencyStop(
    const std::shared_ptr<drone_path_planner::srv::EmergencyStop::Request> request,
    std::shared_ptr<drone_path_planner::srv::EmergencyStop::Response> response);
  
  void onGetStatus(
    const std::shared_ptr<drone_path_planner::srv::GetStatus::Request> request,
    std::shared_ptr<drone_path_planner::srv::GetStatus::Response> response);
  
  // ==========================================================================
  // TIMERS
  // ==========================================================================
  rclcpp::TimerBase::SharedPtr planning_timer_;    // Main planning loop
  rclcpp::TimerBase::SharedPtr status_timer_;      // Status publishing
  
  void planningCallback();   // Called at waypoint_rate_hz
  void statusCallback();     // Called at heartbeat_rate_hz
  
  // ==========================================================================
  // CORE COMPONENTS
  // ==========================================================================
  std::unique_ptr<HealthMonitor> health_monitor_;
  std::unique_ptr<LidarProcessor> lidar_processor_;
  std::unique_ptr<CollisionAvoidance> collision_avoidance_;
  
  // ==========================================================================
  // STATE
  // ==========================================================================
  PlannerConfig config_;
  Mission current_mission_;
  PlannerState planner_state_ = PlannerState::IDLE;
  
  PositionNED current_position_;
  float current_heading_ = 0.0f;
  bool position_valid_ = false;
  bool emergency_stop_ = false;
  uint32_t next_mission_id_ = 1;
  
  // Downward distance sensor state
  float down_distance_ = 100.0f;
  bool down_distance_valid_ = false;
  
  std::mutex state_mutex_;  // Protects state modifications
  
  // ==========================================================================
  // HELPERS
  // ==========================================================================
  void declareParameters();
  void loadParameters();
  PlannerState computePlannerState() const;
};

}  // namespace drone_path_planner

