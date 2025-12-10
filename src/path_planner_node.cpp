#include "drone_path_planner/path_planner_node.hpp"

namespace drone_path_planner {

PathPlannerNode::PathPlannerNode(const rclcpp::NodeOptions& options)
  : Node("path_planner_node", options)
{
  RCLCPP_INFO(get_logger(), "=== Drone Path Planner Starting ===");
  
  // Initialize parameters
  declareParameters();
  loadParameters();
  
  // Create components
  health_monitor_ = std::make_unique<HealthMonitor>(this);
  lidar_processor_ = std::make_unique<LidarProcessor>();
  collision_avoidance_ = std::make_unique<CollisionAvoidance>(config_);
  
  // Set up QoS profiles
  auto sensor_qos = rclcpp::SensorDataQoS();
  auto reliable_qos = rclcpp::QoS(10).reliable();
  
  // ==========================================================================
  // SUBSCRIPTIONS
  // ==========================================================================
  obstacle_sub_ = create_subscription<px4_msgs::msg::ObstacleDistance>(
    "/fmu/out/obstacle_distance", sensor_qos,
    std::bind(&PathPlannerNode::onObstacleDistance, this, std::placeholders::_1));
  
  distance_sensor_sub_ = create_subscription<px4_msgs::msg::DistanceSensor>(
    "/fmu/out/distance_sensor", sensor_qos,
    std::bind(&PathPlannerNode::onDistanceSensor, this, std::placeholders::_1));
  
  position_sub_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
    "/fmu/out/vehicle_local_position_v1", sensor_qos,
    std::bind(&PathPlannerNode::onVehicleLocalPosition, this, std::placeholders::_1));
  
  status_sub_ = create_subscription<px4_msgs::msg::VehicleStatus>(
    "/fmu/out/vehicle_status", sensor_qos,
    std::bind(&PathPlannerNode::onVehicleStatus, this, std::placeholders::_1));
  
  battery_sub_ = create_subscription<px4_msgs::msg::BatteryStatus>(
    "/fmu/out/battery_status", sensor_qos,
    std::bind(&PathPlannerNode::onBatteryStatus, this, std::placeholders::_1));
  
  // ==========================================================================
  // PUBLISHERS
  // ==========================================================================
  waypoint_pub_ = create_publisher<drone_path_planner::msg::Waypoint>(
    "/planner/waypoint", reliable_qos);
  
  status_pub_ = create_publisher<drone_path_planner::msg::PlannerStatus>(
    "/planner/status", reliable_qos);
  
  health_pub_ = create_publisher<drone_path_planner::msg::SensorHealth>(
    "/planner/sensor_health", reliable_qos);
  
  // ==========================================================================
  // SERVICES
  // ==========================================================================
  set_mission_srv_ = create_service<drone_path_planner::srv::SetMission>(
    "/planner/set_mission",
    std::bind(&PathPlannerNode::onSetMission, this, std::placeholders::_1, std::placeholders::_2));
  
  emergency_stop_srv_ = create_service<drone_path_planner::srv::EmergencyStop>(
    "/planner/emergency_stop",
    std::bind(&PathPlannerNode::onEmergencyStop, this, std::placeholders::_1, std::placeholders::_2));
  
  get_status_srv_ = create_service<drone_path_planner::srv::GetStatus>(
    "/planner/get_status",
    std::bind(&PathPlannerNode::onGetStatus, this, std::placeholders::_1, std::placeholders::_2));
  
  // ==========================================================================
  // TIMERS
  // ==========================================================================
  auto planning_period = std::chrono::duration<double>(1.0 / config_.waypoint_rate_hz);
  planning_timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(planning_period),
    std::bind(&PathPlannerNode::planningCallback, this));
  
  auto status_period = std::chrono::duration<double>(1.0 / config_.heartbeat_rate_hz);
  status_timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(status_period),
    std::bind(&PathPlannerNode::statusCallback, this));
  
  RCLCPP_INFO(get_logger(), "Path Planner initialized:");
  RCLCPP_INFO(get_logger(), "  - Waypoint rate: %.1f Hz", config_.waypoint_rate_hz);
  RCLCPP_INFO(get_logger(), "  - Cruise altitude: %.1f m", config_.cruise_altitude_m);
  RCLCPP_INFO(get_logger(), "  - Safety distance: %.1f m", config_.safe_distance_m);
}

void PathPlannerNode::declareParameters() {
  declare_parameter("cruise_altitude_m", 6.0);
  declare_parameter("max_altitude_m", 20.0);
  declare_parameter("min_altitude_m", 2.0);
  declare_parameter("body_clearance_m", 0.5);
  declare_parameter("max_velocity_mps", 5.0);
  declare_parameter("cruise_velocity_mps", 4.0);
  declare_parameter("slow_velocity_mps", 1.0);
  declare_parameter("climb_velocity_mps", 2.0);
  declare_parameter("critical_distance_m", 1.5);
  declare_parameter("caution_distance_m", 3.0);
  declare_parameter("safe_distance_m", 5.0);
  declare_parameter("waypoint_rate_hz", 10.0);
  declare_parameter("heartbeat_rate_hz", 1.0);
}

void PathPlannerNode::loadParameters() {
  config_.cruise_altitude_m = get_parameter("cruise_altitude_m").as_double();
  config_.max_altitude_m = get_parameter("max_altitude_m").as_double();
  config_.min_altitude_m = get_parameter("min_altitude_m").as_double();
  config_.body_clearance_m = get_parameter("body_clearance_m").as_double();
  config_.max_velocity_mps = get_parameter("max_velocity_mps").as_double();
  config_.cruise_velocity_mps = get_parameter("cruise_velocity_mps").as_double();
  config_.slow_velocity_mps = get_parameter("slow_velocity_mps").as_double();
  config_.climb_velocity_mps = get_parameter("climb_velocity_mps").as_double();
  config_.critical_distance_m = get_parameter("critical_distance_m").as_double();
  config_.caution_distance_m = get_parameter("caution_distance_m").as_double();
  config_.safe_distance_m = get_parameter("safe_distance_m").as_double();
  config_.waypoint_rate_hz = get_parameter("waypoint_rate_hz").as_double();
  config_.heartbeat_rate_hz = get_parameter("heartbeat_rate_hz").as_double();
}

// =============================================================================
// SUBSCRIPTION CALLBACKS
// =============================================================================

void PathPlannerNode::onObstacleDistance(const px4_msgs::msg::ObstacleDistance::SharedPtr msg) {
  health_monitor_->updateLidarTimestamp();
  lidar_processor_->update(*msg, current_heading_);
}

void PathPlannerNode::onDistanceSensor(const px4_msgs::msg::DistanceSensor::SharedPtr msg) {
  // Downward-facing rangefinder data
  // orientation: 25 = ROTATION_DOWNWARD_FACING in PX4, 0 = unknown but often used
  if (msg->orientation == 25 || msg->orientation == 0) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    down_distance_ = msg->current_distance;
    down_distance_valid_ = (msg->current_distance >= msg->min_distance && 
                            msg->current_distance <= msg->max_distance);
    
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
      "Down sensor: %.2f m (valid: %s, orient: %d)", 
      down_distance_, down_distance_valid_ ? "yes" : "no", msg->orientation);
  }
}

void PathPlannerNode::onVehicleLocalPosition(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(state_mutex_);
  
  health_monitor_->updatePositionTimestamp();
  
  current_position_.n = msg->x;
  current_position_.e = msg->y;
  current_position_.d = msg->z;
  current_heading_ = msg->heading;
  position_valid_ = msg->xy_valid && msg->z_valid;
}

void PathPlannerNode::onVehicleStatus(const px4_msgs::msg::VehicleStatus::SharedPtr msg) {
  health_monitor_->updateDroneStatus(*msg);
}

void PathPlannerNode::onBatteryStatus(const px4_msgs::msg::BatteryStatus::SharedPtr msg) {
  health_monitor_->updateBatteryStatus(*msg);
}

// =============================================================================
// MAIN PLANNING LOOP
// =============================================================================

void PathPlannerNode::planningCallback() {
  std::lock_guard<std::mutex> lock(state_mutex_);
  
  // TODO: Re-enable health checks after testing
  // For now, just log but continue planning
  auto health = health_monitor_->getOverallHealth();
  if (health == HealthLevel::CRITICAL) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, 
      "Health is CRITICAL but continuing (testing mode)");
  }
  
  if (emergency_stop_) {
    // Emergency stop active - hold position
    Waypoint hold_wp;
    hold_wp.position = current_position_;
    hold_wp.type = WaypointType::EMERGENCY;
    hold_wp.valid = position_valid_;
    publishWaypoint(hold_wp);
    return;
  }
  
  if (!current_mission_.active) {
    // No mission - publish idle hold
    planner_state_ = PlannerState::IDLE;
    return;
  }
  
  // Use last known position or default if not valid
  if (!position_valid_) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Position not valid, using default");
    // Don't return - continue with current_position_ (may be default)
  }
  
  // Get obstacle information
  float goal_direction = std::atan2(
    current_mission_.goal.e - current_position_.e,
    current_mission_.goal.n - current_position_.n
  );
  ObstacleInfo obstacles = lidar_processor_->getObstacleInfo(goal_direction);
  
  // Add downward sensor data
  obstacles.down_distance = down_distance_;
  obstacles.down_valid = down_distance_valid_;
  
  // Log obstacle info for debugging
  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
    "[%s] Alt:%.1f F:%.1f L:%.1f R:%.1f Down:%.1f(%s) Goal:%.1fm",
    collision_avoidance_->getStateString(),
    current_position_.altitude(),
    obstacles.front_distance,
    obstacles.left_distance,
    obstacles.right_distance,
    obstacles.down_distance,
    obstacles.down_valid ? "ok" : "?",
    collision_avoidance_->getDistanceToGoal());
  
  // Compute next waypoint
  float dt = 1.0f / config_.waypoint_rate_hz;
  Waypoint wp = collision_avoidance_->computeNextWaypoint(
    current_position_, current_heading_, obstacles, dt);
  
  // Update planner state
  planner_state_ = computePlannerState();
  
  // Publish waypoint
  publishWaypoint(wp);
}

void PathPlannerNode::statusCallback() {
  publishStatus();
  publishSensorHealth();
}

// =============================================================================
// PUBLISHERS
// =============================================================================

void PathPlannerNode::publishWaypoint(const Waypoint& wp) {
  drone_path_planner::msg::Waypoint msg;
  msg.timestamp = now();
  msg.position_n = wp.position.n;
  msg.position_e = wp.position.e;
  msg.position_d = wp.position.d;
  msg.velocity_n = wp.velocity.vn;
  msg.velocity_e = wp.velocity.ve;
  msg.velocity_d = wp.velocity.vd;
  msg.yaw = wp.yaw;
  msg.yaw_valid = wp.yaw_valid;
  msg.waypoint_type = static_cast<uint8_t>(wp.type);
  msg.seq = wp.seq;
  msg.valid = wp.valid;
  
  waypoint_pub_->publish(msg);
}

void PathPlannerNode::publishStatus() {
  drone_path_planner::msg::PlannerStatus msg;
  msg.timestamp = now();
  msg.state = static_cast<uint8_t>(planner_state_);
  msg.health = static_cast<uint8_t>(health_monitor_->getOverallHealth());
  msg.lidar_healthy = health_monitor_->getLidarStatus() == SensorStatus::OK;
  msg.position_valid = position_valid_;
  msg.obstacle_detected = lidar_processor_->hasObstacleWithin(config_.safe_distance_m);
  msg.path_blocked = lidar_processor_->hasObstacleWithin(config_.critical_distance_m);
  msg.at_altitude = current_position_.altitude() >= config_.cruise_altitude_m - 1.0f;
  msg.distance_to_goal = collision_avoidance_->getDistanceToGoal();
  
  // Calculate progress
  if (current_mission_.active) {
    float total_dist = current_mission_.start.horizontalDistanceTo(current_mission_.goal);
    float remaining = msg.distance_to_goal;
    msg.mission_progress = total_dist > 0.1f ? 
      std::clamp(1.0f - remaining / total_dist, 0.0f, 1.0f) : 1.0f;
  } else {
    msg.mission_progress = 0.0f;
  }
  
  msg.message = health_monitor_->getStatusMessage();
  
  status_pub_->publish(msg);
}

void PathPlannerNode::publishSensorHealth() {
  drone_path_planner::msg::SensorHealth msg;
  msg.timestamp = now();
  msg.lidar_status = static_cast<uint8_t>(health_monitor_->getLidarStatus());
  msg.lidar_last_update_age = health_monitor_->getLidarUpdateAge();
  msg.position_status = static_cast<uint8_t>(health_monitor_->getPositionStatus());
  msg.position_last_update_age = health_monitor_->getPositionUpdateAge();
  msg.drone_status = health_monitor_->isDroneConnected() ? 0 : 2;
  msg.battery_remaining = health_monitor_->getBatteryRemaining();
  msg.overall_score = health_monitor_->getHealthScore();
  
  health_pub_->publish(msg);
}

// =============================================================================
// SERVICE HANDLERS
// =============================================================================

void PathPlannerNode::onSetMission(
    const std::shared_ptr<drone_path_planner::srv::SetMission::Request> request,
    std::shared_ptr<drone_path_planner::srv::SetMission::Response> response) {
  
  std::lock_guard<std::mutex> lock(state_mutex_);
  
  // Create mission
  Mission mission;
  mission.id = next_mission_id_++;
  mission.goal.n = request->goal_n;
  mission.goal.e = request->goal_e;
  mission.goal.d = request->goal_d;
  
  if (request->use_current_as_start) {
    mission.start = current_position_;
  } else {
    mission.start.n = request->start_n;
    mission.start.e = request->start_e;
    mission.start.d = request->start_d;
  }
  
  mission.cruise_altitude_m = request->cruise_altitude > 0 ? 
    request->cruise_altitude : config_.cruise_altitude_m;
  mission.max_velocity_mps = request->max_velocity > 0 ? 
    request->max_velocity : config_.max_velocity_mps;
  mission.safety_distance_m = request->safety_distance > 0 ? 
    request->safety_distance : config_.safe_distance_m;
  mission.active = true;
  
  // TODO: Re-enable health checks after testing
  // For now, just warn but allow mission
  if (health_monitor_->getOverallHealth() == HealthLevel::CRITICAL) {
    RCLCPP_WARN(get_logger(), "Health is CRITICAL but accepting mission anyway (testing mode)");
  }
  
  if (!position_valid_) {
    RCLCPP_WARN(get_logger(), "Position not valid, using zero as start");
    current_position_ = PositionNED{0.0f, 0.0f, -3.0f};  // Default position
  }
  
  // Accept mission
  current_mission_ = mission;
  collision_avoidance_->startMission(mission, current_position_);
  planner_state_ = PlannerState::EXECUTING;
  emergency_stop_ = false;
  
  RCLCPP_INFO(get_logger(), "Mission %d accepted: [%.1f,%.1f] -> [%.1f,%.1f] @ %.1fm",
    mission.id, mission.start.n, mission.start.e,
    mission.goal.n, mission.goal.e, mission.cruise_altitude_m);
  
  response->success = true;
  response->mission_id = mission.id;
  response->message = "Mission accepted";
}

void PathPlannerNode::onEmergencyStop(
    const std::shared_ptr<drone_path_planner::srv::EmergencyStop::Request> request,
    std::shared_ptr<drone_path_planner::srv::EmergencyStop::Response> response) {
  
  std::lock_guard<std::mutex> lock(state_mutex_);
  
  if (request->stop) {
    emergency_stop_ = true;
    collision_avoidance_->abort();
    planner_state_ = PlannerState::ABORTED;
    RCLCPP_WARN(get_logger(), "EMERGENCY STOP: %s", request->reason.c_str());
    response->message = "Emergency stop activated";
  } else {
    emergency_stop_ = false;
    planner_state_ = current_mission_.active ? PlannerState::EXECUTING : PlannerState::IDLE;
    RCLCPP_INFO(get_logger(), "Emergency stop cleared");
    response->message = "Emergency stop cleared";
  }
  
  response->success = true;
}

void PathPlannerNode::onGetStatus(
    const std::shared_ptr<drone_path_planner::srv::GetStatus::Request> request,
    std::shared_ptr<drone_path_planner::srv::GetStatus::Response> response) {
  
  (void)request;
  
  std::lock_guard<std::mutex> lock(state_mutex_);
  
  response->state = static_cast<uint8_t>(planner_state_);
  response->health = static_cast<uint8_t>(health_monitor_->getOverallHealth());
  response->lidar_healthy = health_monitor_->getLidarStatus() == SensorStatus::OK;
  response->position_valid = position_valid_;
  response->mission_active = current_mission_.active;
  response->distance_to_goal = collision_avoidance_->getDistanceToGoal();
  response->message = health_monitor_->getStatusMessage();
}

PlannerState PathPlannerNode::computePlannerState() const {
  if (emergency_stop_) {
    return PlannerState::ABORTED;
  }
  
  if (!current_mission_.active) {
    return PlannerState::IDLE;
  }
  
  if (collision_avoidance_->isGoalReached()) {
    return PlannerState::COMPLETED;
  }
  
  return PlannerState::EXECUTING;
}

}  // namespace drone_path_planner

