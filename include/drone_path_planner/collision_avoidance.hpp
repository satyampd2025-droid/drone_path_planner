#pragma once

#include "drone_path_planner/types.hpp"
#include "drone_path_planner/lidar_processor.hpp"
#include <Eigen/Core>

namespace drone_path_planner {

/**
 * @brief Collision avoidance algorithm (Altitude-First Strategy)
 * 
 * Priority order:
 * 1. CLIMB - When obstacle detected, go UP first
 * 2. SLIDE - Only if can't climb more, slide horizontally
 * 3. DIRECT - When clear, fly directly to goal
 * 
 * This class computes the next waypoint given:
 * - Current position
 * - Goal position
 * - Obstacle information from LiDAR
 */
class CollisionAvoidance {
public:
  // Internal state machine
  enum class State {
    INIT,
    CLIMBING_TO_CRUISE,     // Initial climb to safe altitude
    DIRECT_TO_GOAL,         // Flying directly toward goal
    VERTICAL_ESCAPE,        // Emergency climb
    HORIZONTAL_AVOID,       // Sliding around obstacle
    APPROACHING_GOAL,       // Final approach
    HOLDING,                // Holding position
    GOAL_REACHED
  };
  
  explicit CollisionAvoidance(const PlannerConfig& config);
  
  /**
   * @brief Initialize with a new mission
   */
  void startMission(const Mission& mission, const PositionNED& current_pos);
  
  /**
   * @brief Compute next waypoint
   * @param current_pos Current drone position
   * @param current_heading Current drone heading (radians)
   * @param obstacles Processed obstacle information
   * @param dt Time step (seconds)
   * @return Next waypoint to fly to
   */
  Waypoint computeNextWaypoint(
    const PositionNED& current_pos,
    float current_heading,
    const ObstacleInfo& obstacles,
    float dt
  );
  
  /**
   * @brief Abort current mission - switch to hold
   */
  void abort();
  
  /**
   * @brief Check if goal has been reached
   */
  bool isGoalReached() const { return state_ == State::GOAL_REACHED; }
  
  /**
   * @brief Get current state
   */
  State getState() const { return state_; }
  
  /**
   * @brief Get state as string
   */
  const char* getStateString() const;
  
  /**
   * @brief Get distance to goal
   */
  float getDistanceToGoal() const { return distance_to_goal_; }
  
  /**
   * @brief Update configuration
   */
  void setConfig(const PlannerConfig& config) { config_ = config; }

private:
  PlannerConfig config_;
  Mission mission_;
  State state_ = State::INIT;
  
  // State tracking
  float distance_to_goal_ = 0.0f;
  float escape_start_altitude_ = 0.0f;
  int horizontal_avoid_direction_ = 0;  // -1 = left, +1 = right
  uint32_t waypoint_seq_ = 0;
  
  // Direction to goal (computed each update)
  Eigen::Vector2f goal_direction_;
  
  // State transition helpers
  void transitionTo(State new_state);
  Waypoint computeClimbingWaypoint(const PositionNED& current_pos, const ObstacleInfo& obs, float dt);
  Waypoint computeDirectWaypoint(const PositionNED& current_pos, const ObstacleInfo& obs, float dt);
  Waypoint computeEscapeWaypoint(const PositionNED& current_pos, const ObstacleInfo& obs, float dt);
  Waypoint computeAvoidWaypoint(const PositionNED& current_pos, const ObstacleInfo& obs, float dt);
  Waypoint computeHoldWaypoint(const PositionNED& current_pos);
};

}  // namespace drone_path_planner

