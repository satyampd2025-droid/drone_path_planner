#include "drone_path_planner/collision_avoidance.hpp"
#include <cmath>
#include <algorithm>

namespace drone_path_planner {

CollisionAvoidance::CollisionAvoidance(const PlannerConfig& config)
  : config_(config)
{
}

void CollisionAvoidance::startMission(const Mission& mission, const PositionNED& current_pos) {
  mission_ = mission;
  mission_.active = true;
  state_ = State::CLIMBING_TO_CRUISE;
  waypoint_seq_ = 0;
  escape_start_altitude_ = 0.0f;
  horizontal_avoid_direction_ = 0;
  
  // Compute initial goal direction
  goal_direction_ = Eigen::Vector2f(
    mission_.goal.n - current_pos.n,
    mission_.goal.e - current_pos.e
  ).normalized();
}

void CollisionAvoidance::abort() {
  state_ = State::HOLDING;
  mission_.active = false;
}

const char* CollisionAvoidance::getStateString() const {
  switch (state_) {
    case State::INIT: return "INIT";
    case State::CLIMBING_TO_CRUISE: return "CLIMBING";
    case State::DIRECT_TO_GOAL: return "DIRECT";
    case State::VERTICAL_ESCAPE: return "V_ESCAPE";
    case State::HORIZONTAL_AVOID: return "H_AVOID";
    case State::APPROACHING_GOAL: return "APPROACH";
    case State::HOLDING: return "HOLDING";
    case State::GOAL_REACHED: return "GOAL";
    default: return "UNKNOWN";
  }
}

void CollisionAvoidance::transitionTo(State new_state) {
  state_ = new_state;
}

Waypoint CollisionAvoidance::computeNextWaypoint(
    const PositionNED& current_pos,
    float current_heading,
    const ObstacleInfo& obstacles,
    float dt) {
  
  (void)current_heading;
  
  if (!mission_.active) {
    return computeHoldWaypoint(current_pos);
  }
  
  // Update goal direction and distance
  goal_direction_ = Eigen::Vector2f(
    mission_.goal.n - current_pos.n,
    mission_.goal.e - current_pos.e
  );
  distance_to_goal_ = goal_direction_.norm();
  if (distance_to_goal_ > 0.1f) {
    goal_direction_.normalize();
  }
  
  float current_altitude = current_pos.altitude();
  
  // Check for goal reached
  if (distance_to_goal_ < config_.goal_threshold_m && 
      state_ != State::GOAL_REACHED) {
    transitionTo(State::GOAL_REACHED);
  }
  
  // ==========================================================
  // EMERGENCY CHECK - Always check this first, regardless of state
  // If obstacle is VERY close (< 1m), STOP and hold position
  // ==========================================================
  if (obstacles.front_distance < 1.0f && state_ != State::GOAL_REACHED) {
    // EMERGENCY STOP - obstacle too close!
    Waypoint wp = computeHoldWaypoint(current_pos);
    wp.type = WaypointType::EMERGENCY;
    wp.seq = waypoint_seq_++;
    return wp;
  }
  
  // State machine
  Waypoint wp;
  
  switch (state_) {
    case State::INIT:
      transitionTo(State::CLIMBING_TO_CRUISE);
      wp = computeClimbingWaypoint(current_pos, obstacles, dt);
      break;
      
    case State::CLIMBING_TO_CRUISE:
      if (current_altitude >= mission_.cruise_altitude_m - 0.5f) {
        transitionTo(State::DIRECT_TO_GOAL);
        wp = computeDirectWaypoint(current_pos, obstacles, dt);
      } else {
        wp = computeClimbingWaypoint(current_pos, obstacles, dt);
      }
      break;
      
    case State::DIRECT_TO_GOAL:
      // Check for obstacles - trigger escape at SAFE distance (earlier!)
      if (obstacles.front_distance < config_.safe_distance_m) {
        // Obstacle detected! Enter escape mode immediately
        transitionTo(State::VERTICAL_ESCAPE);
        escape_start_altitude_ = current_altitude;
        wp = computeEscapeWaypoint(current_pos, obstacles, dt);
      } else {
        wp = computeDirectWaypoint(current_pos, obstacles, dt);
      }
      break;
      
    case State::VERTICAL_ESCAPE:
      // STOP forward movement and climb until front is clear
      // IMPORTANT: Climb extra body_clearance_m because LiDAR is on top of drone!
      if (obstacles.front_distance > config_.safe_distance_m &&
          current_altitude > escape_start_altitude_ + config_.body_clearance_m + 1.0f) {
        // Front is clear AND we've climbed enough to clear with body
        transitionTo(State::DIRECT_TO_GOAL);
        wp = computeDirectWaypoint(current_pos, obstacles, dt);
      } else if (current_altitude >= config_.max_altitude_m - 0.5f) {
        // At max altitude but still blocked - try horizontal
        transitionTo(State::HORIZONTAL_AVOID);
        horizontal_avoid_direction_ = (obstacles.left_distance > obstacles.right_distance) ? -1 : 1;
        wp = computeAvoidWaypoint(current_pos, obstacles, dt);
      } else if (current_altitude - escape_start_altitude_ > 10.0f && 
                 obstacles.front_distance < config_.caution_distance_m) {
        // Climbed 10m but still blocked - obstacle is very tall, try horizontal
        transitionTo(State::HORIZONTAL_AVOID);
        horizontal_avoid_direction_ = (obstacles.left_distance > obstacles.right_distance) ? -1 : 1;
        wp = computeAvoidWaypoint(current_pos, obstacles, dt);
      } else {
        // Keep climbing - DO NOT move forward
        wp = computeEscapeWaypoint(current_pos, obstacles, dt);
      }
      break;
      
    case State::HORIZONTAL_AVOID:
      if (obstacles.front_distance > config_.safe_distance_m) {
        transitionTo(State::DIRECT_TO_GOAL);
        wp = computeDirectWaypoint(current_pos, obstacles, dt);
      } else {
        wp = computeAvoidWaypoint(current_pos, obstacles, dt);
      }
      break;
      
    case State::APPROACHING_GOAL:
    case State::GOAL_REACHED:
      wp = computeHoldWaypoint(mission_.goal);
      break;
      
    case State::HOLDING:
      wp = computeHoldWaypoint(current_pos);
      break;
  }
  
  wp.seq = waypoint_seq_++;
  return wp;
}

Waypoint CollisionAvoidance::computeClimbingWaypoint(const PositionNED& current_pos, 
                                                      const ObstacleInfo& obs, float dt) {
  Waypoint wp;
  wp.valid = true;
  wp.type = WaypointType::NORMAL;
  
  // Climb up
  float climb_delta = config_.climb_velocity_mps * dt;
  
  // Only move forward if no obstacle ahead
  float forward_speed = 0.0f;
  if (obs.front_distance > config_.safe_distance_m) {
    forward_speed = config_.slow_velocity_mps * 0.5f;
  }
  
  wp.position.n = current_pos.n + goal_direction_.x() * forward_speed * dt;
  wp.position.e = current_pos.e + goal_direction_.y() * forward_speed * dt;
  wp.position.d = current_pos.d - climb_delta;  // Negative = up
  
  // Clamp altitude
  if (wp.position.altitude() > config_.max_altitude_m) {
    wp.position.d = -config_.max_altitude_m;
  }
  
  // Face toward goal direction
  wp.yaw = std::atan2(goal_direction_.y(), goal_direction_.x());
  wp.yaw_valid = true;
  
  return wp;
}

Waypoint CollisionAvoidance::computeDirectWaypoint(const PositionNED& current_pos, 
                                                    const ObstacleInfo& obs, float dt) {
  Waypoint wp;
  wp.valid = true;
  wp.type = WaypointType::NORMAL;
  
  float current_alt = current_pos.altitude();
  
  // ==========================================================
  // ALTITUDE LOGIC - MOST IMPORTANT FOR SAFETY
  // Rule: NEVER descend if any obstacle is detected ahead!
  // ==========================================================
  
  // Check if obstacles are anywhere nearby (use 3x safe_distance for descent decisions)
  const float DESCENT_CLEAR_DISTANCE = config_.safe_distance_m * 3.0f;
  const float MIN_SAFE_BELOW_DISTANCE = 5.0f + config_.body_clearance_m;
  
  bool front_very_clear = (obs.front_distance > DESCENT_CLEAR_DISTANCE);
  bool below_clear = obs.down_valid && (obs.down_distance > MIN_SAFE_BELOW_DISTANCE);
  
  float target_alt = current_alt;  // Default: maintain current altitude
  
  if (front_very_clear && below_clear) {
    // Only descend when COMPLETELY clear - front AND below
    if (current_alt > mission_.cruise_altitude_m) {
      // Gradually descend to cruise altitude
      target_alt = current_alt - config_.climb_velocity_mps * dt * 0.3f;
      target_alt = std::max(target_alt, mission_.cruise_altitude_m);
    } else {
      // At or below cruise - maintain cruise
      target_alt = mission_.cruise_altitude_m;
    }
  } else if (obs.front_distance < config_.safe_distance_m * 1.5f) {
    // Obstacle detected approaching - start climbing slightly as precaution
    target_alt = current_alt + config_.climb_velocity_mps * dt * 0.5f;
  }
  // else: maintain current altitude (target_alt = current_alt)
  
  // ==========================================================
  // SPEED LOGIC - Slow down when approaching obstacles
  // ==========================================================
  float speed = config_.cruise_velocity_mps;
  
  if (obs.front_distance < config_.safe_distance_m) {
    // Within safe distance - slow down significantly
    float factor = (obs.front_distance - config_.critical_distance_m) / 
                   (config_.safe_distance_m - config_.critical_distance_m);
    factor = std::clamp(factor, 0.0f, 1.0f);
    speed = config_.slow_velocity_mps + factor * (config_.cruise_velocity_mps * 0.3f - config_.slow_velocity_mps);
    
    // If very close, stop completely
    if (obs.front_distance < config_.critical_distance_m) {
      speed = 0.0f;
    }
  } else if (obs.front_distance < config_.safe_distance_m * 1.5f) {
    // Approaching obstacle - reduce speed
    speed = config_.cruise_velocity_mps * 0.6f;
  }
  
  // Move toward goal
  wp.position.n = current_pos.n + goal_direction_.x() * speed * dt;
  wp.position.e = current_pos.e + goal_direction_.y() * speed * dt;
  wp.position.d = -target_alt;
  
  // Face toward goal direction
  wp.yaw = std::atan2(goal_direction_.y(), goal_direction_.x());
  wp.yaw_valid = true;
  
  return wp;
}

Waypoint CollisionAvoidance::computeEscapeWaypoint(const PositionNED& current_pos, 
                                                    const ObstacleInfo& obs, float dt) {
  Waypoint wp;
  wp.valid = true;
  wp.type = WaypointType::NORMAL;
  
  // PRIORITY: Go UP! Do NOT move forward!
  float climb_delta = config_.climb_velocity_mps * dt * 2.0f;  // Fast climb in emergency
  
  // Move BACKWARD slightly if very close to obstacle
  float backward_speed = 0.0f;
  if (obs.front_distance < config_.critical_distance_m) {
    backward_speed = config_.slow_velocity_mps * 0.5f;
  }
  
  wp.position.n = current_pos.n - goal_direction_.x() * backward_speed * dt;
  wp.position.e = current_pos.e - goal_direction_.y() * backward_speed * dt;
  wp.position.d = current_pos.d - climb_delta;
  
  // Clamp altitude
  if (wp.position.altitude() > config_.max_altitude_m) {
    wp.position.d = -config_.max_altitude_m;
  }
  
  // Keep facing goal direction
  wp.yaw = std::atan2(goal_direction_.y(), goal_direction_.x());
  wp.yaw_valid = true;
  
  return wp;
}

Waypoint CollisionAvoidance::computeAvoidWaypoint(const PositionNED& current_pos, 
                                                   const ObstacleInfo& obs, float dt) {
  Waypoint wp;
  wp.valid = true;
  wp.type = WaypointType::NORMAL;
  
  // Compute perpendicular direction
  Eigen::Vector2f slide_dir;
  if (horizontal_avoid_direction_ < 0) {
    // Left: rotate goal direction by +90 degrees
    slide_dir = Eigen::Vector2f(-goal_direction_.y(), goal_direction_.x());
  } else {
    // Right: rotate goal direction by -90 degrees
    slide_dir = Eigen::Vector2f(goal_direction_.y(), -goal_direction_.x());
  }
  
  // Check if slide direction is blocked
  float side_clearance = (horizontal_avoid_direction_ < 0) ? obs.left_distance : obs.right_distance;
  if (side_clearance < config_.critical_distance_m) {
    // Switch direction
    horizontal_avoid_direction_ *= -1;
    slide_dir = -slide_dir;
  }
  
  // Slide perpendicular - NO forward movement until clear
  float slide_speed = config_.slow_velocity_mps;
  float forward_speed = 0.0f;
  
  // Only add forward component if front is somewhat clear
  if (obs.front_distance > config_.caution_distance_m) {
    forward_speed = config_.slow_velocity_mps * 0.3f;
  }
  
  wp.position.n = current_pos.n + slide_dir.x() * slide_speed * dt + goal_direction_.x() * forward_speed * dt;
  wp.position.e = current_pos.e + slide_dir.y() * slide_speed * dt + goal_direction_.y() * forward_speed * dt;
  wp.position.d = current_pos.d;  // Maintain current altitude
  
  // Face the direction we're actually moving
  Eigen::Vector2f move_dir = slide_dir * slide_speed + goal_direction_ * forward_speed;
  if (move_dir.norm() > 0.01f) {
    wp.yaw = std::atan2(move_dir.y(), move_dir.x());
  } else {
    wp.yaw = std::atan2(goal_direction_.y(), goal_direction_.x());
  }
  wp.yaw_valid = true;
  
  return wp;
}

Waypoint CollisionAvoidance::computeHoldWaypoint(const PositionNED& pos) {
  Waypoint wp;
  wp.valid = true;
  wp.type = WaypointType::HOLD;
  wp.position = pos;
  return wp;
}

}  // namespace drone_path_planner
