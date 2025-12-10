#pragma once

#include "drone_path_planner/types.hpp"
#include <px4_msgs/msg/obstacle_distance.hpp>
#include <Eigen/Core>
#include <array>

namespace drone_path_planner {

/**
 * @brief Processes raw LiDAR data into usable obstacle information
 * 
 * Handles:
 * - Converting raw distance bins to structured obstacle data
 * - Filtering and smoothing readings
 * - Computing sector distances (front, left, right, rear)
 * - Detecting closest obstacles
 */
class LidarProcessor {
public:
  static constexpr int NUM_BINS = 72;
  static constexpr float DEG_PER_BIN = 5.0f;
  
  LidarProcessor();
  
  /**
   * @brief Process new LiDAR message
   * @param msg The ObstacleDistance message from PX4
   * @param drone_heading Current drone heading (radians, NED)
   */
  void update(const px4_msgs::msg::ObstacleDistance& msg, float drone_heading);
  
  /**
   * @brief Get obstacle info relative to a target direction
   * @param target_direction_rad Direction to analyze (world frame, radians)
   * @return ObstacleInfo struct with distances in each sector
   */
  ObstacleInfo getObstacleInfo(float target_direction_rad) const;
  
  /**
   * @brief Get distance in a specific world direction
   * @param world_angle_rad Direction to check (world frame, radians)
   * @param sector_width_rad Width of sector to check (radians)
   * @return Minimum distance in that sector
   */
  float getDistanceInDirection(float world_angle_rad, float sector_width_rad = M_PI/4.0f) const;
  
  /**
   * @brief Get the closest obstacle overall
   * @return Distance and angle of closest obstacle
   */
  std::pair<float, float> getClosestObstacle() const;
  
  /**
   * @brief Check if any obstacle is within critical distance
   */
  bool hasObstacleWithin(float distance_m) const;
  
  /**
   * @brief Get raw distance at specific bin
   */
  float getDistanceAtBin(int bin) const;
  
  /**
   * @brief Check if we have valid LiDAR data
   */
  bool hasValidData() const { return has_data_; }
  
  /**
   * @brief Get number of valid readings in last scan
   */
  int getValidReadingCount() const { return valid_reading_count_; }

private:
  // Raw data
  std::array<float, NUM_BINS> distances_;  // Processed distances (meters)
  float angle_offset_rad_ = 0.0f;
  float increment_rad_ = 0.0f;
  float drone_heading_ = 0.0f;
  
  bool has_data_ = false;
  int valid_reading_count_ = 0;
  
  // Min/max range from sensor
  float min_range_m_ = 0.1f;
  float max_range_m_ = 30.0f;
  
  // Convert bin index to world angle
  float binToWorldAngle(int bin) const;
  
  // Convert world angle to bin index
  int worldAngleToBin(float world_angle_rad) const;
  
  // Normalize angle to [-PI, PI]
  static float normalizeAngle(float angle);
};

}  // namespace drone_path_planner

