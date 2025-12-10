#include "drone_path_planner/lidar_processor.hpp"
#include <cmath>
#include <algorithm>

namespace drone_path_planner {

LidarProcessor::LidarProcessor() {
  distances_.fill(max_range_m_);
}

float LidarProcessor::normalizeAngle(float angle) {
  while (angle > M_PI) angle -= 2.0f * M_PI;
  while (angle < -M_PI) angle += 2.0f * M_PI;
  return angle;
}

void LidarProcessor::update(const px4_msgs::msg::ObstacleDistance& msg, float drone_heading) {
  drone_heading_ = drone_heading;
  angle_offset_rad_ = msg.angle_offset * M_PI / 180.0f;
  increment_rad_ = msg.increment * M_PI / 180.0f;
  min_range_m_ = msg.min_distance / 100.0f;
  max_range_m_ = msg.max_distance / 100.0f;
  
  valid_reading_count_ = 0;
  
  for (int i = 0; i < NUM_BINS; ++i) {
    uint16_t raw = msg.distances[i];
    if (raw > 0 && raw < 65535) {
      distances_[i] = static_cast<float>(raw) / 100.0f;  // cm to m
      valid_reading_count_++;
    } else {
      distances_[i] = max_range_m_;  // Invalid = max range (no obstacle)
    }
  }
  
  has_data_ = valid_reading_count_ > 0;
}

float LidarProcessor::binToWorldAngle(int bin) const {
  float body_angle = angle_offset_rad_ + bin * increment_rad_;
  return normalizeAngle(drone_heading_ + body_angle);
}

int LidarProcessor::worldAngleToBin(float world_angle_rad) const {
  float body_angle = normalizeAngle(world_angle_rad - drone_heading_);
  int bin = static_cast<int>((body_angle - angle_offset_rad_) / increment_rad_);
  // Wrap to valid range
  bin = ((bin % NUM_BINS) + NUM_BINS) % NUM_BINS;
  return bin;
}

float LidarProcessor::getDistanceAtBin(int bin) const {
  if (bin < 0 || bin >= NUM_BINS) return max_range_m_;
  return distances_[bin];
}

float LidarProcessor::getDistanceInDirection(float world_angle_rad, float sector_width_rad) const {
  if (!has_data_) return max_range_m_;
  
  float min_dist = max_range_m_;
  int half_bins = static_cast<int>(sector_width_rad / increment_rad_ / 2.0f);
  half_bins = std::max(1, half_bins);
  
  int center_bin = worldAngleToBin(world_angle_rad);
  
  for (int i = -half_bins; i <= half_bins; ++i) {
    int bin = (center_bin + i + NUM_BINS) % NUM_BINS;
    min_dist = std::min(min_dist, distances_[bin]);
  }
  
  return min_dist;
}

ObstacleInfo LidarProcessor::getObstacleInfo(float target_direction_rad) const {
  ObstacleInfo info;
  
  if (!has_data_) {
    info.detected = false;
    return info;
  }
  
  // Get distances in sectors relative to target direction
  float sector_width = M_PI / 4.0f;  // 45 degrees
  
  info.front_distance = getDistanceInDirection(target_direction_rad, sector_width);
  info.left_distance = getDistanceInDirection(normalizeAngle(target_direction_rad + M_PI_2), sector_width);
  info.right_distance = getDistanceInDirection(normalizeAngle(target_direction_rad - M_PI_2), sector_width);
  info.rear_distance = getDistanceInDirection(normalizeAngle(target_direction_rad + M_PI), sector_width);
  
  // Find closest obstacle overall
  auto [closest_dist, closest_angle] = getClosestObstacle();
  info.distance_m = closest_dist;
  info.angle_rad = closest_angle;
  info.detected = closest_dist < max_range_m_ - 0.1f;
  
  return info;
}

std::pair<float, float> LidarProcessor::getClosestObstacle() const {
  float min_dist = max_range_m_;
  int min_bin = 0;
  
  for (int i = 0; i < NUM_BINS; ++i) {
    if (distances_[i] < min_dist) {
      min_dist = distances_[i];
      min_bin = i;
    }
  }
  
  float angle = binToWorldAngle(min_bin);
  return {min_dist, angle};
}

bool LidarProcessor::hasObstacleWithin(float distance_m) const {
  if (!has_data_) return false;
  
  for (int i = 0; i < NUM_BINS; ++i) {
    if (distances_[i] < distance_m) {
      return true;
    }
  }
  return false;
}

}  // namespace drone_path_planner

