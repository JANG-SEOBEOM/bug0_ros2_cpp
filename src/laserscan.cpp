#include "laserscan.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

#include <cmath>
#include <limits>

// initialize properties
LaserScanData::LaserScanData() {
  // Minimum detected distance in front of the robot
  this->min_distance_front = std::numeric_limits<double>::infinity();

  // Minimum detected distance on the right side of the robot
  this->min_distance_right = std::numeric_limits<double>::infinity();

  // Number of laser scan indices used for obstacle detection
  this->laser_range_index = 45;
}

// Callback function for processing laser scan data
void LaserScanData::scanCallback(
    const sensor_msgs::msg::LaserScan::SharedPtr scanMessage) {
  // Reset minimum distances every callback
  this->min_distance_front = std::numeric_limits<double>::infinity();
  this->min_distance_right = std::numeric_limits<double>::infinity();

  // Search minimum distance in front region
  for (int i = 180 - this->laser_range_index; i < 180 + this->laser_range_index;
       i++) {
    double range = scanMessage->ranges[i];

    // Ignore invalid values such as inf or nan
    if (std::isfinite(range) && range < this->min_distance_front) {
      this->min_distance_front = range;
    }
  }

  // Search minimum distance on the right side
  for (int i = 90 - this->laser_range_index; i < 90 + this->laser_range_index;
       i++) {
    double range = scanMessage->ranges[i];

    // Ignore invalid values such as inf or nan
    if (std::isfinite(range) && range < this->min_distance_right) {
      this->min_distance_right = range;
    }
  }
}

// Check if obstacle exists in front
bool LaserScanData::obstacle_front(double obs_dis) {
  return this->min_distance_front < obs_dis;
}

// Check if obstacle exists on the right side
bool LaserScanData::obstacle_right(double obs_dis) {
  return this->min_distance_right < obs_dis;
}

// Set laser scan index range
void LaserScanData::setLaserRange(int laser_range) {
  this->laser_range_index = laser_range;
}
