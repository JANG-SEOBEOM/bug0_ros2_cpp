#include "movement.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include <cmath>

// Move robot toward the goal frame
geometry_msgs::msg::Twist Movement::toward_goal(double vx, double vy,
                                                double linear_gain,
                                                double angular_gain) {
  geometry_msgs::msg::Twist cmd;

  // Compute control commands
  double linear = linear_gain;
  double angular = angular_gain * atan2(vy, vx);

  // Create velocity command message
  cmd.linear.x = linear;
  cmd.angular.z = angular;

  return cmd;
}

// Rotate robot to avoid obstacle
geometry_msgs::msg::Twist Movement::turn(double linear_gain,
                                         double angular_gain) {
  geometry_msgs::msg::Twist cmd;

  // Compute control commands
  double linear = 0.0;
  double angular = angular_gain;

  // Create velocity command message
  cmd.linear.x = linear;
  cmd.angular.z = angular;

  return cmd;
}

// Move along obstacle boundary
geometry_msgs::msg::Twist Movement::follow_wall(double linear_gain,
                                                double angular_gain) {
  geometry_msgs::msg::Twist cmd;

  // Compute control commands
  double linear = linear_gain;
  double angular = 0.0;

  // Create velocity command message
  cmd.linear.x = linear;
  cmd.angular.z = angular;

  return cmd;
}

// Stop robot motion
geometry_msgs::msg::Twist Movement::stop() {
  geometry_msgs::msg::Twist cmd;

  // Compute control commands
  double linear = 0.0;
  double angular = 0.0;

  // Create velocity command message
  cmd.linear.x = linear;
  cmd.angular.z = angular;

  return cmd;
}

// Compute Euclidean distance to goal
double Movement::goal_distance(double vx, double vy) {
  double goal_distance = sqrt(std::pow(vx, 2) + std::pow(vy, 2));
  return goal_distance;
}