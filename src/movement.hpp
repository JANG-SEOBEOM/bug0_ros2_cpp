#ifndef MOVEMENT_HPP
#define MOVEMENT_HPP

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"

class Movement {
public:
  // Move robot toward the goal frame
  geometry_msgs::msg::Twist
  toward_goal(double vx, double vy, double linear_gain, double angular_gain);

  // Rotate robot to avoid front obstacle
  geometry_msgs::msg::Twist turn(double linear_gain, double angular_gain);

  // Follow obstacle boundary
  geometry_msgs::msg::Twist follow_wall(double linear_gain,
                                        double angular_gain);

  // Stop robot motion
  geometry_msgs::msg::Twist stop();

  // Calculate distance between robot and goal
  double goal_distance(double vx, double vy);
};

#endif