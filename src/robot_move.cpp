#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include "laserscan.hpp"
#include "movement.hpp"
#include <functional>
#include <memory>

using std::placeholders::_1;
using namespace std::chrono_literals;

// Bug0 state machine
// GO_STRAIGHT  : Move directly toward goal
// TURN         : Rotate to avoid obstacle
// FOLLOW_WALL  : Follow obstacle boundary
// GOAL_REACHED : Stop at goal
enum RobotState { GO_STRAIGHT, TURN, FOLLOW_WALL, GOAL_REACHED };

class Bug0 : public rclcpp::Node {
public:
  Bug0() : Node("Bug0"), state(GO_STRAIGHT) {
    // Navigation parameters
    this->declare_parameter("obs_dis", 0.7);
    this->declare_parameter("linear_gain", 0.5);
    this->declare_parameter("angular_gain", 1.0);
    this->declare_parameter("laser_range", 45);

    obs_dis = this->get_parameter("obs_dis").as_double();
    linear_gain = this->get_parameter("linear_gain").as_double();
    angular_gain = this->get_parameter("angular_gain").as_double();
    laser_range = this->get_parameter("laser_range").as_int();
    laser_.setLaserRange(laser_range);

    // TF listener used to obtain the goal position
    // relative to the robot frame
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Velocity command publisher
    publisher_ =
        this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    // Laser scan subscriber
    subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", 10, std::bind(&LaserScanData::scanCallback, &laser_, _1));
    // Main control loop (10 Hz)
    timer_ =
        this->create_wall_timer(100ms, std::bind(&Bug0::timer_callback, this));
  }

private:
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;

  // TF tools
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  geometry_msgs::msg::TransformStamped transform_;

  // Helper classes
  LaserScanData laser_;
  Movement movement_;

  RobotState state;

  // Navigation parameters
  double obs_dis, linear_gain, angular_gain;
  int laser_range;

  void timer_callback() {
    geometry_msgs::msg::Twist cmd;
    try {
      // Get goal position expressed in robot frame.
      // vx, vy represent the relative goal coordinates
      transform_ = tf_buffer_->lookupTransform("base_footprint", "goal_link",
                                               tf2::TimePointZero);
    } catch (tf2::TransformException &ex) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "%s",
                           ex.what());
      return;
    }
    double vx = transform_.transform.translation.x;
    double vy = transform_.transform.translation.y;

    // Goal reached condition
    if (movement_.goal_distance(vx, vy) < 0.1) {
      state = GOAL_REACHED;
    }

    // Print current state once per second
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                         "current_state: %d", state);

    switch (state) {
    case GO_STRAIGHT:
      // Move directly toward goal
      cmd = movement_.toward_goal(vx, vy, linear_gain, angular_gain);
      publisher_->publish(cmd);
      // Change state if obstacle detected
      state = (laser_.obstacle_front(obs_dis) ? TURN : GO_STRAIGHT);
      break;
    case TURN:
      // Rotate until front is clear
      cmd = movement_.turn(linear_gain, angular_gain);
      publisher_->publish(cmd);
      state = (laser_.obstacle_front(obs_dis) ? TURN : FOLLOW_WALL);
      break;
    case FOLLOW_WALL:
      // Follow obstacle boundary
      cmd = movement_.follow_wall(linear_gain, angular_gain);
      publisher_->publish(cmd);
      if (laser_.obstacle_front(obs_dis)) {
        // Obstacle ahead again
        state = TURN;
      } else {
        if (laser_.obstacle_right(obs_dis)) {
          // Keep following wall
          state = FOLLOW_WALL;
        } else {
          // Wall disappeared, try heading directly
          // toward the goal again
          state = GO_STRAIGHT;
        }
      }
      break;
    case GOAL_REACHED:
      // Stop robot permanently
      cmd = movement_.stop();
      publisher_->publish(cmd);
      RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                           "GOAL_REACHED");
      break;
    default:
      RCLCPP_WARN(this->get_logger(), "unknown state");
      break;
    }
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Bug0>());
  rclcpp::shutdown();
  return 0;
}