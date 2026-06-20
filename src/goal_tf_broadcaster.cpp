#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include <chrono>
#include <memory>
#include <string>

using namespace std::chrono_literals;

struct Goal_Position {
  double x;
  double y;
};

class goal_tf_broadcaster : public rclcpp::Node {
public:
  goal_tf_broadcaster() : Node("goal_tf_broadcaster") {
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    goal.x = -8.0;
    goal.y = 2.0;
    timer_ = this->create_wall_timer(
        100ms, std::bind(&goal_tf_broadcaster::broadcast, this));
  }

private:
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
  Goal_Position goal;

  void broadcast() {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = this->get_clock()->now();
    transform.header.frame_id = "odom";
    transform.child_frame_id = "goal_link";

    transform.transform.translation.x = goal.x;
    transform.transform.translation.y = goal.y;
    transform.transform.translation.z = 0.0;

    transform.transform.rotation.x = 0.0;
    transform.transform.rotation.y = 0.0;
    transform.transform.rotation.z = 0.0;
    transform.transform.rotation.w = 1.0;

    tf_broadcaster_->sendTransform(transform);
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<goal_tf_broadcaster>());
  rclcpp::shutdown();
  return 0;
}