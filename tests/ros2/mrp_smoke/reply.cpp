#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

// NOLINTNEXTLINE(bugprone-exception-escape): ROS startup failures are fatal for this smoke process.
int main(int argc, char** argv) {
  using Message = std_msgs::msg::String;
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("mrp_cpp_reply");
  auto publisher = node->create_publisher<Message>("reply", 1);
  auto subscription =
      node->create_subscription<Message>("request", 1, [publisher](const Message& request) {
        Message reply;
        reply.data = "cpp17:" + request.data;
        publisher->publish(reply);
      });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
