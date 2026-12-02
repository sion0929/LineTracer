#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "line_follower_control/local/local_path_controller_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<line_follower_control::local::LocalPathControllerNode>();
  // stop the robot when the node goes down (Ctrl-C, launch shutdown), before the context closes
  rclcpp::contexts::get_global_default_context()->add_pre_shutdown_callback(
    [node]() {node->publish_stop();});
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
