#include <rclcpp/rclcpp.hpp>
#include "drone_path_planner/path_planner_node.hpp"

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  
  auto node = std::make_shared<drone_path_planner::PathPlannerNode>();
  
  RCLCPP_INFO(node->get_logger(), "Drone Path Planner node started");
  
  rclcpp::spin(node);
  rclcpp::shutdown();
  
  return 0;
}

