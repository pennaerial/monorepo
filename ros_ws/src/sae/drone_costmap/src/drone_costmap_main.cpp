#include "drone_costmap/drone_costmap.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<DroneCostmap>();
  rclcpp::spin(node);

  rclcpp::shutdown();
  return 0;
}
