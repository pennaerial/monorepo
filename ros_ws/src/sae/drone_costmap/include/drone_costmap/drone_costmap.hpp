#pragma once

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>

///Class to read in drone pose and create a costmap based off of that
class DroneCostmap : public rclcpp::Node
{
public:
  DroneCostmap();

private:
  void drone_pose_callback(
      geometry_msgs::msg::PoseStamped::SharedPtr msg);

  void publish_costmap();

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_subscriber_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_publisher_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr display_costmap_publisher_;

  geometry_msgs::msg::PoseStamped drone_pose_;
  bool has_drone_pose_ = false;

  double drone_length_;
  double drone_width_;
  double safety_margin_;

  double resolution_;
  double map_width_;
  double map_height_;
  double origin_x_;
  double origin_y_;
};