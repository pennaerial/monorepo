#include "drone_costmap/drone_costmap.hpp"

#include <cmath>
#include <functional>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

DroneCostmap::DroneCostmap()
    : rclcpp::Node("drone_costmap")
{
  drone_length_ = declare_parameter("drone_length", 0.6);
  drone_width_ = declare_parameter("drone_width", 0.3);
  safety_margin_ = declare_parameter("safety_margin", 0.2);

  resolution_ = declare_parameter("resolution", 0.1);
  map_width_ = declare_parameter("map_width", 10.0);
  map_height_ = declare_parameter("map_height", 10.0);
  origin_x_ = declare_parameter("origin_x", -5.0);
  origin_y_ = declare_parameter("origin_y", -5.0);

  rclcpp::QoS qos(1);
  qos.reliable().transient_local();

  costmap_publisher_ =
      create_publisher<nav_msgs::msg::OccupancyGrid>("/costmap", qos);

  display_costmap_publisher_ =
    create_publisher<nav_msgs::msg::OccupancyGrid>(
        "/costmap_display",
        rclcpp::QoS(1).reliable().transient_local()
    );

  pose_subscriber_ =
      create_subscription<geometry_msgs::msg::PoseStamped>(
          "/drone_pose",
          10,
          std::bind(
              &DroneCostmap::drone_pose_callback,
              this,
              std::placeholders::_1));

  RCLCPP_INFO(get_logger(), "Drone costmap initialized");
}

void DroneCostmap::drone_pose_callback(
    geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  if (msg->header.frame_id != "world") {
    RCLCPP_WARN(
        get_logger(),
        "Expected drone pose in world frame, received '%s'",
        msg->header.frame_id.c_str());
    return;
  }

  drone_pose_ = *msg;
  has_drone_pose_ = true;

  publish_costmap();
}

void DroneCostmap::publish_costmap()
{
  if (!has_drone_pose_) {
    return;
  }

  nav_msgs::msg::OccupancyGrid grid;

  grid.header.stamp = now();
  grid.header.frame_id = "world";

  grid.info.resolution = resolution_;
  grid.info.width = static_cast<uint32_t>(
      std::ceil(map_width_ / resolution_));
  grid.info.height = static_cast<uint32_t>(
      std::ceil(map_height_ / resolution_));

  grid.info.origin.position.x = origin_x_;
  grid.info.origin.position.y = origin_y_;
  grid.info.origin.orientation.w = 1.0;

  grid.data.assign(grid.info.width * grid.info.height, 0);

  const auto& position = drone_pose_.pose.position;
  const auto& rotation = drone_pose_.pose.orientation;

  tf2::Quaternion quaternion(
      rotation.x, rotation.y, rotation.z, rotation.w);

  double roll, pitch, yaw;
  tf2::Matrix3x3(quaternion).getRPY(roll, pitch, yaw);

  const double cos_yaw = std::cos(yaw);
  const double sin_yaw = std::sin(yaw);

  const double half_length = drone_length_ / 2.0 + safety_margin_;
  const double half_width = drone_width_ / 2.0 + safety_margin_;

  for (uint32_t row = 0; row < grid.info.height; ++row) {
    for (uint32_t col = 0; col < grid.info.width; ++col) {

      const double world_x =
          origin_x_ + (col + 0.5) * resolution_;
      const double world_y =
          origin_y_ + (row + 0.5) * resolution_;

      const double dx = world_x - position.x;
      const double dy = world_y - position.y;

      // Transform world coordinates into drone-local coordinates.
      const double local_x = cos_yaw * dx + sin_yaw * dy;
      const double local_y = -sin_yaw * dx + cos_yaw * dy;

      if (std::abs(local_x) <= half_length &&
          std::abs(local_y) <= half_width) {
        grid.data[row * grid.info.width + col] = 100;
      }
    }
  }

  // Publish the original costmap for A*.
  costmap_publisher_->publish(grid);

  // Publish a visually corrected copy for Foxglove.
  auto display_grid = grid;
  display_grid.info.origin.position.y -= 1.5;
  display_costmap_publisher_->publish(display_grid);
}