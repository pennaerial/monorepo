#pragma once

#include <cstdint>
#include <rclcpp/rclcpp.hpp>

#include "pennair_vision/lazy_camera_publisher.hpp"
#include "std_msgs/msg/int32.hpp"

namespace pennair_vision
{

class BasicVision : public LazyCameraPublisher<std_msgs::msg::Int32>
{
public:
  void initialize(rclcpp::Node& node, const std::string& camera_topic, const std::string& name) override;

  /// See LazyCameraPublisher
  ProcessResult<std_msgs::msg::Int32> process(const CameraImage& image, const CameraInfo& info, bool generate_debug)
      override;

private:
  std::uint32_t count_{0};
};

};  // namespace pennair_vision
