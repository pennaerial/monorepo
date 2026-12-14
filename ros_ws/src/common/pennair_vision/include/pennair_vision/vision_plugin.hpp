#pragma once

#include <rclcpp/node.hpp>
#include <string>

namespace pennair_vision
{

class VisionPlugin
{
public:
  virtual ~VisionPlugin() = default;

  /// Initialize plugin with a ROS node, camera topic and the named instance from its preset parameters
  virtual void initialize(rclcpp::Node& node, const std::string& camera_topic, const std::string& name) = 0;

  virtual void start() = 0;

protected:
  static std::string plugin_namespace(const std::string& name)
  {
    return "plugins." + name + ".params";
  }
};

}  // namespace pennair_vision
