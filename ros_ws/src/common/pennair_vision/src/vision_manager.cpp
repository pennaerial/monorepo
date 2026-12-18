#include "pennair_vision/vision_manager.hpp"

#include <utility>

#include "rclcpp_components/register_node_macro.hpp"

namespace pennair_vision
{

VisionManager::VisionManager(const rclcpp::NodeOptions& options)
    : rclcpp::Node("vision_manager", options), plugin_loader_("pennair_vision", "pennair_vision::VisionPlugin")
{
  param_listener_ = std::make_shared<vision_manager::ParamListener>(this);
  params_ = param_listener_->get_params();  // initialize params
}

void VisionManager::init_plugins()
{
  if (params_.plugin_names.empty()) {
    RCLCPP_WARN(get_logger(), "No plugins specified at startup!");
  }

  // initialize each plugin using their unique params
  for (const auto& name : params_.plugin_names) {
    const auto& type = params_.plugins.plugin_names_map.at(name).type;
    try {
      RCLCPP_DEBUG(get_logger(), "Initializing plugin %s (%s)", name.c_str(), type.c_str());
      auto plugin = plugin_loader_.createUniqueInstance(type);
      plugin->initialize(*this, params_.camera_topic, name);
      plugin_map_[name].plugin_instance_ = std::move(plugin);
    } catch (const pluginlib::PluginlibException& ex) {
      // TODO: add better error handling for plugins that don't exist or fail to initialize
      RCLCPP_ERROR(get_logger(), "Failed to create plugin %s (%s): %s", name.c_str(), type.c_str(), ex.what());
    }
  }
}

}  // namespace pennair_vision

namespace rclcpp_components
{

template <>
class NodeFactoryTemplate<pennair_vision::VisionManager> : public NodeFactory
{
public:
  NodeInstanceWrapper create_node_instance(const rclcpp::NodeOptions& options) override
  {
    auto node = std::make_shared<pennair_vision::VisionManager>(options);
    node->init_plugins();

    return NodeInstanceWrapper(node, [](const std::shared_ptr<void>& instance) {
      return std::static_pointer_cast<pennair_vision::VisionManager>(instance)->get_node_base_interface();
    });
  }
};

}  // namespace rclcpp_components

RCLCPP_COMPONENTS_REGISTER_NODE(pennair_vision::VisionManager)
