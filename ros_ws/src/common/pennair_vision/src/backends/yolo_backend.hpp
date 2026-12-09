#pragma once

#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "pennair_vision/yolo_mine_detector_parameters.hpp"
#include "pennair_vision/yolo_postprocess.hpp"
#include "rclcpp/node.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace pennair_vision
{

class DetectionBackend
{
public:
  virtual ~DetectionBackend() = default;

  /// Runs on the borrowed frame and returns boxes in its pixel coordinates. An empty optional indicates failure.
  virtual std::optional<std::vector<Detection>>
  detect(const sensor_msgs::msg::Image& image, float conf_threshold, float iou_threshold) = 0;
};

std::unique_ptr<DetectionBackend> make_ncnn_backend(rclcpp::Node& node, const Params& params);
std::unique_ptr<DetectionBackend> make_hailo_backend(rclcpp::Node& node, const Params& params);

inline std::filesystem::path resolve_model_path(const std::string& filename, const std::string& model_root)
{
  const std::filesystem::path path(filename);
  if (path.empty() || path.is_absolute()) {
    return path;
  }
  if (!model_root.empty()) {
    return std::filesystem::path(model_root) / path;
  }
  return std::filesystem::path(ament_index_cpp::get_package_share_directory("pennair_vision")) / "models" / path;
}

}  // namespace pennair_vision
