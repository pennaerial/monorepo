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

  /// Processes one borrowed rgb8 frame synchronously. Serialize calls per instance.
  /// The frame must match the model's input width, with height in [1, width]. Row padding is allowed.
  /// Returns boxes in the frame's pixel coordinates filtered by conf_threshold. Backends that use
  /// non-maximum suppression also apply iou_threshold.
  /// An empty vector means success with no detections. std::nullopt means the frame could not be processed.
  virtual std::optional<std::vector<Detection>>
  detect(const sensor_msgs::msg::Image& image, float conf_threshold, float iou_threshold) = 0;
};

std::unique_ptr<DetectionBackend> make_ncnn_backend(rclcpp::Node& node, const Params& params);
std::unique_ptr<DetectionBackend> make_hailo_backend(rclcpp::Node& node, const Params& params);

inline std::filesystem::path resolve_model_path(const std::string& filename)
{
  const std::filesystem::path path(filename);
  if (path.empty() || path.is_absolute()) {
    return path;
  }
  return std::filesystem::path(ament_index_cpp::get_package_share_directory("pennair_vision")) / "models" / path;
}

}  // namespace pennair_vision
