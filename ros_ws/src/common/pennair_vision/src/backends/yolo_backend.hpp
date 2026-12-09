#pragma once

#include <memory>
#include <optional>
#include <vector>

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

}  // namespace pennair_vision
