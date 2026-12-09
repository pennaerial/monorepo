#pragma once

#include <chrono>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>

#include "pennair_vision/lazy_camera_publisher.hpp"
#include "pennair_vision/yolo_mine_detector_parameters.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"

namespace pennair_vision
{

class DetectionBackend;
struct Detection;

/// Runs Ultralytics YOLO26 NCNN detection on camera frames.
/// Detections for every processed frame go to cv/yolo/result in source-image pixels.
/// Debug images show the detections from the same inference and are limited by debug_image_rate.
/// Inference runs synchronously in process(): the camera subscription keeps only the newest frame, so when inference is
/// slower than the camera, stale frames are dropped rather than queued.
class YoloMineDetector : public LazyCameraPublisher<vision_msgs::msg::Detection2DArray>
{
public:
  YoloMineDetector();
  ~YoloMineDetector() override;

  /// Loads parameters and the model, then starts the camera subscription. If loading fails, logs an error and stays
  /// inactive so the other plugins keep running.
  void initialize(rclcpp::Node& node, const std::string& camera_topic, std::optional<double> debug_image_rate) override;

  /// See LazyCameraPublisher
  ProcessResult<vision_msgs::msg::Detection2DArray>
  process(const CameraImage& image, const CameraInfo& info, bool generate_debug) override;

private:
  /// Draws detections on a BGR copy of the frame.
  cv::Mat annotate(const CameraImage& image, const std::vector<Detection>& detections) const;
  /// Logs processed frames per second and average processing time.
  void record_timing(std::chrono::duration<double, std::milli> total);

  std::shared_ptr<ParamListener> param_listener_;
  Params params_;
  std::unique_ptr<DetectionBackend> backend_;

  // throughput statistics, reset every log period
  std::chrono::steady_clock::time_point stats_start_{std::chrono::steady_clock::now()};
  int stats_frames_{0};
  double stats_total_ms_{0.0};
};

};  // namespace pennair_vision
