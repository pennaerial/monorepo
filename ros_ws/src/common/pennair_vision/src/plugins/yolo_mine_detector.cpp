#include "pennair_vision/plugins/yolo_mine_detector.hpp"

#include <algorithm>
#include <array>
#include <cstdio>
#include <opencv2/imgproc.hpp>

#include "backends/yolo_backend.hpp"
#include "pennair_vision/vision_plugin.hpp"

namespace pennair_vision
{

namespace
{

constexpr auto kStatsPeriod = std::chrono::seconds(5);

cv::Scalar class_color(int class_id)
{
  static constexpr std::array<std::array<int, 3>, 6> kPalette{
      {{0, 0, 255}, {0, 255, 0}, {255, 0, 0}, {0, 255, 255}, {255, 0, 255}, {255, 255, 0}}
  };
  const auto& c = kPalette[static_cast<std::size_t>(class_id) % kPalette.size()];
  return cv::Scalar(c[0], c[1], c[2]);
}

}  // namespace

YoloMineDetector::YoloMineDetector() : LazyCameraPublisher("yolo") {}

YoloMineDetector::~YoloMineDetector() = default;

void YoloMineDetector::initialize(
    rclcpp::Node& node,
    const std::string& camera_topic,
    std::optional<double> debug_image_rate
)
{
  const auto logger = node.get_logger();
  try {
    // parameters live under yolo_mine_detector.* on the VisionManager node
    param_listener_ =
        std::make_shared<ParamListener>(node.get_node_parameters_interface(), logger, "yolo_mine_detector.");
    params_ = param_listener_->get_params();
  } catch (const std::exception& ex) {
    RCLCPP_ERROR(logger, "YoloMineDetector: invalid parameters, plugin disabled: %s", ex.what());
    return;
  }

  if (params_.backend == "hailo") {
    /// gate based on dependencies
#ifdef PENNAIR_VISION_HAS_HAILORT
    backend_ = make_hailo_backend(node, params_);
#else
    RCLCPP_ERROR(logger, "YoloMineDetector: this build has no HailoRT support");
#endif
  } else {
#ifdef PENNAIR_VISION_HAS_NCNN
    backend_ = make_ncnn_backend(node, params_);
#else
    RCLCPP_ERROR(logger, "YoloMineDetector: this build has no NCNN support");
#endif
  }
  if (!backend_) {
    return;
  }

  LazyCameraPublisher::initialize(node, camera_topic, debug_image_rate);
  RCLCPP_INFO(
      logger, "YoloMineDetector: loaded %s (%s, input %ld px)", params_.model.path.c_str(), params_.backend.c_str(),
      static_cast<long>(params_.model.input_size)
  );
}

ProcessResult<vision_msgs::msg::Detection2DArray>
YoloMineDetector::process(const CameraImage& image, const CameraInfo& /* info */, bool generate_debug)
{
  const auto start = std::chrono::steady_clock::now();
  if (param_listener_->is_old(params_)) {
    params_ = param_listener_->get_params();  // picks up runtime threshold changes
  }

  ProcessResult<vision_msgs::msg::Detection2DArray> result;
  result.message.header = image->header;  // stamp and frame_id of the exact frame these detections came from

  const auto detections =
      backend_->detect(*image, static_cast<float>(params_.conf_threshold), static_cast<float>(params_.iou_threshold));
  if (!detections) {
    return result;
  }

  result.message.detections.reserve(detections->size());
  for (const Detection& d : *detections) {
    vision_msgs::msg::Detection2D& detection = result.message.detections.emplace_back();
    detection.header = result.message.header;
    vision_msgs::msg::BoundingBox2D& bbox = detection.bbox;
    bbox.size_x = d.box.x_max - d.box.x_min;
    bbox.size_y = d.box.y_max - d.box.y_min;
    bbox.center.position.x = d.box.x_min + bbox.size_x / 2.0;
    bbox.center.position.y = d.box.y_min + bbox.size_y / 2.0;

    vision_msgs::msg::ObjectHypothesis& hypothesis = detection.results.emplace_back().hypothesis;
    hypothesis.class_id = std::to_string(d.class_id);
    hypothesis.score = d.score;
  }

  if (generate_debug) {
    result.debug_image = annotate(image, *detections);
  }
  record_timing(std::chrono::steady_clock::now() - start);
  return result;
}

cv::Mat YoloMineDetector::annotate(const CameraImage& image, const std::vector<Detection>& detections) const
{
  cv_bridge::CvImagePtr canvas;
  try {
    // Copy needed: the camera buffer is shared with other subscribers and must not be drawn on.
    canvas = cv_bridge::toCvCopy(image, sensor_msgs::image_encodings::BGR8);
  } catch (const cv_bridge::Exception& ex) {
    RCLCPP_ERROR_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 5000, "YoloMineDetector: cannot draw on %s image: %s",
        image->encoding.c_str(), ex.what()
    );
    return {};
  }

  const auto& class_labels = params_.model.class_labels;
  for (const Detection& d : detections) {
    const cv::Scalar color = class_color(d.class_id);
    const cv::Point top_left(static_cast<int>(d.box.x_min), static_cast<int>(d.box.y_min));
    const cv::Point bottom_right(static_cast<int>(d.box.x_max), static_cast<int>(d.box.y_max));
    cv::rectangle(canvas->image, top_left, bottom_right, color, 2);

    const std::string name = d.class_id >= 0 && static_cast<std::size_t>(d.class_id) < class_labels.size()
                                 ? class_labels[static_cast<std::size_t>(d.class_id)]
                                 : std::to_string(d.class_id);
    char text[128];
    std::snprintf(text, sizeof(text), "%s %.2f", name.c_str(), d.score);
    int baseline = 0;
    const cv::Size size = cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, 0.5, 1, &baseline);
    const cv::Point label_origin(top_left.x, std::max(top_left.y, size.height + baseline));
    cv::rectangle(
        canvas->image, label_origin + cv::Point(0, baseline), label_origin + cv::Point(size.width, -size.height), color,
        cv::FILLED
    );
    cv::putText(canvas->image, text, label_origin, cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 0), 1);
  }
  return canvas->image;
}

void YoloMineDetector::record_timing(std::chrono::duration<double, std::milli> total)
{
  ++stats_frames_;
  stats_total_ms_ += total.count();
  const auto now = std::chrono::steady_clock::now();
  const std::chrono::duration<double> elapsed = now - stats_start_;
  if (elapsed < kStatsPeriod) {
    return;
  }
  RCLCPP_INFO(
      node_->get_logger(), "YoloMineDetector: %.1f frames/s processed, total %.1f ms per frame",
      stats_frames_ / elapsed.count(), stats_total_ms_ / stats_frames_
  );
  stats_start_ = now;
  stats_frames_ = 0;
  stats_total_ms_ = 0.0;
}

};  // namespace pennair_vision

#include <pluginlib/class_list_macros.hpp>
// export as a VisionPlugin
PLUGINLIB_EXPORT_CLASS(pennair_vision::YoloMineDetector, pennair_vision::VisionPlugin)
