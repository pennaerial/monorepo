#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <opencv2/imgproc.hpp>
#include <string>
#include <utility>

#include "hailo/hailort.hpp"
#include "sensor_msgs/image_encodings.hpp"
#include "yolo_backend.hpp"

namespace pennair_vision
{

namespace
{

constexpr std::array kStrides{8, 16, 32};
constexpr std::size_t kMaxDetections = 100;
constexpr std::uint32_t kRgbChannels = 3;
constexpr int kPadValue = 114;

struct OutputScale {
  int stride;
  std::vector<float> boxes;
  std::vector<float> logits;
};

class HailoBackend final : public DetectionBackend
{
public:
  HailoBackend(rclcpp::Node& node, int input_size) : node_(node), input_size_(input_size) {}

  bool load_model(const std::filesystem::path& path);
  std::optional<std::vector<Detection>>
  detect(const sensor_msgs::msg::Image& image, float conf_threshold, float /*iou_threshold*/) override;

private:
  bool bind_streams();
  std::optional<cv::Rect> prepare_input(const sensor_msgs::msg::Image& image);
  bool report_error(const char* operation, hailo_status status) const;

  rclcpp::Node& node_;
  int input_size_;
  std::unique_ptr<hailort::VDevice> device_;
  std::shared_ptr<hailort::ConfiguredNetworkGroup> network_group_;
  std::vector<std::uint8_t> input_;
  std::array<OutputScale, kStrides.size()> scales_{
      OutputScale{kStrides[0], {}, {}}, OutputScale{kStrides[1], {}, {}}, OutputScale{kStrides[2], {}, {}}
  };
  std::map<std::string, hailort::MemoryView> input_views_;
  std::map<std::string, hailort::MemoryView> output_views_;
  std::optional<hailort::InferVStreams> pipeline_;
};

bool HailoBackend::report_error(const char* operation, hailo_status status) const
{
  RCLCPP_ERROR(
      node_.get_logger(), "YoloMineDetector: HailoRT %s failed: %s", operation, hailo_get_status_message(status)
  );
  return false;
}

bool HailoBackend::load_model(const std::filesystem::path& path)
{
  auto hef = hailort::Hef::create(path.string());
  if (!hef) {
    RCLCPP_ERROR(
        node_.get_logger(), "YoloMineDetector: could not load Hailo HEF %s: %s", path.c_str(),
        hailo_get_status_message(hef.status())
    );
    return false;
  }
  auto device = hailort::VDevice::create();
  if (!device) {
    return report_error("device creation", device.status());
  }
  device_ = std::move(device.value());

  auto groups = device_->configure(hef.value());
  if (!groups) {
    return report_error("network configuration", groups.status());
  }
  if (groups->size() != 1) {
    RCLCPP_ERROR(node_.get_logger(), "YoloMineDetector: expected one Hailo network group");
    return false;
  }
  network_group_ = std::move(groups->front());

  auto input_params = network_group_->make_input_vstream_params(
      {}, HAILO_FORMAT_TYPE_UINT8, HAILO_DEFAULT_VSTREAM_TIMEOUT_MS, HAILO_DEFAULT_VSTREAM_QUEUE_SIZE
  );
  if (!input_params) {
    return report_error("input stream setup", input_params.status());
  }
  auto output_params = network_group_->make_output_vstream_params(
      {}, HAILO_FORMAT_TYPE_FLOAT32, HAILO_DEFAULT_VSTREAM_TIMEOUT_MS, HAILO_DEFAULT_VSTREAM_QUEUE_SIZE
  );
  if (!output_params) {
    return report_error("output stream setup", output_params.status());
  }
  for (auto& entry : input_params.value()) {
    entry.second.user_buffer_format.order = HAILO_FORMAT_ORDER_NHWC;
  }
  for (auto& entry : output_params.value()) {
    entry.second.user_buffer_format.order = HAILO_FORMAT_ORDER_NHWC;
  }

  auto pipeline = hailort::InferVStreams::create(*network_group_, input_params.value(), output_params.value());
  if (!pipeline) {
    return report_error("inference pipeline creation", pipeline.status());
  }
  pipeline_.emplace(std::move(pipeline.value()));
  return bind_streams();
}

bool HailoBackend::bind_streams()
{
  const auto inputs = pipeline_->get_input_vstreams();
  const auto outputs = pipeline_->get_output_vstreams();
  if (inputs.size() != 1 || outputs.size() != 2 * scales_.size()) {
    RCLCPP_ERROR(node_.get_logger(), "YoloMineDetector: expected one Hailo input and six outputs");
    return false;
  }

  const auto& input = inputs.front().get();
  const auto& input_shape = input.get_info().shape;
  const auto size = static_cast<std::uint32_t>(input_size_);
  const auto input_bytes = static_cast<std::size_t>(size) * size * kRgbChannels;
  if (input_shape.width != size || input_shape.height != size || input_shape.features != kRgbChannels ||
      input.get_frame_size() != input_bytes) {
    RCLCPP_ERROR(node_.get_logger(), "YoloMineDetector: expected a %u x %u packed RGB Hailo input", size, size);
    return false;
  }
  input_.resize(input_bytes);
  input_views_.try_emplace(input.name(), input_.data(), input_.size());

  // Match box and class streams by grid size and channel count. Re-exporting can change the stream names or order.
  for (const auto& stream : outputs) {
    const auto& output = stream.get();
    const auto& shape = output.get_info().shape;
    const auto scale = std::find_if(scales_.begin(), scales_.end(), [&](const OutputScale& candidate) {
      return shape.width == size / candidate.stride && shape.height == shape.width;
    });
    const auto count = static_cast<std::size_t>(shape.width) * shape.height * shape.features;
    if (scale == scales_.end() || (shape.features != 4 && shape.features != 1) ||
        output.get_frame_size() != count * sizeof(float)) {
      RCLCPP_ERROR(node_.get_logger(), "YoloMineDetector: unexpected Hailo output shape for %s", output.name().c_str());
      return false;
    }

    auto& values = shape.features == 4 ? scale->boxes : scale->logits;
    if (!values.empty()) {
      RCLCPP_ERROR(node_.get_logger(), "YoloMineDetector: duplicate Hailo output for %s", output.name().c_str());
      return false;
    }
    values.resize(count);
    output_views_.try_emplace(output.name(), values.data(), output.get_frame_size());
  }
  return true;
}

std::optional<cv::Rect> HailoBackend::prepare_input(const sensor_msgs::msg::Image& image)
{
  if (image.encoding != sensor_msgs::image_encodings::RGB8 ||
      !buffer_holds_image(image.data.size(), image.width, image.height, image.step, kRgbChannels)) {
    RCLCPP_ERROR_THROTTLE(
        node_.get_logger(), *node_.get_clock(), 5000, "YoloMineDetector: Hailo needs a valid rgb8 image"
    );
    return std::nullopt;
  }

  const double scale = static_cast<double>(input_size_) / std::max(image.width, image.height);
  const int width = std::max(1, static_cast<int>(std::lround(image.width * scale)));
  const int height = std::max(1, static_cast<int>(std::lround(image.height * scale)));
  const cv::Rect content((input_size_ - width) / 2, (input_size_ - height) / 2, width, height);
  // OpenCV's buffer constructor requires a mutable pointer. The camera image is only read by resize().
  const cv::Mat frame(image.height, image.width, CV_8UC3, const_cast<std::uint8_t*>(image.data.data()), image.step);
  cv::Mat input(input_size_, input_size_, CV_8UC3, input_.data());
  if (width != input_size_ || height != input_size_) {
    input.setTo(cv::Scalar::all(kPadValue));
  }
  cv::resize(frame, input(content), content.size());
  return content;
}

std::optional<std::vector<Detection>>
HailoBackend::detect(const sensor_msgs::msg::Image& image, float conf_threshold, float /*iou_threshold*/)
{
  const auto content = prepare_input(image);
  if (!content) {
    return std::nullopt;
  }
  const auto status = pipeline_->infer(input_views_, output_views_, 1);
  if (status != HAILO_SUCCESS) {
    RCLCPP_ERROR_THROTTLE(
        node_.get_logger(), *node_.get_clock(), 5000, "YoloMineDetector: Hailo inference failed: %s",
        hailo_get_status_message(status)
    );
    return std::nullopt;
  }

  std::vector<Detection> detections;
  for (const auto& scale : scales_) {
    decode_raw_one_to_one(
        scale.boxes, scale.logits, input_size_ / scale.stride, scale.stride, conf_threshold, detections
    );
  }
  // The one-to-one head uses top scores without NMS.
  const auto end = detections.begin() + std::min(detections.size(), kMaxDetections);
  std::partial_sort(detections.begin(), end, detections.end(), [](const Detection& a, const Detection& b) {
    return a.score > b.score;
  });
  detections.erase(end, detections.end());

  const float source_width = static_cast<float>(image.width);
  const float source_height = static_cast<float>(image.height);
  const float x_scale = source_width / content->width;
  const float y_scale = source_height / content->height;
  const auto map_x = [&](float x) { return std::clamp((x - content->x) * x_scale, 0.f, source_width); };
  const auto map_y = [&](float y) { return std::clamp((y - content->y) * y_scale, 0.f, source_height); };
  for (auto& detection : detections) {
    const auto& box = detection.box;
    detection.box = {map_x(box.x_min), map_y(box.y_min), map_x(box.x_max), map_y(box.y_max)};
  }
  return detections;
}

}  // namespace

std::unique_ptr<DetectionBackend> make_hailo_backend(rclcpp::Node& node, const Params& params)
{
  const auto& model = params.model;
  if (model.decoder != "yolo26_raw_one_to_one" || model.class_labels.size() > 1) {
    RCLCPP_ERROR(node.get_logger(), "YoloMineDetector: Hailo requires the single-class yolo26_raw_one_to_one decoder");
    return nullptr;
  }
  if (model.path.empty() || model.input_size <= 0 || model.input_size % kStrides.back() != 0) {
    RCLCPP_ERROR(node.get_logger(), "YoloMineDetector: Hailo requires model.path and an input size divisible by 32");
    return nullptr;
  }
  auto backend = std::make_unique<HailoBackend>(node, static_cast<int>(model.input_size));
  if (!backend->load_model(resolve_model_path(model.path, model.root))) {
    return nullptr;
  }
  return backend;
}

}  // namespace pennair_vision
