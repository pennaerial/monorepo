#include <algorithm>
#include <array>
#include <cstdint>
#include <map>
#include <opencv2/core.hpp>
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
  std::optional<int> preprocess(const sensor_msgs::msg::Image& image);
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

  /// device controls the Hailo accelerator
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

  // HailoRT dequantizes the output tensors to float32.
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

std::optional<int> HailoBackend::preprocess(const sensor_msgs::msg::Image& image)
{
  const auto size = static_cast<std::uint32_t>(input_size_);
  if (image.encoding != sensor_msgs::image_encodings::RGB8 || image.width != size || image.height > size ||
      !buffer_holds_image(image.data.size(), image.width, image.height, image.step, kRgbChannels)) {
    RCLCPP_ERROR_THROTTLE(
        node_.get_logger(), *node_.get_clock(), 5000,
        "YoloMineDetector: Hailo expected valid rgb8 with width %d and height 1 to %d, got %s %ux%u",
        input_size_, input_size_, image.encoding.c_str(), image.width, image.height
    );
    return std::nullopt;
  }

  const int height = static_cast<int>(image.height);
  const int pad_top = (input_size_ - height) / 2;
  // OpenCV's buffer constructor requires a mutable pointer. copyTo() only reads the camera image.
  const cv::Mat frame(height, input_size_, CV_8UC3, const_cast<std::uint8_t*>(image.data.data()), image.step);
  cv::Mat input(input_size_, input_size_, CV_8UC3, input_.data());
  const auto pad_color = cv::Scalar::all(kPadValue);
  input.rowRange(0, pad_top).setTo(pad_color);
  input.rowRange(pad_top + height, input_size_).setTo(pad_color);
  frame.copyTo(input.rowRange(pad_top, pad_top + height));
  return pad_top;
}

std::optional<std::vector<Detection>>
HailoBackend::detect(const sensor_msgs::msg::Image& image, float conf_threshold, float /*iou_threshold*/)
{
  const auto pad_top = preprocess(image);
  if (!pad_top) {
    return std::nullopt;
  }
  /// call HailoRT::libhailort's infer function
  const auto status = pipeline_->infer(input_views_, output_views_, 1);
  if (status != HAILO_SUCCESS) {
    RCLCPP_ERROR_THROTTLE(
        node_.get_logger(), *node_.get_clock(), 5000, "YoloMineDetector: Hailo inference failed: %s",
        hailo_get_status_message(status)
    );
    return std::nullopt;
  }

  const float minimum_logit = confidence_to_logit(conf_threshold);
  std::vector<Detection> detections;
  for (const auto& scale : scales_) {
    decode_raw_one_to_one(
        scale.boxes, scale.logits, input_size_ / scale.stride, scale.stride, minimum_logit, detections
    );
  }
  // The one-to-one head uses top scores without NMS.
  const auto end = detections.begin() + std::min(detections.size(), kMaxDetections);
  std::partial_sort(detections.begin(), end, detections.end(), [](const Detection& a, const Detection& b) {
    return a.score > b.score;
  });
  detections.erase(end, detections.end());

  for (auto& detection : detections) {
    detection.box = to_source_pixels(detection.box, *pad_top, input_size_, static_cast<int>(image.height));
  }
  return detections;
}

}  // namespace

std::unique_ptr<DetectionBackend> make_hailo_backend(rclcpp::Node& node, const Params& params)
{
  const auto& model = params.model;
  if (model.path.empty() || model.input_size % kStrides.back() != 0) {
    RCLCPP_ERROR(node.get_logger(), "YoloMineDetector: Hailo requires model.path and an input size divisible by 32");
    return nullptr;
  }
  auto backend = std::make_unique<HailoBackend>(node, static_cast<int>(model.input_size));
  if (!backend->load_model(resolve_model_path(model.path))) {
    return nullptr;
  }
  return backend;
}

}  // namespace pennair_vision
