#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "net.h"
#include "pennair_vision/yolo_mine_detector_parameters.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/image_encodings.hpp"
#include "yolo_backend.hpp"

namespace pennair_vision
{

namespace
{

/// Ultralytics letterbox padding color (gray 114 on every channel).
constexpr float kPadValue = 114.f;
constexpr std::size_t kMaxDetections = 100;

std::filesystem::path resolve_model_path(const std::string& filename, const std::string& model_root)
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

class NcnnBackend final : public DetectionBackend
{
public:
  NcnnBackend(rclcpp::Node& node, const Params& params)
      : node_(node),
        input_size_(static_cast<int>(params.model.input_size)),
        class_count_(params.model.class_labels.size())
  {
  }

  bool load_model(const Params& params);
  std::optional<std::vector<Detection>>
  detect(const sensor_msgs::msg::Image& image, float conf_threshold, float iou_threshold) override;

private:
  bool preprocess(const sensor_msgs::msg::Image& image, ncnn::Mat& input, int& pad_top);
  std::optional<std::vector<Detection>> infer(const ncnn::Mat& input, float conf_threshold, float iou_threshold);

  rclcpp::Node& node_;
  int input_size_;
  std::size_t class_count_;

  /// Reuses preprocessing buffers between frames.
  ncnn::PoolAllocator input_allocator_;
  ncnn::Net net_;
};

bool NcnnBackend::load_model(const Params& params)
{
  const auto logger = node_.get_logger();
  const auto& model = params.model;
  if (model.decoder != "yolo26_one_to_many") {
    RCLCPP_ERROR(logger, "YoloMineDetector: NCNN does not support model.decoder '%s'", model.decoder.c_str());
    return false;
  }

  const auto param_path = resolve_model_path(model.path, model.root);
  const auto bin_path = resolve_model_path(model.weights_path, model.root);
  if (param_path.empty() || bin_path.empty()) {
    RCLCPP_ERROR(logger, "YoloMineDetector: NCNN requires model.path and model.weights_path");
    return false;
  }

  net_.opt.num_threads = static_cast<int>(params.num_threads);
  net_.opt.use_vulkan_compute = false;  // the Pi 4 GPU is slower than its CPU for this
  if (net_.load_param(param_path.c_str()) != 0) {
    RCLCPP_ERROR(logger, "YoloMineDetector: failed to load model graph %s", param_path.c_str());
    return false;
  }
  if (net_.load_model(bin_path.c_str()) != 0) {
    RCLCPP_ERROR(logger, "YoloMineDetector: failed to load weights %s", bin_path.c_str());
    return false;
  }

  const auto input_count = net_.input_indexes().size();
  const auto output_count = net_.output_indexes().size();
  if (input_count != 1 || output_count != 1) {
    RCLCPP_ERROR(
        logger, "YoloMineDetector: expected one model input and one output, got %zu inputs and %zu outputs",
        input_count, output_count
    );
    return false;
  }
  return true;
}

std::optional<std::vector<Detection>>
NcnnBackend::detect(const sensor_msgs::msg::Image& image, float conf_threshold, float iou_threshold)
{
  ncnn::Mat input;
  int pad_top = 0;
  if (!preprocess(image, input, pad_top)) {
    return std::nullopt;
  }

  auto detections = infer(input, conf_threshold, iou_threshold);
  if (!detections) {
    return std::nullopt;
  }

  for (auto& detection : *detections) {
    detection.box =
        to_source_pixels(detection.box, pad_top, static_cast<int>(image.width), static_cast<int>(image.height));
  }
  return detections;
}

bool NcnnBackend::preprocess(const sensor_msgs::msg::Image& image, ncnn::Mat& input, int& pad_top)
{
  // Require rgb8 so ncnn can read the camera bytes directly.
  if (image.encoding != sensor_msgs::image_encodings::RGB8) {
    RCLCPP_ERROR_THROTTLE(
        node_.get_logger(), *node_.get_clock(), 5000, "YoloMineDetector: expected rgb8 image, got %s",
        image.encoding.c_str()
    );
    return false;
  }

  const int width = static_cast<int>(image.width);
  const int height = static_cast<int>(image.height);
  if (width != input_size_ || height <= 0 || height > input_size_) {
    RCLCPP_ERROR_THROTTLE(
        node_.get_logger(), *node_.get_clock(), 5000,
        "YoloMineDetector: expected width %d and height 1 to %d, got %ux%u", input_size_, input_size_, image.width,
        image.height
    );
    return false;
  }

  // camera_ros publishes the libcamera row stride, which can include padding after the RGB pixels.
  constexpr std::uint32_t kRgbBytesPerPixel = 3;
  if (!buffer_holds_image(image.data.size(), image.width, image.height, image.step, kRgbBytesPerPixel)) {
    RCLCPP_ERROR_THROTTLE(
        node_.get_logger(), *node_.get_clock(), 5000, "YoloMineDetector: malformed %s image: %ux%u, step %u, %zu bytes",
        image.encoding.c_str(), image.width, image.height, image.step, image.data.size()
    );
    return false;
  }

  input = ncnn::Mat::from_pixels(
      image.data.data(), ncnn::Mat::PIXEL_RGB, width, height, static_cast<int>(image.step), &input_allocator_
  );
  if (input.empty()) {
    return false;
  }

  const int pad_height = input_size_ - height;
  pad_top = pad_height / 2;
  if (pad_height > 0) {
    ncnn::Mat padded;
    ncnn::Option border_opt;
    border_opt.blob_allocator = &input_allocator_;
    ncnn::copy_make_border(
        input, padded, pad_top, pad_height - pad_top, 0, 0, ncnn::BORDER_CONSTANT, kPadValue, border_opt
    );
    if (padded.empty()) {
      return false;
    }
    input = padded;
  }

  // yolo26n ncnn expects normalized RGB values
  static constexpr float kNorm[3] = {1.f / 255.f, 1.f / 255.f, 1.f / 255.f};
  input.substract_mean_normalize(nullptr, kNorm);
  return true;
}

std::optional<std::vector<Detection>>
NcnnBackend::infer(const ncnn::Mat& input, float conf_threshold, float iou_threshold)
{
  // The camera callback runs inference synchronously on one frame at a time.
  ncnn::Extractor ex = net_.create_extractor();
  ncnn::Mat output;
  if (ex.input(net_.input_indexes().front(), input) != 0 || ex.extract(net_.output_indexes().front(), output) != 0) {
    RCLCPP_ERROR_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000, "YoloMineDetector: inference failed");
    return std::nullopt;
  }

  // Ultralytics exports give a 2D blob; accept a single-channel 3D blob too. NCNN's h is rows, w is columns.
  const ncnn::Mat out2d = (output.dims == 3 && output.c == 1) ? output.channel(0) : output;
  std::optional<int> num_classes;
  if (class_count_ != 0) {
    num_classes = static_cast<int>(class_count_);
  }

  if (out2d.dims != 2 || !one_to_many_classes(out2d.h, out2d.w, num_classes)) {
    RCLCPP_ERROR_THROTTLE(
        node_.get_logger(), *node_.get_clock(), 5000,
        "YoloMineDetector: output shape (dims=%d h=%d w=%d c=%d) does not match [4 + classes, anchors] with %zu "
        "class labels",
        output.dims, output.h, output.w, output.c, class_count_
    );
    return std::nullopt;
  }

  return nms(
      decode_one_to_many(static_cast<const float*>(out2d.data), out2d.h, out2d.w, conf_threshold), iou_threshold,
      kMaxDetections
  );
}

}  // namespace

std::unique_ptr<DetectionBackend> make_ncnn_backend(rclcpp::Node& node, const Params& params)
{
  auto backend = std::make_unique<NcnnBackend>(node, params);
  if (!backend->load_model(params)) {
    RCLCPP_ERROR(node.get_logger(), "YoloMineDetector: model failed to load, plugin disabled");
    return nullptr;
  }
  return backend;
}

}  // namespace pennair_vision
