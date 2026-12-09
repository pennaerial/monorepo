#pragma once

/// Pure YOLO pre/post-processing math with no ROS, NCNN or OpenCV dependency, so it can be unit tested anywhere.
/// Ultralytics NCNN detection exports return [4 + num_classes, num_anchors]. The first four rows contain
/// box center x, center y, width, and height in model-input pixels. The remaining rows contain class scores.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace pennair_vision
{

/// Box in some pixel space, (x_min, y_min) top-left, (x_max, y_max) bottom-right.
struct Box {
  float x_min{0.f};
  float y_min{0.f};
  float x_max{0.f};
  float y_max{0.f};
};

struct Detection {
  int class_id{0};
  float score{0.f};
  Box box;
};

/// True if a buffer with `step` bytes per row (row padding allowed) really contains height rows of
/// width * bytes_per_pixel pixel bytes. Guards against reading past the end of a malformed message.
inline bool buffer_holds_image(
    std::size_t data_size,
    std::uint32_t width,
    std::uint32_t height,
    std::uint32_t step,
    std::uint32_t bytes_per_pixel
)
{
  if (width == 0 || height == 0 || bytes_per_pixel == 0) {
    return false;
  }
  const std::uint64_t row_bytes = static_cast<std::uint64_t>(width) * bytes_per_pixel;
  if (step < row_bytes) {
    return false;
  }
  // the last row does not need trailing padding
  return data_size >= static_cast<std::uint64_t>(step) * (height - 1) + row_bytes;
}

/// Removes the vertical input padding and clamps the box to the source image.
inline Box to_source_pixels(const Box& input_box, int pad_top, int src_width, int src_height)
{
  auto map_x = [&](float x) { return std::clamp(x, 0.f, static_cast<float>(src_width)); };
  auto map_y = [&](float y) {
    return std::clamp(y - static_cast<float>(pad_top), 0.f, static_cast<float>(src_height));
  };
  return Box{map_x(input_box.x_min), map_y(input_box.y_min), map_x(input_box.x_max), map_y(input_box.y_max)};
}

inline float iou(const Box& a, const Box& b)
{
  const float ix = std::max(0.f, std::min(a.x_max, b.x_max) - std::max(a.x_min, b.x_min));
  const float iy = std::max(0.f, std::min(a.y_max, b.y_max) - std::max(a.y_min, b.y_min));
  const float inter = ix * iy;
  const float area_a = std::max(0.f, a.x_max - a.x_min) * std::max(0.f, a.y_max - a.y_min);
  const float area_b = std::max(0.f, b.x_max - b.x_min) * std::max(0.f, b.y_max - b.y_min);
  const float uni = area_a + area_b - inter;
  return uni > 0.f ? inter / uni : 0.f;
}

/// Number of classes in a one-to-many [4 + num_classes, num_anchors] output, or nullopt if the shape does not fit.
/// When num_classes is known (from class_labels) the channel count must match it exactly.
inline std::optional<int> one_to_many_classes(int rows, int cols, std::optional<int> num_classes)
{
  if (rows <= 4 || cols <= 0) {
    return std::nullopt;
  }
  if (num_classes) {
    return rows == 4 + *num_classes ? num_classes : std::nullopt;
  }
  // without labels, there are always far more anchors than channels
  return rows < cols ? std::optional{rows - 4} : std::nullopt;
}

/// Decodes a one-to-many [4 + num_classes, num_anchors] output into candidate detections in model-input pixels.
/// Keeps, per anchor, only the best class, and only if its score is >= conf_threshold. Needs NMS afterwards.
inline std::vector<Detection> decode_one_to_many(const float* data, int rows, int cols, float conf_threshold)
{
  const int num_anchors = cols;
  const int num_classes = rows - 4;
  auto at = [&](int c, int a) { return data[static_cast<std::size_t>(c) * cols + a]; };

  std::vector<Detection> out;
  for (int a = 0; a < num_anchors; ++a) {
    int best_class = 0;
    float best_score = at(4, a);
    for (int k = 1; k < num_classes; ++k) {
      const float s = at(4 + k, a);
      if (s > best_score) {
        best_score = s;
        best_class = k;
      }
    }
    if (!(best_score >= conf_threshold)) {
      continue;
    }
    const float cx = at(0, a);
    const float cy = at(1, a);
    const float w = at(2, a);
    const float h = at(3, a);
    out.push_back(Detection{best_class, best_score, Box{cx - w / 2.f, cy - h / 2.f, cx + w / 2.f, cy + h / 2.f}});
  }
  return out;
}

/// Greedy per-class non-maximum suppression (Ultralytics default: boxes of different classes never suppress each
/// other). Returns at most max_detections boxes, highest score first. Used for one-to-many output only.
inline std::vector<Detection> nms(std::vector<Detection> dets, float iou_threshold, std::size_t max_detections)
{
  std::stable_sort(dets.begin(), dets.end(), [](const Detection& a, const Detection& b) { return a.score > b.score; });
  std::vector<Detection> kept;
  for (const Detection& d : dets) {
    if (kept.size() >= max_detections) {
      break;
    }
    const bool suppressed = std::any_of(kept.begin(), kept.end(), [&](const Detection& k) {
      return k.class_id == d.class_id && iou(k.box, d.box) > iou_threshold;
    });
    if (!suppressed) {
      kept.push_back(d);
    }
  }
  return kept;
}

}  // namespace pennair_vision
