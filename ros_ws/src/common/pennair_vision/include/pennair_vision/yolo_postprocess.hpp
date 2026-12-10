#pragma once

/// Pure YOLO pre/post-processing math with no ROS, NCNN or OpenCV dependency

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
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

/// Decodes a single-class [5, num_anchors] output into candidate detections in model-input pixels.
/// Rows contain box center x, center y, width, height, and score. Needs NMS afterwards.
inline std::vector<Detection> decode_one_to_many(const float* data, int num_anchors, float conf_threshold)
{
  auto at = [&](int row, int anchor) { return data[static_cast<std::size_t>(row) * num_anchors + anchor]; };

  std::vector<Detection> out;
  for (int anchor = 0; anchor < num_anchors; ++anchor) {
    const float score = at(4, anchor);
    if (!(score >= conf_threshold)) {
      continue;
    }
    const float cx = at(0, anchor);
    const float cy = at(1, anchor);
    const float w = at(2, anchor);
    const float h = at(3, anchor);
    out.push_back(Detection{0, score, Box{cx - w / 2.f, cy - h / 2.f, cx + w / 2.f, cy + h / 2.f}});
  }
  return out;
}

inline float confidence_to_logit(float confidence)
{
  if (confidence == 0.f) {
    return -std::numeric_limits<float>::infinity();
  }
  if (confidence == 1.f) {
    return std::numeric_limits<float>::infinity();
  }
  return std::log(confidence / (1.f - confidence));
}

/// Appends detections from one single-class YOLO26 scale. Each score has four packed box distances in grid units.
inline void decode_raw_one_to_one(
    std::span<const float> boxes,
    std::span<const float> logits,
    int grid_width,
    int stride,
    float minimum_logit,
    std::vector<Detection>& detections
)
{
  for (std::size_t cell = 0; cell < logits.size(); ++cell) {
    const float logit = logits[cell];
    if (!(logit >= minimum_logit)) {
      continue;
    }
    const float score = 1.f / (1.f + std::exp(-logit));

    const float x = static_cast<float>(cell % grid_width) + 0.5f;
    const float y = static_cast<float>(cell / grid_width) + 0.5f;
    const auto distances = boxes.subspan(4 * cell, 4);
    detections.push_back({
        0,
        score,
        {(x - distances[0]) * stride, (y - distances[1]) * stride, (x + distances[2]) * stride,
         (y + distances[3]) * stride},
    });
  }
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
