#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "pennair_vision/yolo_postprocess.hpp"

namespace pennair_vision
{

TEST(Buffer, AcceptsTightlyPackedRgb)
{
  EXPECT_TRUE(buffer_holds_image(640u * 3u * 640u, 640, 640, 640 * 3, 3));
}

TEST(Buffer, AcceptsPaddedRowsWithAndWithoutTrailingPadding)
{
  // stride padded from 1920 to 2048 bytes, as libcamera may do
  EXPECT_TRUE(buffer_holds_image(2048u * 640u, 640, 640, 2048, 3));
  // last row only needs its pixel bytes, not the padding after them
  EXPECT_TRUE(buffer_holds_image(2048u * 639u + 1920u, 640, 640, 2048, 3));
}

TEST(Buffer, RejectsMalformedMessages)
{
  EXPECT_FALSE(buffer_holds_image(2048u * 639u + 1919u, 640, 640, 2048, 3));  // truncated by one byte
  EXPECT_FALSE(buffer_holds_image(1919u * 640u, 640, 640, 1919, 3));          // step shorter than a row
  EXPECT_FALSE(buffer_holds_image(1000u, 0, 640, 1920, 3));                   // zero width
  EXPECT_FALSE(buffer_holds_image(1000u, 640, 0, 1920, 3));                   // zero height
  EXPECT_FALSE(buffer_holds_image(1000u, 640, 640, 1920, 0));                 // unknown pixel size
}

TEST(Buffer, NoOverflowOnHugeDimensions)
{
  EXPECT_FALSE(buffer_holds_image(1024u, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 4));
}

TEST(SourcePixels, LeavesInBoundsCoordinatesUnchangedWithoutPadding)
{
  const Box src = to_source_pixels(Box{12.5f, 30.f, 200.f, 639.f}, 0, 640, 640);
  EXPECT_FLOAT_EQ(src.x_min, 12.5f);
  EXPECT_FLOAT_EQ(src.y_min, 30.f);
  EXPECT_FLOAT_EQ(src.x_max, 200.f);
  EXPECT_FLOAT_EQ(src.y_max, 639.f);
}

TEST(SourcePixels, SubtractsTopPaddingFromYCoordinates)
{
  const Box src = to_source_pixels(Box{100.f, 280.f, 300.f, 480.f}, 80, 640, 480);
  EXPECT_FLOAT_EQ(src.x_min, 100.f);
  EXPECT_FLOAT_EQ(src.y_min, 200.f);
  EXPECT_FLOAT_EQ(src.x_max, 300.f);
  EXPECT_FLOAT_EQ(src.y_max, 400.f);
}

TEST(SourcePixels, ClampsBoxesToImage)
{
  const Box src = to_source_pixels(Box{-10.f, 0.f, 700.f, 640.f}, 80, 640, 480);
  EXPECT_FLOAT_EQ(src.x_min, 0.f);
  EXPECT_FLOAT_EQ(src.y_min, 0.f);
  EXPECT_FLOAT_EQ(src.x_max, 640.f);
  EXPECT_FLOAT_EQ(src.y_max, 480.f);
}

TEST(OneToMany, KeepsClassZeroAtOrAboveThreshold)
{
  const std::vector<float> data{
      100.f, 300.f, 200.f,  // center x
      100.f, 50.f,  200.f,  // center y
      20.f,  10.f,  50.f,   // width
      40.f,  10.f,  50.f,   // height
      0.9f,  0.2f,  0.25f,  // score
  };
  const std::vector<Detection> dets = decode_one_to_many(data.data(), 3, 0.25f);
  ASSERT_EQ(dets.size(), 2u);
  EXPECT_EQ(dets[0].class_id, 0);
  EXPECT_FLOAT_EQ(dets[0].score, 0.9f);
  EXPECT_FLOAT_EQ(dets[0].box.x_min, 90.f);
  EXPECT_FLOAT_EQ(dets[0].box.y_min, 80.f);
  EXPECT_FLOAT_EQ(dets[0].box.x_max, 110.f);
  EXPECT_FLOAT_EQ(dets[0].box.y_max, 120.f);
  EXPECT_EQ(dets[1].class_id, 0);
  EXPECT_FLOAT_EQ(dets[1].score, 0.25f);
}

TEST(OneToMany, NoDetectionsGivesEmptyResult)
{
  const float data[]{10.f, 10.f, 5.f, 5.f, 0.01f};
  EXPECT_TRUE(decode_one_to_many(data, 1, 0.25f).empty());
}

TEST(RawOneToOne, DecodesGridDistancesAndFiltersLogits)
{
  const float boxes[]{
      1.f,   1.f,   1.f, 1.f,
      1.f,   1.f,   1.f, 1.f,
      1.f,   1.f,   1.f, 1.f,
      0.5f,  0.25f, 1.f, 1.25f,
  };
  const float logits[]{-2.f, 0.f, -2.f, 2.f};
  std::vector<Detection> detections;
  decode_raw_one_to_one(boxes, logits, 2, 8, confidence_to_logit(0.5f), detections);

  ASSERT_EQ(detections.size(), 2u);
  EXPECT_FLOAT_EQ(detections[0].score, 0.5f);
  EXPECT_EQ(detections[1].class_id, 0);
  EXPECT_NEAR(detections[1].score, 0.880797f, 1e-6);
  EXPECT_FLOAT_EQ(detections[1].box.x_min, 8.f);
  EXPECT_FLOAT_EQ(detections[1].box.y_min, 10.f);
  EXPECT_FLOAT_EQ(detections[1].box.x_max, 20.f);
  EXPECT_FLOAT_EQ(detections[1].box.y_max, 22.f);
}

TEST(RawOneToOne, UsesLogitCutoffAndHandlesConfidenceEndpoints)
{
  const float infinity = std::numeric_limits<float>::infinity();
  EXPECT_EQ(confidence_to_logit(0.f), -infinity);
  EXPECT_EQ(confidence_to_logit(1.f), infinity);

  const float cutoff = confidence_to_logit(0.25f);
  EXPECT_FLOAT_EQ(cutoff, -std::log(3.f));
  const float logits[]{std::nextafter(cutoff, -infinity), cutoff, 17.f};
  const float boxes[12]{};
  std::vector<Detection> detections;
  decode_raw_one_to_one(boxes, logits, 3, 8, cutoff, detections);
  ASSERT_EQ(detections.size(), 2u);
  EXPECT_FLOAT_EQ(detections.front().box.x_min, 12.f);

  detections.clear();
  decode_raw_one_to_one(boxes, logits, 3, 8, confidence_to_logit(1.f), detections);
  EXPECT_TRUE(detections.empty());
}

TEST(Nms, SuppressesOverlappingBoxesOfSameClassOnly)
{
  const std::vector<Detection> dets{
      {0, 0.8f, {0.f, 0.f, 100.f, 100.f}},
      {0, 0.9f, {5.f, 5.f, 105.f, 105.f}},      // overlaps the first, higher score -> kept
      {1, 0.7f, {0.f, 0.f, 100.f, 100.f}},      // same place, different class -> kept
      {0, 0.5f, {300.f, 300.f, 350.f, 350.f}},  // separate -> kept
  };
  const std::vector<Detection> kept = nms(dets, 0.45f, 100);
  ASSERT_EQ(kept.size(), 3u);
  EXPECT_FLOAT_EQ(kept[0].score, 0.9f);
  EXPECT_EQ(kept[1].class_id, 1);
  EXPECT_FLOAT_EQ(kept[2].score, 0.5f);
}

TEST(Nms, RespectsMaxDetections)
{
  std::vector<Detection> dets;
  for (int i = 0; i < 10; ++i) {
    const float x = 100.f * static_cast<float>(i);
    dets.push_back({0, 0.1f * static_cast<float>(i), {x, 0.f, x + 50.f, 50.f}});
  }
  const std::vector<Detection> kept = nms(dets, 0.45f, 3);
  ASSERT_EQ(kept.size(), 3u);
  EXPECT_FLOAT_EQ(kept[0].score, 0.9f);
  EXPECT_FLOAT_EQ(kept[2].score, 0.7f);
}

TEST(Iou, KnownValues)
{
  EXPECT_FLOAT_EQ(iou({0.f, 0.f, 10.f, 10.f}, {0.f, 0.f, 10.f, 10.f}), 1.f);
  EXPECT_FLOAT_EQ(iou({0.f, 0.f, 10.f, 10.f}, {20.f, 20.f, 30.f, 30.f}), 0.f);
  EXPECT_NEAR(iou({0.f, 0.f, 10.f, 10.f}, {5.f, 0.f, 15.f, 10.f}), 50.f / 150.f, 1e-6);
}

}  // namespace pennair_vision
