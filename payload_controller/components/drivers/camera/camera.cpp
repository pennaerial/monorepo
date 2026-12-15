#include "camera.hpp"

#include <cmath>

#include "dds_client.hpp"
#include "esp_log.h"

namespace drivers
{
namespace
{
const char* TAG = "Camera";

// Runs inside DDSClient::update(); `msg` is only valid for this call, so copy what we keep.
void on_camera_position(const Topic& topic, const void* msg, uint16_t length, void* args)
{
  (void)topic;
  (void)length;
  (void)args;

  const geometry_msgs_msg_Vector3 position = *static_cast<const geometry_msgs_msg_Vector3*>(msg);
  if (!std::isfinite(position.x) || !std::isfinite(position.y) || !std::isfinite(position.z)) {
    ESP_LOGW(TAG, "Dropping non-finite camera position");
    return;
  }
  Camera::instance().write_latest(position);
}
}  // namespace

Camera& Camera::instance()
{
  static Camera camera;
  return camera;
}

void Camera::start()
{
  // Positions come from the Pi's AprilTag localizer over DDS, in sim and on hardware alike.
  if (!DDSClient::instance().set_reader_callback(TopicId::CAMERA_POSITION_READER, on_camera_position, nullptr)) {
    ESP_LOGE(TAG, "Failed to register the camera position DDS reader");
    return;
  }
  ESP_LOGI(
      TAG, "Listening for camera positions on DDS topic %s", get_topic(TopicId::CAMERA_POSITION_READER)->topic_name
  );
}

void Camera::write_latest(const geometry_msgs_msg_Vector3& position)
{
  util::StaticMutexGuard lock(mutex_);
  position_ = position;
  ++update_count_;
}

bool Camera::get_latest_if_updated(uint32_t& last_update, geometry_msgs_msg_Vector3& position)
{
  util::StaticMutexGuard lock(mutex_);
  if (last_update == update_count_) {
    return false;
  }
  position = position_;
  last_update = update_count_;
  return true;
}
}  // namespace drivers
