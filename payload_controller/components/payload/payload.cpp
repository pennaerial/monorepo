#include "payload.hpp"

#include <chrono>
#include <cmath>
#include <initializer_list>

#include "ekf.hpp"

static const char* TAG = "Payload";

namespace
{
int64_t now_us()
{
  const auto now = std::chrono::steady_clock::now().time_since_epoch();
  return std::chrono::duration_cast<std::chrono::microseconds>(now).count();
}

void on_target(const Topic&, const void* msg, uint16_t, void* args)
{
  const auto& target = *static_cast<const geometry_msgs_msg_Vector3*>(msg);
  static_cast<WheelDrive*>(args)->receive(target.x, target.y, target.z, now_us());
}
}  // namespace

Payload::Payload()
    : left_encoder_(Side::LEFT, "left"),
      right_encoder_(Side::RIGHT, "right"),
      left_motor_(Side::LEFT, "left"),
      right_motor_(Side::RIGHT, "right")
{
}

Payload* Payload::instance()
{
  static Payload instance;  // only instantiated once because static
  return &instance;
}

void Payload::init(const Eigen::Vector3f& start_position)
{
  EKF::instance().init(start_position);
  drivers::Camera::instance().start();

  if (!DDSClient::instance().set_reader_callback(TopicId::WHEEL_TARGET_READER, on_target, &drive_)) {
    ESP_LOGE(TAG, "No wheel target reader, drive disabled");
  }
  imu_ = drivers::IMU::instance();
  imu_->start();

  for (EncoderWrapper* wrapper : {&left_encoder_, &right_encoder_}) {
    ESP_LOGI(TAG, "Starting %s encoder", wrapper->debug_name);
    wrapper->encoder.start();
  }

  for (MotorWrapper* wrapper : {&left_motor_, &right_motor_}) {
    ESP_LOGI(TAG, "Starting %s motor", wrapper->debug_name);
    wrapper->motor.start();
  }
}

void Payload::update()
{
  update_estimator();
  publish_sensor_debug();

  motor_updates();
}

void Payload::update_estimator()
{
  EKF::Measurements measurements;
  sensor_msgs_msg_Imu imu{};
  if (imu_->get_latest_if_updated(last_ekf_imu_update_, imu)) {
    EKF::ImuSample sample{
        static_cast<int64_t>(imu.header.stamp.sec) * 1000000000LL + imu.header.stamp.nanosec,
        Eigen::Vector3f(imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z),
        Eigen::Vector3f(imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z)
    };
    if (sample.angular_velocity.allFinite() && sample.specific_force.allFinite()) {
      measurements.imu = sample;
      ekf_gyro_ = sample.angular_velocity;
      ekf_has_gyro_ = true;
    }
  }

  // Independent cursors: motor feedback and debug reads cannot consume EKF data.
  double speed;
  if (left_encoder_.encoder.get_latest_angular_velocity_if_updated(last_ekf_left_update_, speed) &&
      std::isfinite(speed)) {
    ekf_left_rad_s_ = speed;
    ekf_left_pending_ = true;
  }
  if (right_encoder_.encoder.get_latest_angular_velocity_if_updated(last_ekf_right_update_, speed) &&
      std::isfinite(speed)) {
    ekf_right_rad_s_ = speed;
    ekf_right_pending_ = true;
  }
  // Wait for both sides, even when their callbacks arrive on different iterations.
  if (ekf_left_pending_ && ekf_right_pending_ && ekf_has_gyro_) {
    measurements.encoders =
        EKF::EncoderSample{static_cast<float>(ekf_left_rad_s_), static_cast<float>(ekf_right_rad_s_), ekf_gyro_};
    ekf_left_pending_ = ekf_right_pending_ = ekf_has_gyro_ = false;
  }

  geometry_msgs_msg_Vector3 camera_position{};
  if (drivers::Camera::instance().get_latest_if_updated(last_ekf_camera_update_, camera_position)) {
    measurements.camera_position = Eigen::Vector3f(camera_position.x, camera_position.y, camera_position.z);
    if (camera_debug_rate_.ready()) {
      ESP_LOGI(
          TAG, "Camera world XYZ [m]: [%.3f, %.3f, %.3f]", camera_position.x, camera_position.y, camera_position.z
      );
    }
  }
  EKF::instance().update(measurements);
}

void Payload::motor_updates()
{
  const auto stamp = now_us();
  double speed = 0;
  if (left_encoder_.encoder.get_latest_angular_velocity_if_updated(left_encoder_.last_control_update, speed)) {
    feedback_.left = speed;
    left_ready_ = true;
  }
  if (right_encoder_.encoder.get_latest_angular_velocity_if_updated(right_encoder_.last_control_update, speed)) {
    feedback_.right = speed;
    right_ready_ = true;
  }

  // A lost command stream or a stalled encoder stops both wheels together.
  if (!drive_.active(stamp)) {
    pwm_ = {};
    left_ready_ = right_ready_ = false;
  } else if (left_ready_ && right_ready_) {
    pwm_ = drive_.update(stamp, feedback_.left, feedback_.right);
    left_ready_ = right_ready_ = false;
  }
  left_motor_.motor.publish(pwm_.left);
  right_motor_.motor.publish(pwm_.right);
}

void Payload::publish_sensor_debug()
{
  sensor_msgs_msg_Imu latest_imu{};
  if (imu_->get_latest_if_updated(last_published_imu_update_, latest_imu)) {
    if (imu_debug_rate_.ready()) {
      ESP_LOGI(
          TAG,
          "IMU accel [m/s^2]: [%.3f, %.3f, %.3f] gyro [rad/s]: [%.3f, %.3f, %.3f] q[wxyz]: [%.3f, %.3f, %.3f, %.3f]",
          latest_imu.linear_acceleration.x, latest_imu.linear_acceleration.y, latest_imu.linear_acceleration.z,
          latest_imu.angular_velocity.x, latest_imu.angular_velocity.y, latest_imu.angular_velocity.z,
          latest_imu.orientation.w, latest_imu.orientation.x, latest_imu.orientation.y, latest_imu.orientation.z
      );
    }
    if (!DDSClient::instance().publish<TopicId::IMU_WRITER>(latest_imu) && publish_warning_rate_.ready()) {
      ESP_LOGW(TAG, "Failed to publish IMU DDS sample");
    }
  }

  // Read both sides every time; `||` would skip the right encoder when the left one updated.
  const bool left_updated = read_encoder(left_encoder_);
  const bool right_updated = read_encoder(right_encoder_);
  left_count_pending_ |= left_updated;
  right_count_pending_ |= right_updated;
  if (!left_count_pending_ || !right_count_pending_) {
    return;
  }
  left_count_pending_ = right_count_pending_ = false;

  if (encoder_debug_rate_.ready()) {
    ESP_LOGI(
        TAG, "Encoder ticks: left=%lld right=%lld speed [rad/s]: left=%.3f right=%.3f new[left,right]=[%d,%d]",
        static_cast<long long>(latest_motor_state_.left_encoder_count),
        static_cast<long long>(latest_motor_state_.right_encoder_count),
        left_encoder_.encoder.get_latest_angular_velocity(), right_encoder_.encoder.get_latest_angular_velocity(),
        left_updated, right_updated
    );
  }
  if (!DDSClient::instance().publish<TopicId::MOTOR_STATE_WRITER>(latest_motor_state_) &&
      publish_warning_rate_.ready()) {
    ESP_LOGW(TAG, "Failed to publish motor-state DDS sample");
  }
}

bool Payload::read_encoder(EncoderWrapper& wrapper)
{
  int64_t ticks = 0;
  if (!wrapper.encoder.get_latest_if_updated(wrapper.last_published_update, ticks)) {
    return false;
  }

  if (wrapper.side == Side::LEFT) {
    latest_motor_state_.left_encoder_count = ticks;
  } else {
    latest_motor_state_.right_encoder_count = ticks;
  }
  return true;
}
