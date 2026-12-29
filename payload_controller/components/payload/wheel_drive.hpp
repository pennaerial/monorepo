#pragma once

#include <cmath>
#include <cstdint>

#include "pwmcontroller.hpp"

// One controller per vehicle. DDS callbacks and feedback updates run on the payload task.
// Sequence 1 with zero speeds starts a stream. Zero disarms. Never resume a stale command.
class WheelDrive
{
public:
  struct Pair {
    float left;
    float right;
  };

  void receive(double left, double right, double sequence, int64_t now_us)
  {
    if (sequence == 1 && left == 0 && right == 0) {
      stop();
    } else if (!fresh(now_us) || !(sequence > sequence_ && sequence <= 1e6) || sequence != std::floor(sequence) ||
               !(std::abs(left) <= 7 && std::abs(right) <= 7)) {
      stop();
      return;
    }
    sequence_ = sequence;
    received_us_ = now_us;
    targets_ = {static_cast<float>(left), static_cast<float>(right)};
  }

  Pair update(int64_t now_us, float left, float right)
  {
    if (!fresh(now_us) || !std::isfinite(left) || !std::isfinite(right)) {
      stop();
      return {};
    }
    if (previous_us_ != 0 && (now_us <= previous_us_ || now_us - previous_us_ > TIMEOUT_US)) {
      stop();
      return {};
    }
    float dt = previous_us_ == 0 ? 0 : (now_us - previous_us_) * 1e-6f;
    previous_us_ = now_us;
    return {duty(left_, dt, left, targets_.left), duty(right_, dt, right, targets_.right)};
  }

  bool active(int64_t now_us)
  {
    if (!fresh(now_us) || (previous_us_ != 0 && now_us - previous_us_ > TIMEOUT_US)) {
      stop();
      return false;
    }
    return true;
  }

private:
  static constexpr int64_t TIMEOUT_US = 300000;

  // Output shaft rad/s. PI gains, integral cap, friction and calibrated full-duty speed.
  static PWMController controller()
  {
    return {0.08f, 0.15f, 0, 0.3f, 0.05f, 0.95f, 7.434f};
  }

  static float duty(PWMController& control, float dt, float measured, float target)
  {
    control.change_set_point(target);
    return target == 0 ? 0 : control.command(dt, measured);
  }

  bool fresh(int64_t now_us) const
  {
    return sequence_ > 0 && now_us >= received_us_ && now_us - received_us_ <= TIMEOUT_US;
  }

  void stop()
  {
    sequence_ = 0;
    previous_us_ = 0;
    targets_ = {};
    left_ = controller();
    right_ = controller();
  }

  double sequence_ = 0;
  int64_t previous_us_ = 0;
  int64_t received_us_ = 0;
  Pair targets_{};
  PWMController left_ = controller();
  PWMController right_ = controller();
};
