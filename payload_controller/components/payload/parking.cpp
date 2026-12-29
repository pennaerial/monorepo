#include "parking.hpp"

#include <algorithm>
#include <cmath>

namespace parking
{
Point direction(float yaw)
{
  return {std::cos(yaw), std::sin(yaw)};
}

float wrap(float angle)
{
  return angle > TAU / 2 ? angle - TAU : (angle < -TAU / 2 ? angle + TAU : angle);
}

float gap(Point p)
{
  Point outside{std::max(0.0f, std::abs(p.x) - 0.145f), std::max(0.0f, std::abs(p.y) - 0.425f)};
  return outside.length() - RADIUS;
}

bool Pilot::predict(const Sample& s)
{
  if (!s.telemetry_ok || s.now_us <= previous_ || !(std::abs(s.gyro_z) <= 3)) {
    return false;
  }
  if (previous_ == 0) {
    start_ = s.now_us;
  } else {
    int64_t elapsed = s.now_us - previous_;
    if (elapsed > 220000 || s.now_us - start_ > (returning_ ? 110000000 : 45000000)) {
      return false;
    }
    dt_ = elapsed * 1e-6f;
    float scale = TAU / geometry_.ticks_per_turn;
    // Subtract before converting to float so a long-running counter retains single ticks.
    auto delta = [scale](int64_t value, int64_t previous) {
      uint32_t ticks = static_cast<uint32_t>(value) - static_cast<uint32_t>(previous);
      return static_cast<int32_t>(ticks) * scale;
    };
    float left = delta(s.left_ticks, left_), right = delta(s.right_ticks, right_);
    float peak = std::max(std::abs(left), std::abs(right));
    if (peak > 13 * dt_ + 0.1f) {
      return false;
    }
    still_ = peak < 0.35f * dt_ && std::abs(s.gyro_z) < 0.06f;
    float ds = (left + right) * 0.5f * geometry_.radius;
    float turn = s.gyro_z * dt_;
    float wheel_turn = (right - left) * geometry_.radius / geometry_.track;
    turn_disagreement_ = (1.f - dt_) * turn_disagreement_ + (wheel_turn - turn);
    if (!std::isfinite(turn_disagreement_) || std::abs(turn_disagreement_) > 0.24f) {
      return false;
    }
    travel_ += std::abs(ds);

    // Do not keep driving a jammed wheel, a missing quadrature channel or
    // an inverted harness against a positive feedback loop.
    bool stalled = (std::abs(command_.left) > 1.4f && command_.left * left <= 0) ||
                   (std::abs(command_.right) > 1.4f && command_.right * right <= 0);
    if (!stalled) {
      stopped_since_ = 0;
    } else if (!stopped_since_) {
      stopped_since_ = s.now_us;
    } else if (s.now_us - stopped_since_ > 900000) {
      return false;
    }
    // The front axle is the pivot. Even a turn in place moves the camera base.
    float yaw = estimate_.yaw;
    estimate_.xy =
        estimate_.xy + direction(yaw + turn / 2) * ds + (direction(yaw) - direction(yaw + turn)) * geometry_.axle_ahead;
    estimate_.yaw = wrap(yaw + turn);
  }
  previous_ = s.now_us;
  left_ = s.left_ticks;
  right_ = s.right_ticks;
  return true;
}

void Pilot::correct(const Sample& s)
{
  accepted_ = false;
  if (s.camera_us <= last_fix_ || s.camera_us > s.now_us || s.now_us - s.camera_us > 150000) {
    return;
  }
  Point delta = s.camera_base.xy - estimate_.xy;
  float angle = wrap(s.camera_base.yaw - estimate_.yaw);
  constexpr uint32_t mapped = 0xffu << 20;
  constexpr uint32_t front = 7u << 20;
  constexpr uint32_t rear = 7u << 23;
  constexpr uint32_t fins = 3u << 26;
  constexpr uint32_t spar = 1u << 21;
  bool single = !(s.tags & (s.tags - 1));
  if (!(s.tags & mapped) || (s.tags & ~mapped) || ((s.tags & front) && (s.tags & rear)) || (s.tags & fins) == fins ||
      !(std::abs(s.camera_base.yaw) <= TAU / 2 + 1e-5f) || ((s.tags & front) && s.camera_base.xy.x >= 0) ||
      ((s.tags & rear) && s.camera_base.xy.x <= 0)) {
    return;
  }
  if (!returning_ && (single || !(s.tags & front))) {
    return;
  }
  if (returning_) {
    if (((s.tags & (1u << 26)) && s.camera_base.xy.y < 0.40f) ||
        ((s.tags & (1u << 27)) && s.camera_base.xy.y > -0.40f)) {
      return;
    }
    bool final = phase_ == Phase::ALIGN || phase_ == Phase::DOCK || phase_ == Phase::VERIFY;
    if (final && (!(s.tags & spar) || s.camera_base.xy.x >= -0.24f)) {
      return;
    }
    if (single && s.tags == spar && !front_fix_) {
      return;
    }
    if (single && s.tags != spar && s.tags != (1u << 26) && s.tags != (1u << 27)) {
      return;
    }
  }
  float gate = returning_ && !last_fix_ ? 0.14f : 0.10f;
  if (delta.length() < gate && std::abs(angle) < (returning_ && !last_fix_ ? 0.35f : 0.22f)) {
    estimate_.xy = estimate_.xy + delta * 0.40f;
    estimate_.yaw = wrap(estimate_.yaw + 0.35f * angle);
    last_fix_ = s.camera_us;
    last_fix_travel_ = travel_;
    if (s.tags & (1u << 21)) {
      front_fix_ = s.camera_us;
    }
    accepted_ = true;
  }
}

WheelDrive::Pair Pilot::move(float speed, float turn)
{
  float correction = geometry_.track * turn / 2;
  float scale = std::max(geometry_.radius, (std::abs(speed) + std::abs(correction)) / 7);
  // Limit each wheel's ramp to 12 rad/s². Holds and stops bypass this ramp.
  auto ramp = [this, scale](float request, float previous) {
    float next = std::clamp(request / scale, previous - 12 * dt_, previous + 12 * dt_);
    return std::clamp(next, -7.0f, 7.0f);
  };
  command_ = {ramp(speed - correction, command_.left), ramp(speed + correction, command_.right)};
  // Project the next command through the drive watchdog interval, including
  // motion of the base about the front axle. This is not a braking model.
  float ds = (command_.left + command_.right) * geometry_.radius * 0.15f;
  float dyaw = (command_.right - command_.left) * geometry_.radius * 0.30f / geometry_.track;
  float yaw = estimate_.yaw;
  Point end =
      estimate_.xy + direction(yaw + dyaw / 2) * ds + (direction(yaw) - direction(yaw + dyaw)) * geometry_.axle_ahead;
  bool transit = phase_ == Phase::ACQUIRE || phase_ == Phase::TRANSIT;
  if (!clear(end, RESERVE + 0.015f, transit ? 0.065f : 0.006f)) {
    return hold("Command would cross a clearance limit");
  }
  return command_;
}

WheelDrive::Pair Pilot::hold(const char* reason)
{
  phase_ = Phase::HOLD;
  reason_ = reason;
  return {};
}

WheelDrive::Pair Pilot::step(const Sample& s)
{
  accepted_ = false;
  if (phase_ == Phase::HOLD || phase_ == Phase::READY) {
    return {};
  }
  if (!predict(s)) {
    return hold("Bad feedback, lost telemetry or time limit");
  }
  correct(s);
  Point p = estimate_.xy;
  if (!clear(p, RESERVE + 0.025f, 0.006f) || (accepted_ && !clear(s.camera_base.xy, RESERVE + 0.01f, 0.004f))) {
    return hold("Insufficient clearance for next command");
  }
  if (returning_) {
    return return_step(s);
  }
  if (last_fix_ == 0) {
    if (travel_ >= 0.235f || s.now_us - start_ >= 4000000 || std::abs(estimate_.yaw) > 0.2f) {
      return hold("No initial fix within reverse limit");
    }
  } else if (s.now_us - last_fix_ > 1250000) {
    return hold("Tag outage exceeded odometry limit");
  }

  if (phase_ == Phase::REVERSE) {
    if (!last_fix_ || p.x > -0.38f) {
      return move(-0.071f, -2 * estimate_.yaw);
    }
    phase_ = Phase::DRIVE;
  }
  Point delta = target_ - p;
  float distance = delta.length();
  if (phase_ == Phase::DRIVE && distance > 0.018f) {
    // Keep the spar inside the camera during the first turn. Aiming straight
    // at a corner too early leaves only the outside wing tag in view.
    float spar = std::atan2(-p.y, -p.x);
    float offset = wrap(std::atan2(-delta.y, -delta.x) - spar);
    float error = wrap(spar + std::clamp(offset, -0.70f, 0.70f) - estimate_.yaw);
    // Let the axle turn before covering too much ground toward a nearby edge.
    float speed = std::min(0.092f, distance) * std::clamp(1 - 1.6f * std::abs(error), 0.0f, 1.0f);
    return move(-speed, std::clamp(2.2f * error, -0.85f, 0.85f));
  }

  phase_ = Phase::SETTLE;
  float error = wrap(std::atan2(-p.y, -p.x) - estimate_.yaw);
  // At the range limit a stationary view can keep failing the two-tag fit.
  // Nudge the camera toward the spar within the existing outage deadline.
  if (s.now_us - last_fix_ > 350000 && std::abs(error) <= 0.10f) {
    settled_ = 0;
    return move(0, std::copysign(0.18f, error));
  }
  if (std::abs(error) > 0.10f) {
    settled_ = 0;
    return move(0, std::clamp(2 * error, -0.6f, 0.6f));
  }
  command_ = {};
  if (!still_ || s.now_us - last_fix_ > 250000) {
    settled_ = 0;
  } else if (accepted_ && !settled_) {
    settled_ = s.now_us;
  } else if (accepted_ && s.now_us - settled_ >= 850000) {
    Point measured = s.camera_base.xy;
    if (distance > 0.075f || (target_ - measured).length() > 0.075f || gap(p) < PARK_GAP || gap(measured) < PARK_GAP ||
        edge_gap(measured) < RESERVE) {
      return hold("Parked fix outside margins");
    }
    phase_ = Phase::READY;
  }
  return {};
}

}  // namespace parking
