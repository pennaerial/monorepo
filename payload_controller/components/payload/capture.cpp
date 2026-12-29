#include <algorithm>
#include <cmath>

#include "parking.hpp"

namespace parking
{
namespace
{
float bearing(Point p)
{
  return std::atan2(p.y, p.x);
}
}  // namespace

void Pilot::acquire(int64_t now, Phase resume)
{
  phase_ = Phase::ACQUIRE;
  resume_ = resume;
  phase_start_ = now;
  fixes_ = 0;
  scan_ = 0;
  looking_since_ = 0;
  // Select a face once. The off-center pivot moves the camera while turning,
  // so choosing the face on every tick can toggle between fin and spar.
  Point p = estimate_.xy;
  look_ = std::abs(p.x) < 0.22f && std::abs(p.y) > 0.5f ? Point{-0.048f, std::copysign(0.41f, p.y)} : Point{};
  command_ = {};
}

bool Pilot::in_dock(Pose p) const
{
  return std::abs(p.xy.x - dock_.xy.x) <= limits_.stop_x && std::abs(p.xy.y - dock_.xy.y) <= limits_.stop_y &&
         std::abs(wrap(p.yaw - dock_.yaw)) <= limits_.stop_yaw;
}

WheelDrive::Pair Pilot::return_step(const Sample& s)
{
  const auto now = s.now_us;
  Point p = estimate_.xy;
  float yaw = estimate_.yaw;
  float distance = p.length();
  Point forward = direction(yaw);
  if (!phase_start_) {
    acquire(now, Phase::TRANSIT);
  }

  // Only the final straight is allowed near the airframe.
  if ((phase_ == Phase::ACQUIRE || phase_ == Phase::TRANSIT) && gap(p) < 0.065f) {
    return hold("Approach too close to airframe");
  }
  if (phase_ == Phase::ACQUIRE) {
    // The saved heading is only a starting estimate. Turn about the front
    // axle, with no commanded translation, until the map is seen again.
    if (now - phase_start_ > 9500000) {
      return hold("Cannot reacquire aircraft from parked pose");
    }
    // Slight changes in viewpoint can move a distorted or undersampled
    // marker off a bad pixel boundary. Never translate to hunt for a fix.
    constexpr float offsets[] = {0, 0.18f, -0.18f, 0.32f, -0.32f};
    float sign = p.y * p.x > 0 ? -1.f : 1.f;
    float error = wrap(wrap(bearing(look_ - p) - yaw) + sign * offsets[scan_]);
    if (std::abs(error) > 0.095f) {
      fixes_ = 0;
      looking_since_ = 0;
      return move(0, std::clamp(2.1f * error, -0.8f, 0.8f));
    }
    command_ = {};
    if (!looking_since_) {
      looking_since_ = now;
    }
    if (!still_ || !last_fix_ || now - last_fix_ > 350000) {
      fixes_ = 0;
      if (now - looking_since_ >= 700000 && scan_ < 4) {
        ++scan_;
        looking_since_ = 0;
      }
    } else if (accepted_ && ++fixes_ >= 3) {
      if (!approach(p, other_, route_)) {
        return hold("No clear route after visual correction");
      }
      next_ = 0;
      phase_ = resume_;
      phase_start_ = now;
    }
    return {};
  }

  if (phase_ == Phase::TRANSIT) {
    // Around a fin the camera can point away from the aircraft. Stop, turn
    // back to the tag map and correct drift before committing to another leg.
    if (travel_ - last_fix_travel_ > 0.29f || now - last_fix_ > 8500000) {
      acquire(now, Phase::TRANSIT);
      return {};
    }
    if (now - phase_start_ > 45000000) {
      return hold("Return transit timed out");
    }
    Point waypoint = route_.points[next_];
    bool last = next_ + 1 == route_.count;
    // The base moves when the rover pivots. Deliver the driven axle to
    // the staging pose so the final turn cannot orbit the waypoint.
    Point delta = waypoint - (p + forward * geometry_.axle_ahead);
    if (last) {
      delta = delta + direction(dock_.yaw) * geometry_.axle_ahead;
    }
    if (delta.length() < (last ? 0.030f : 0.035f)) {
      if (!last) {
        ++next_;
      } else {
        phase_ = Phase::ALIGN;
        phase_start_ = now;
        fixes_ = 0;
      }
      command_ = {};
      return {};
    }
    float error = wrap(bearing(delta) - yaw);
    float speed = std::min(0.091f, 0.95f * delta.length()) * std::clamp(1.0f - 2.3f * std::abs(error), 0.f, 1.f);
    return move(speed, std::clamp(2.4f * error, -0.85f, 0.85f));
  }

  // Only tag 21 identifies the actual docking station. Require repeated
  // observations before the final approach and again at a verified stop.
  if (phase_ == Phase::ALIGN) {
    if (now - phase_start_ > 7000000) {
      return hold("Cannot align on front spar");
    }
    float error = wrap(bearing(dock_.xy - p) - yaw);
    if (std::abs(error) > 0.045f) {
      fixes_ = 0;
      return move(0, std::clamp(2.f * error, -0.65f, 0.65f));
    }
    command_ = {};
    if (!still_ || !front_fix_ || now - front_fix_ > 350000) {
      fixes_ = 0;
    } else if (accepted_ && ++fixes_ >= 3) {
      phase_ = Phase::DOCK;
      phase_start_ = now;
    }
    return {};
  }

  if (!front_fix_ || now - front_fix_ > 550000 || now - phase_start_ > 18000000) {
    return hold("Lost spar or final approach timed out");
  }
  Point delta = dock_.xy - p;
  Point axis = direction(dock_.yaw);
  float remaining = delta.dot(axis);
  float lateral = delta.y * axis.x - delta.x * axis.y;
  if (remaining < -limits_.stop_x || std::abs(lateral) > 0.095f || distance < 0.25f) {
    return hold("Missed docking corridor");
  }
  if (now - front_fix_ > 260000) {
    command_ = {};
    settled_ = 0;
    fixes_ = 0;
    return {};
  }

  if (phase_ == Phase::DOCK) {
    // The driven axle leads the base. Aim the axle slightly beyond the
    // desired base pose to avoid steering reversals at short range.
    Point axle_error = delta + (axis - forward) * geometry_.axle_ahead;
    float lookahead = std::max(0.065f, axle_error.dot(axis));
    float cross = axle_error.y * axis.x - axle_error.x * axis.y;
    float heading_error = wrap(dock_.yaw - yaw);
    float turn = heading_error + std::clamp(std::atan2(cross, lookahead), -0.28f, 0.28f);
    float speed = std::clamp(0.85f * remaining, 0.f, 0.052f);
    if (remaining <= limits_.stop_x * 0.5f) {
      if (std::abs(heading_error) > limits_.stop_yaw * 0.55f) {
        return move(0, std::clamp(2.f * heading_error, -0.34f, 0.34f));
      }
      phase_ = Phase::VERIFY;
      settled_ = 0;
      fixes_ = 0;
      command_ = {};
      return {};
    }
    return move(speed * std::clamp(1.f - 2.f * std::abs(turn), 0.f, 1.f), std::clamp(2.f * turn, -0.55f, 0.55f));
  }

  command_ = {};
  if (!still_ || !in_dock(estimate_) || (accepted_ && !in_dock(s.camera_base))) {
    settled_ = 0;
    fixes_ = 0;
  } else if (accepted_) {
    if (!settled_) {
      settled_ = now;
    }
    if (++fixes_ >= 4 && now - settled_ >= 650000) {
      phase_ = Phase::READY;
    }
  }
  return {};
}
}  // namespace parking
