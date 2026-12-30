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
  return (p - nearest_airframe(p)).length() - RADIUS;
}

// The rover pivots at the axle ahead of the center used for clearance.
// Use the same rigid motion for the estimate and every wheel projection.
static Point moved_base(Pose start, float ds, float turn, float arm)
{
  return start.xy + direction(start.yaw + turn / 2) * ds + (direction(start.yaw) - direction(start.yaw + turn)) * arm;
}

constexpr float MAX_WHEEL_RATE = 7.0f;
constexpr float MAX_WHEEL_ACCEL = 12.0f;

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
    advance_ = ds;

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
    estimate_.xy = moved_base(estimate_, ds, turn, geometry_.axle_ahead);
    estimate_.yaw = wrap(yaw + turn);
  }
  previous_ = s.now_us;
  left_ = s.left_ticks;
  right_ = s.right_ticks;
  return true;
}

bool Pilot::can_align_survey() const
{
  // During a pivot the driven axle is the common point between the
  // saved survey and the new camera frame. A translation breaks the tie.
  return phase_ == Phase::ACQUIRE && !survey_aligned_ && travel_ < 0.005f && parked_axle_.length() > 0.45f;
}

void Pilot::align_survey(Pose fix)
{
  const bool near_edge = edge_gap(estimate_.xy) < RESERVE + 0.070f;
  Point observed = estimate_.xy + direction(estimate_.yaw) * geometry_.axle_ahead;
  if (near_edge) {
    // The filter still carries much of the original aircraft heading.
    const Point current = fix.xy + direction(fix.yaw) * geometry_.axle_ahead;
    observed = (observed + current) * 0.5f;
  }
  // Rotate the local pad about the plane by at most two degrees.
  const Point a = parked_axle_;
  const float residual = std::atan2(a.x * observed.y - a.y * observed.x, a.dot(observed));
  // Give an angular residual less weight close to the aircraft. A fixed
  // position error contributes an angle proportional to 1 / range.
  // The 0.85 m baseline gives this correction half weight.
  constexpr float baseline = 0.85f;
  const float gain = std::min(0.8f, a.dot(a) / (a.dot(a) + baseline * baseline));
  const Point rot = direction(std::clamp(gain * residual, -0.035f, 0.035f));
  const auto rotate = [rot](Point v) -> Point { return {v.x * rot.x - v.y * rot.y, v.y * rot.x + v.x * rot.y}; };
  // Both landings have position error. Near an edge, attribute only
  // half of the remaining discrepancy to the pad, up to 25 mm once.
  // Keep the moving reserve, peer, telemetry and saved record intact.
  Point shift{};
  if (near_edge) {
    shift = (observed - rotate(a)) * 0.5f;
    const float length = shift.length();
    if (length > 0.025f) {
      shift = shift * (0.025f / length);
    }
  }
  for (int i = 0; i < 4; ++i) {
    normals_[i] = rotate(normals_[i]);
    distances_[i] += normals_[i].dot(shift);
  }
  survey_aligned_ = true;
}

void Pilot::correct(const Sample& s)
{
  accepted_ = false;
  if (s.camera_us <= last_fix_ || s.camera_us > s.now_us || s.now_us - s.camera_us > 150000) {
    return;
  }
  Pose fix = s.camera_base;
  if (returning_ && start_ != s.now_us) {
    // Apply only the known portion of wheel and gyro motion after exposure.
    float lag = std::min(dt_, (s.now_us - s.camera_us) * 1e-6f);
    float dyaw = s.gyro_z * lag;
    fix.xy = fix.xy + direction(fix.yaw + 0.5f * dyaw) * (advance_ * lag / dt_) +
             (direction(fix.yaw) - direction(fix.yaw + dyaw)) * geometry_.axle_ahead;
    fix.yaw = wrap(fix.yaw + dyaw);
  }
  Point delta = fix.xy - estimate_.xy;
  float angle = wrap(fix.yaw - estimate_.yaw);
  constexpr uint32_t mapped = 0xffu << 20;
  constexpr uint32_t front = 7u << 20;
  constexpr uint32_t rear = 7u << 23;
  constexpr uint32_t fins = 3u << 26;
  constexpr uint32_t spar = 1u << 21;
  bool single = !(s.tags & (s.tags - 1));
  const bool single_wing = returning_ && single && (s.tags & ((5u << 20) | (5u << 23)));
  if (!(s.tags & mapped) || (s.tags & ~mapped) || ((s.tags & front) && (s.tags & rear)) || (s.tags & fins) == fins ||
      !(std::abs(s.camera_base.yaw) <= TAU / 2 + 1e-5f) || ((s.tags & front) && s.camera_base.xy.x >= 0) ||
      ((s.tags & rear) && s.camera_base.xy.x <= 0)) {
    return;
  }
  // A close dock-side print can stay in the image when a turn hides
  // the spar. Use it sparingly on a known track through a narrow lane.
  // It cannot start capture, align the survey or authorize docking.
  const bool near_wing = single_wing && tight_lane_ && phase_ == Phase::TRANSIT && std::abs(estimate_.xy.y) < 0.45f &&
                         travel_ - last_fix_travel_ > 0.10f && position_seen_ && last_fix_ && estimate_.xy.x < -0.24f &&
                         s.camera_base.xy.x < -0.24f &&
                         std::max(estimate_.xy.length(), s.camera_base.xy.length()) < 0.65f &&
                         delta.length() <= 0.025f && std::abs(angle) < 0.08f;
  const bool bearing_only = single_wing && !near_wing;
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
    // The wide part of a wing can leave only tag 21 visible on a
    // diagonal approach. Outside the usual close range require the
    // same 40 mm / 0.10 rad agreement as the single-spar camera fit.
    // Acquisition still requires three distinct stationary fixes.
    if (single && s.tags == spar && !front_fix_) {
      const float range = std::max(estimate_.xy.length(), s.camera_base.xy.length());
      if (estimate_.xy.x >= -0.24f || s.camera_base.xy.x >= -0.24f || range > 0.65f ||
          (range > 0.55f && (delta.length() > 0.04f || std::abs(angle) > 0.10f))) {
        return;
      }
    }
    // Only after an unsuccessful initial scan, from a known distant
    // parking spot, use an isolated wing as a bearing. A bearing alone cannot
    // update position or extend an odometry leg.
    if (bearing_only && (phase_ != Phase::ACQUIRE || travel_ > 0.005f || s.now_us - start_ < 1500000 ||
                         estimate_.xy.length() < 1.65f || s.camera_base.xy.length() < 1.65f ||
                         std::abs(estimate_.xy.x) < 0.75f || std::abs(angle) > 0.17f || delta.length() > 0.025f)) {
      return;
    }
    // When rounding the gear side, the rear spar can fill the whole
    // view. A resolved tag 24 can renew an existing transit fix at a
    // stop. It cannot start a drive, align, dock or count as tag 21.
    const bool rear_spar = s.tags == (1u << 24) && phase_ == Phase::ACQUIRE && travel_ > 0.05f && position_seen_ &&
                           estimate_.xy.x > 0.24f && s.camera_base.xy.x > 0.24f &&
                           std::max(estimate_.xy.length(), s.camera_base.xy.length()) <= 0.65f &&
                           delta.length() <= 0.04f && std::abs(angle) <= 0.10f;
    if (single && !single_wing && !rear_spar && s.tags != spar && !(s.tags & fins)) {
      return;
    }
  }
  // A distant fin or wing may have supplied a bearing only. Keep the
  // original position tolerance for the first multi-tag fix before
  // driving. The tighter heading check still applies after a bearing.
  const bool first_pair = !single && !position_seen_ && phase_ == Phase::ACQUIRE && travel_ < 0.005f;
  float gate = returning_ && (!last_fix_ || first_pair) ? 0.14f : 0.10f;
  if (delta.length() < gate && std::abs(angle) < (returning_ && !last_fix_ ? 0.35f : 0.22f)) {
    const uint32_t id = bearing_only ? s.tags : 0;
    if (id != wing_lock_ || (bearing_only && s.camera_us - last_fix_ > 350000)) {
      fixes_ = 0;
      wing_lock_ = id;
    }
    // A distant isolated fin constrains bearing. Applying its weak range
    // estimate as a position fix on every frame compounds shutter delay.
    Point fin{-0.048f, std::copysign(0.410f, s.camera_base.xy.y)};
    if (!bearing_only && !(single && (s.tags & fins) && (s.camera_base.xy - fin).length() > 0.75f)) {
      if (returning_ && !position_seen_) {
        // A distant fin may have supplied only a bearing. The first
        // range fix then includes drift from driving on the saved pose.
        // Reserve up to 20 mm extra after a long blind start.
        late_fix_margin_ = std::clamp((travel_ - 0.20f) * 0.20f, 0.f, 0.020f);
        shifted_fix_ = delta.length() > 0.015f;
      }
      position_seen_ = true;
      estimate_.xy = estimate_.xy + delta * (near_wing ? 0.18f : 0.40f);
    }
    estimate_.yaw = wrap(estimate_.yaw + (near_wing ? 0.20f : 0.35f) * angle);
    // Two distinct, stationary multi-tag frames must agree with the
    // motion estimate before we update the surveyed pad in this frame.
    if (returning_ && !single && still_ && can_align_survey()) {
      if (first_pair_us_ && s.camera_us - first_pair_us_ <= 350000) {
        align_survey(fix);
      }
      first_pair_us_ = s.camera_us;
    }
    last_fix_ = s.camera_us;
    last_fix_travel_ = travel_;
    if (s.tags & (1u << 21)) {
      front_fix_ = s.camera_us;
    }
    accepted_ = true;
  }
}

// Most turns need only the ordinary wheel ramp. Near an obstacle, a
// pivot about the leading axle can swing the rear out of the passage.
// Test braking, coasting and accelerating each wheel for one tick.
// This is an adjustment to the route follower. The watchdog projection
// in move() still checks the resulting command before it goes out.
WheelDrive::Pair Pilot::steer_clear(WheelDrive::Pair nominal, float speed, float turn, float allowance) const
{
  auto risk = [&](WheelDrive::Pair wheels) {
    const float v = geometry_.radius * 0.5f * (wheels.right + wheels.left);
    const float omega = geometry_.radius * (wheels.right - wheels.left) / geometry_.track;
    // Rank by the largest shortfall per second, keeping 2 mm spare.
    float penalty = 0.f;
    for (float dt : {0.15f, 0.30f}) {
      const Point p = moved_base(estimate_, v * dt, omega * dt, geometry_.axle_ahead);
      const float rim = open_lane_ ? std::max(0.008f, edge_floor_) : DRIVE_EDGE;
      const float side = phase_ == Phase::ALIGN ? 0.008f : (open_lane_ ? 0.021f : TRANSIT_GAP);
      float room = std::min(edge_gap(p) - rim - allowance, gap(p) - side);
      if (other_.present) {
        const float steering_peer = close_pass_ ? NEAR_PEER + 0.010f : PEER_DISTANCE;
        room = std::min(room, (p - other_.xy).length() - steering_peer - (open_lane_ ? 0.011f : 0.f));
      }
      penalty = std::max(penalty, (0.002f - room) / dt);
    }
    return penalty;
  };
  const float original = risk(nominal);
  if (original <= 0.f) {
    return nominal;
  }

  WheelDrive::Pair best = nominal;
  float best_cost = 1000.f;
  auto ramp = [this](float rate, float acceleration) {
    return std::clamp(rate + dt_ * acceleration, -MAX_WHEEL_RATE, MAX_WHEEL_RATE);
  };
  for (float left : {-MAX_WHEEL_ACCEL, 0.f, MAX_WHEEL_ACCEL}) {
    for (float right : {-MAX_WHEEL_ACCEL, 0.f, MAX_WHEEL_ACCEL}) {
      const WheelDrive::Pair next{ramp(command_.left, left), ramp(command_.right, right)};
      const float v = geometry_.radius * 0.5f * (next.right + next.left);
      const float omega = geometry_.radius * (next.right - next.left) / geometry_.track;
      if (v < -0.040f || v > 0.095f || std::abs(omega) > 1.05f) {
        continue;
      }
      // Compare changes in speed and the lateral velocity 90 mm ahead.
      // Prefer staying on course among maneuvers that improve clearance.
      const float penalty = risk(next);
      const float cost = std::hypot(v - speed, 0.09f * (omega - turn)) + 13.f * penalty;
      if (penalty < original && cost < best_cost) {
        best = next;
        best_cost = cost;
      }
    }
  }
  return best;
}

WheelDrive::Pair Pilot::move(float speed, float turn)
{
  const float correction = geometry_.track * turn / 2;
  const float scale = std::max(geometry_.radius, (std::abs(speed) + std::abs(correction)) / MAX_WHEEL_RATE);
  auto ramp = [this, scale](float request, float previous) {
    const float limit = MAX_WHEEL_ACCEL * dt_;
    const float next = std::clamp(request / scale, previous - limit, previous + limit);
    return std::clamp(next, -MAX_WHEEL_RATE, MAX_WHEEL_RATE);
  };
  WheelDrive::Pair next{ramp(speed - correction, command_.left), ramp(speed + correction, command_.right)};
  // After a noticeable first correction, allow an extra 5 mm for
  // accumulated drift over a long gap between fixes. After a late
  // first range fix, build up the larger allowance over the next
  // 100 mm of travel each time the camera loses the aircraft.
  const bool late = late_fix_margin_ > 0.005f;
  float allowance = late ? late_fix_margin_ * std::clamp((travel_ - last_fix_travel_) / 0.100f, 0.f, 1.f) : 0.f;
  if (!late && shifted_fix_ && previous_ - last_fix_ > 5000000) {
    allowance = std::clamp((travel_ - last_fix_travel_ - 0.10f) * 0.05f, 0.f, 0.005f);
  }
  // For a longer leg between visual locks, steer before the normal
  // 8 mm cushion is spent. A small heading error accumulates sideways
  // drift even when the wheel and gyro turns agree.
  float drift = 0.f;
  if (open_lane_ && phase_ == Phase::TRANSIT) {
    drift = std::clamp((travel_ - last_fix_travel_ - 0.22f) * 0.040f, 0.f, 0.011f);
    allowance = std::max(allowance, drift);
  }
  const bool approach_turn = open_lane_ && phase_ == Phase::ALIGN &&
                             (edge_gap(estimate_.xy) < 0.075f ||
                              (other_.present && (other_.xy - estimate_.xy).length() < PEER_DISTANCE + 0.055f));
  if ((phase_ == Phase::TRANSIT || approach_turn) &&
      (open_lane_ || edge_gap(estimate_.xy) < 0.245f || gap(estimate_.xy) < 0.145f)) {
    // During final alignment the rover is pivoting for a fresh fix. A
    // large transit allowance here would turn the pivot into a drive.
    const float steering_margin = phase_ == Phase::ALIGN ? std::min(allowance, 0.003f) : allowance;
    next = steer_clear(next, speed, turn, steering_margin);
  }

  // Project through the drive watchdog interval. A physical stopping
  // distance still needs to be measured under load.
  const bool transit = phase_ == Phase::ACQUIRE || phase_ == Phase::TRANSIT;
  // When the camera turns to look back, the rear can cross an
  // edge even at zero forward speed. Keep 2 mm for steering.
  const bool pivot = phase_ == Phase::ACQUIRE && allowance > 0;
  const bool protect = pivot || (transit && late && allowance > 0.005f);
  float edge = protect ? edge_floor_ + std::max(0.f, allowance - 0.002f) : std::max(0.f, edge_floor_ - 0.010f);
  if (drift > 0.f) {
    edge = std::max(edge, drift + 0.004f);
  }
  // An offset pivot after an encoder-only leg spends the most edge room.
  // Budget for drift in proportion to the distance since the last fix.
  if (open_lane_ && phase_ == Phase::ACQUIRE && travel_ > 0.010f) {
    edge = std::max(edge, 0.007f + std::min(0.014f, 0.030f * (travel_ - last_fix_travel_)));
  }
  // A surveyed edge may be the only side with room to pivot. In the compact
  // profile, spend the preferred tracking allowance only on a checked turn.
  if (returning_ && limits_.compact_delivery && open_lane_ && transit) {
    edge = std::min(edge, std::max(edge_floor_, 0.005f));
  }
  for (float dt : {0.1f, 0.2f, 0.3f}) {
    const float ds = (next.left + next.right) * geometry_.radius * dt * 0.5f;
    const float dyaw = (next.right - next.left) * geometry_.radius * dt / geometry_.track;
    const Point end = moved_base(estimate_, ds, dyaw, geometry_.axle_ahead);
    if (!clear(end, edge, transit ? swing_gap() : 0.006f)) {
      return hold("Command would cross a clearance limit");
    }
  }
  command_ = next;
  return command_;
}

WheelDrive::Pair Pilot::hold(const char* reason)
{
  phase_ = Phase::HOLD;
  reason_ = reason;
  return {};
}

Pilot::Guidance Pilot::guidance(Pose base, Point waypoint, bool final, bool stale)
{
  const Point delta = waypoint - base.xy;
  const float distance = delta.length();
  const float bearing = std::atan2(-base.xy.y, -base.xy.x);
  const Point axis = direction(bearing);
  // When approaching the target, avoid chasing a noisy final centimetre
  // out of view. Verify the stop with fresh tags after turning about the axle.
  Point after_turn = base.xy + (direction(base.yaw) - axis) * geometry_.axle_ahead;
  // Reserve part of a short exchange's 20 mm stopping allowance for
  // the swing about the axle while looking for the second print.
  const bool tight = short_stop_ || (other_.present && park_gap_ < STANDARD_GAP && waypoint.length() <= SHORT_RANGE);
  // A last steering correction near an edge can eat the remaining
  // margin. Settle early if the predicted pivot ends inside the
  // parking tolerance and still leaves room for a fresh measurement.
  const bool edge_stop = !tight && edge_gap(base.xy) < RESERVE + 0.055f && distance <= 0.030f &&
                         gap(after_turn) >= park_gap_ + 0.010f && (waypoint - after_turn).length() < 0.034f &&
                         edge_gap(after_turn) >= DOCK_EDGE_GAP;
  // A stale fix near the goal can be accurate enough to stop, yet leave
  // too little room for the waiting rover to start its return. Reacquire
  // before accepting that shortcut if the predicted pivot crowds the peer.
  // A turn beside the waiting rover can be closer than a final stop.
  // Avoid alternating forward corrections and reverse commands while
  // trying to open more space than that waypoint actually offers.
  const bool passing = !final && other_.present && limits_.track_wing && gap(waypoint) >= 0.18f;
  const float peer_room = passing ? std::clamp((waypoint - other_.xy).length() - 0.010f, 0.292f, 0.345f) : 0.345f;
  const bool room_after_turn = !other_.present || (after_turn - other_.xy).length() >= peer_room;
  // A narrow passage may disappear if we stop short on an old fix.
  // Use the short parking allowance until the camera sees us again.
  const float stale_limit = (tight || (recovery_ && other_.present)) ? 0.020f : 0.060f;
  if (final &&
      (edge_stop || distance <= (tight ? 0.008f : 0.018f) ||
       (stale && room_after_turn && (waypoint - after_turn).length() <= stale_limit && gap(after_turn) >= park_gap_))) {
    return {0, 0, true};
  }
  if (stale) {
    // A lost wing can leave the spar just beyond the lens. A zero-speed
    // pivot has more wheel authority than a moving turn. Use it to bring
    // the spar back into view inside the existing outage deadline. Keep
    // the wheel ramps, swept clearance check and stop distance in force.
    return {0, std::clamp(3.f * wrap(bearing - base.yaw), -1.10f, 1.10f), false};
  }

  // The base swings around the drive axle during a turn. Judge the
  // residual from where it will sit when facing the spar again.
  Point aim = waypoint - after_turn;
  float axial = aim.dot(axis);
  float lateral = std::abs(aim.x * axis.y - aim.y * axis.x);
  // Near the edge allow one rover length on either side of the pivot
  // for an angled correction. Keep driving forward until the remaining
  // reverse fits comfortably in view. Separate entry and exit thresholds
  // keep tag noise from switching directions at the same point.
  bool reset =
      edge_gap(base.xy) < RESERVE + 0.035f + geometry_.axle_ahead && lateral + std::tan(0.52f) * axial > 0.018f;
  // A detour can also miss a waypoint laterally after briefly losing
  // the wing. Correct before backing past it toward the waiting rover.
  // Never carry that forward correction onto the next reverse leg.
  if (correcting_ && (waypoint - correction_target_).length() > 0.001f) {
    correcting_ = false;
  }
  // When the dock itself is against an edge, the initial turn must
  // clear the wing before we can make a forward edge correction.
  // After a detour, correct earlier when the rear would swing out of the pad.
  // On the tightest route there may be no point with the full 120 mm
  // cushion before the turn. Start while there is still room to roll.
  const float bend_margin = RESERVE + (tight_lane_ ? 0.055f : 0.045f);
  const bool last_bend = route_.count > 1 && edge_gap(after_turn) < bend_margin;
  const float room_before_roll = tight_lane_ && last_bend ? 0.094f : RESERVE;
  // A short side exit can place the peer in the path of the rear
  // of the rover. Move forward to correct a closing approach while
  // there is still room in front of the wing.
  const bool crowding = (recovery_ || (route_.count > 1 && reverse_x_ > EARLY_REVERSE_X)) && other_.present &&
                        gap(base.xy) > RESERVE && !room_after_turn &&
                        (after_turn - other_.xy).length() < (base.xy - other_.xy).length();
  if (crowding || (distance < 0.15f && axial > 0) ||
      (final && reset && gap(base.xy) > room_before_roll && (distance < 0.42f || last_bend))) {
    correction_target_ = waypoint;
    correcting_ = true;
  }
  // End a forward correction early if it runs out of room at the
  // wing. Resume backing toward the same goal while the spar is visible.
  constexpr float correction_room = 0.090f;
  if (correcting_ && ((axial < 0 && lateral + std::tan(0.46f) * axial < 0.007f) || gap(base.xy) < correction_room)) {
    correcting_ = false;
  }
  if (correcting_) {
    float off = wrap(std::atan2(aim.y, aim.x) - bearing);
    float error = wrap(bearing + std::clamp(off, -0.50f, 0.50f) - base.yaw);
    float speed = std::min(0.045f, distance) * std::clamp(1.f - 2.f * std::abs(error), 0.f, 1.f);
    // Turning about the front axle can swing the base across the
    // boundary. Roll forward during a corrective turn if that moves
    // inward, away from the edge, and there is space in front.
    Point ahead = base.xy + direction(base.yaw) * 0.015f;
    // On a short side exit, keep rolling into the last 15 mm of the
    // correction if a stationary pivot would spend the edge margin.
    const bool tight_turn = tight_lane_ && edge_gap(after_turn) < DRIVE_EDGE + 0.012f;
    const bool leaving_edge = edge_gap(base.xy) < RESERVE + 0.08f && edge_gap(ahead) >= edge_gap(base.xy) &&
                              gap(ahead) >= (tight_turn ? correction_room : NARROW_GAP) &&
                              distance > (tight_turn ? 0.015f : 0.04f) &&
                              (!other_.present || (ahead - other_.xy).length() > 0.30f);
    // A pure pivot can also swing the rear toward the waiting rover.
    // Roll only if this increases separation and the nose has room.
    const float separation = (base.xy - other_.xy).length();
    const bool leaving_peer = other_.present && separation < peer_room && gap(ahead) >= correction_room &&
                              edge_gap(ahead) >= DRIVE_EDGE && distance > 0.020f &&
                              (ahead - other_.xy).length() > separation;
    // Near the boundary use more of the wheel speed for moving
    // inward and less for yaw. The trailing base then swings out less.
    const bool roll = tight_turn && leaving_edge;
    if (leaving_edge || leaving_peer) {
      speed = std::max(speed, roll ? 0.060f : 0.04f);
    }
    const float rate = roll ? 0.60f : 0.85f;
    return {speed, std::clamp(2.2f * error, -rate, rate), false};
  }
  Point reverse = delta;
  limit_reverse(base.xy, reverse);
  float error = wrap(std::atan2(-reverse.y, -reverse.x) - base.yaw);
  float speed = std::min(0.092f, distance) * std::clamp(1.f - 1.6f * std::abs(error), 0.f, 1.f);
  return {-speed, std::clamp(2.2f * error, -0.85f, 0.85f), false};
}

WheelDrive::Pair Pilot::step(const Sample& s)
{
  accepted_ = false;
  if (phase_ == Phase::HOLD || phase_ == Phase::READY) {
    return {};
  }
  if (transit_delivery_) {
    return hold("Turning deliveries require the tracked companion controller");
  }
  if (!predict(s)) {
    return hold("Bad feedback, lost telemetry or time limit");
  }
  correct(s);
  Point p = estimate_.xy;
  // At rest during first lock the new raw observation need only clear
  // the edge reserve. Keep the extra moving and fused margins in force.
  const bool stopped_lock = phase_ == Phase::ACQUIRE && still_ && travel_ < 0.005f;
  if ((survey_brake_us_ && !survey_aligned_) || !clear(p, edge_floor_, 0.006f) ||
      (accepted_ && !clear(s.camera_base.xy, std::max(0.f, edge_floor_ - (stopped_lock ? 0.025f : 0.015f)), 0.004f))) {
    // A pair received during the first pivot can put the surveyed
    // edge just inside the expected buffer. Brake and wait for the
    // second stationary pair. This branch only returns zero. Both
    // estimates must clear the normal checks before motion resumes.
    const bool braking_pair = (still_ || command_.left != 0 || command_.right != 0) && (s.tags & (s.tags - 1));
    const float pending_edge = std::max(0.f, edge_floor_ - (braking_pair ? 0.050f : 0.025f));
    if (can_align_survey() && (!survey_brake_us_ || s.now_us - survey_brake_us_ < 1500000) &&
        s.now_us - phase_start_ <= 9500000 && clear(p, std::max(0.f, edge_floor_ - 0.025f), TRANSIT_GAP) &&
        (!accepted_ || clear(s.camera_base.xy, pending_edge, TRANSIT_GAP))) {
      // Missing frames between those two fixes must not restart a scan.
      // The first pair may appear well into a long initial pivot.
      // Start the short brake timer here. Never reset it on dropouts.
      if (!survey_brake_us_) {
        survey_brake_us_ = s.now_us;
      }
      fixes_ = 0;
      command_ = {};
      return {};
    }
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
    if (!last_fix_ || p.x > reverse_switch()) {
      return move(-reverse_speed(), -2 * estimate_.yaw);
    }
    phase_ = Phase::DRIVE;
  }
  // Do not settle or save a parking record at an intermediate detour.
  while (next_ + 1 < route_.count && (route_.points[next_] - p).length() <= 0.025f) {
    ++next_;
  }
  if (phase_ == Phase::DRIVE) {
    Guidance guide =
        guidance(estimate_, route_.points[next_], next_ + 1 == route_.count, s.now_us - last_fix_ >= 250000);
    if (!guide.settle) {
      return move(guide.speed, guide.turn);
    }
  }

  float bearing = std::atan2(-p.y, -p.x);
  float distance = (target_ - p).length();
  phase_ = Phase::SETTLE;
  float error = wrap(bearing - estimate_.yaw);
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
    if (distance > 0.075f || (target_ - measured).length() > 0.075f || gap(p) < park_gap_ ||
        gap(measured) < park_gap_ || edge_gap(measured) < std::max(0.f, edge_floor_ - 0.025f)) {
      return hold("Parked fix outside margins");
    }
    phase_ = Phase::READY;
  }
  return {};
}

}  // namespace parking
