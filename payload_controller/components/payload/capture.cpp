#include <algorithm>
#include <cmath>

#include "parking.hpp"

namespace parking
{
namespace
{
// Aim slightly farther from the wing than the live guard when
// steering off an edge. This still leaves space to look back at a fin.
constexpr float GUIDE_GAP = TRANSIT_GAP + 0.012f;
// Leave a 7 mm steering allowance for the final narrow turn.
constexpr float TURN_GAP = TRANSIT_GAP + 0.007f;

Point scan_target(Point p)
{
  return std::abs(p.x) < 0.22f && std::abs(p.y) > 0.5f ? Point{-0.048f, std::copysign(0.41f, p.y)} : Point{};
}

float bearing(Point p)
{
  return std::atan2(p.y, p.x);
}

// The driven axle leads the base. A straight command toward a waypoint
// just past a fin can cut inside its rounded corner. Steer along the
// nearer tangent until the waypoint is again directly reachable.
Point clear_fin(Point axle, Point delta, bool near, float transit)
{
  if (std::abs(axle.x) <= HALF_PLANE.x || std::abs(axle.y) <= HALF_PLANE.y) {
    return delta;
  }
  const Point corner{std::copysign(HALF_PLANE.x, axle.x), std::copysign(HALF_PLANE.y, axle.y)};
  const Point radial = axle - corner;
  const float guard = RADIUS + transit + (near ? 0.007f : 0.015f);
  const float radius = radial.length(), length = delta.length();
  // Inside the preferred circle use a perpendicular step (zero inward component).
  const float inward = std::sqrt(std::max(0.f, radius * radius - guard * guard));
  if (radius <= RADIUS || inward >= length || radial.dot(delta) >= -inward * length) {
    return delta;
  }
  const Point tangent{-radial.y, radial.x};
  const float side = std::copysign(std::min(guard, radius), tangent.dot(delta));
  return (tangent * side - radial * inward) * (length / (radius * radius));
}
}  // namespace

// Cruise and pivot faster only after the first 50 mm of travel,
// where a full turn has space on every side.
bool Pilot::open_space(Point axle) const
{
  return travel_ > 0.050f && gap(axle) > 0.125f && edge_gap(axle) > 0.265f &&
         (!other_.present || (other_.xy - axle).length() > 0.420f);
}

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
  look_ = scan_target(p);
  command_ = {};
}

bool Pilot::in_dock(Pose p) const
{
  return std::abs(p.xy.x - dock_.xy.x) <= limits_.stop_x && std::abs(p.xy.y - dock_.xy.y) <= limits_.stop_y &&
         std::abs(wrap(p.yaw - dock_.yaw)) <= limits_.stop_yaw;
}

// Push a steering point away from a nearby edge so the base has room to
// pivot around its axle. Ignore the bias if it crowds either obstacle.
Point Pilot::turn_target(Point point, float room, float limit) const
{
  Point target = point;
  for (int i = 0; i < 4; ++i) {
    const auto n = normals_[i];
    const float remaining = n.dot(target) - distances_[i] - RADIUS;
    target = target + n * std::clamp(room - remaining, 0.f, limit);
  }
  // The whole shift may put the guide inside the wing buffer. Try
  // progressively smaller shifts before giving up the extra turn room.
  constexpr int STEPS = 8;
  for (int i = STEPS; i > 0; --i) {
    const Point shifted = i == STEPS ? target : point + (target - point) * (static_cast<float>(i) / STEPS);
    if (clear(
            shifted, turn_edge() + 0.020f,
            open_lane_    ? transit_gap() + 0.010f
            : tight_lane_ ? TURN_GAP
                          : GUIDE_GAP
        ) &&
        (!other_.present || (shifted - other_.xy).length() >= 0.315f)) {
      return shifted;
    }
  }
  return point;
}

Point Pilot::stage_target(Point axle, Point waypoint, bool narrow) const
{
  // The axle leads the body. On a very short final straight, aiming
  // the axle at its final heading too soon can put the base against
  // the wing during a sideways approach. Leave space for the pivot.
  const Point axis = direction(dock_.yaw);
  Point aim = waypoint + axis * geometry_.axle_ahead;
  // Budget for the base after the turn, as well as for the axle.
  const float pivot_room = 0.009f * std::clamp((0.045f - (aim - axle).length()) / 0.025f, 0.f, 1.f);
  // Save a few millimeters for the camera correction while aligning
  // on the shortest approach. The final dock does not move.
  const float reserve = narrow && tight_lane_ ? 0.004f : 0.f;
  const float room = std::clamp(edge_gap(waypoint) - turn_edge() - pivot_room - reserve, -pivot_room, 0.007f);
  const float shift = std::min(
      room, std::max(
                (open_lane_    ? transit_gap() + 0.010f
                 : tight_lane_ ? TURN_GAP
                               : GUIDE_GAP) -
                    gap(aim),
                0.f
            )
  );
  const Point before = aim - axis * shift;
  if (open_lane_ && edge_gap(waypoint) < 0.105f) {
    // Cross the face parallel to the wing. At the final pivot the center
    // trails the driven axle by one arm. Split the available corridor
    // between that swing at the rim and the inside of the turn at the wing.
    // Leave the same allowance at the edge as at the wing when
    // the dock has that much space. On a shallower landing the axle
    // needs the full corridor just to turn into the final straight.
    const float rim = edge_gap(dock_.xy) >= CLOSE_TRANSIT ? std::max(turn_edge(), CLOSE_TRANSIT) : turn_edge();
    const float reach = std::clamp((edge_gap(waypoint) - rim - gap(aim) + transit_gap()) * 0.5f, -0.010f, 0.024f);
    if (reach > 0 || gap(aim) > transit_gap() - reach) {
      aim = aim - axis * reach;
    }
    return aim;
  }
  if (shift != 0 && edge_gap(before) >= turn_edge() && (shift > 0 || edge_gap(before) > edge_gap(aim)) &&
      (!other_.present || (before - other_.xy).length() >= PEER_DISTANCE + 0.030f)) {
    aim = before;
  }
  const Point delta = aim - axle;
  if (narrow && std::abs(axis.x * delta.y - axis.y * delta.x) >= 0.041f) {
    const Point guide = aim - axis * std::max(0.f, TURN_GAP - gap(aim));
    if (edge_gap(guide) >= turn_edge() && (!other_.present || (guide - other_.xy).length() >= PEER_DISTANCE + 0.03f)) {
      return guide;
    }
  }
  return aim;
}

WheelDrive::Pair Pilot::transit_step(int64_t now)
{
  const Point p = estimate_.xy;
  const float yaw = estimate_.yaw;
  const Point forward = direction(yaw);
  constexpr float SCAN_DISTANCE = 0.290f;
  // Around a fin the camera can point away from the aircraft. Stop, turn
  // back to the tag map and correct drift before committing to another leg.
  // A look back pivots the base about the driven axle. At a narrow
  // edge do it while the full swing still fits, before the normal
  // odometry limit forces a turn without enough room.
  const Point axle = p + forward * geometry_.axle_ahead;
  const float arm = geometry_.axle_ahead;
  const float edge = edge_gap(axle);
  const float since_fix = travel_ - last_fix_travel_;
  // Along the gear side the camera often faces away from the
  // prints. A slight diagonal there can otherwise trigger a full
  // turn and replan every 55 mm. Space out the optional scans while
  // following that face. Keep the usual limits on blind travel.
  const bool along_back = axle.x > HALF_PLANE.x && std::abs(axle.y) < HALF_PLANE.y && std::abs(forward.y) > 0.88f;
  const bool can_adjust = since_fix > (along_back ? 0.12f : 0.055f);
  const Point ahead = axle + forward * 0.018f;
  const float closing_threshold = gap(axle) < RESERVE + 0.010f ? (along_back ? 0.0025f : 0.0015f) : 0.f;
  const bool look_early = !open_lane_ && can_adjust && edge < 0.21f &&
                          edge >= RESERVE + 0.028f + geometry_.axle_ahead && edge_gap(ahead) < edge - closing_threshold;
  // In a passage between a fin and the parked rover, the next scan
  // swings the rear toward that rover. Refresh the heading before the
  // full blind leg can use up the space needed for the turn.
  const bool beside_fin = std::abs(axle.y) > HALF_PLANE.y + RADIUS && std::abs(axle.x) < HALF_PLANE.x;
  const bool closing_peer = !open_lane_ && other_.present && beside_fin && since_fix > 0.12f &&
                            (axle - other_.xy).length() < 0.345f &&
                            (ahead - other_.xy).length() < (axle - other_.xy).length();
  // On the dock side there may be too little room for a scan after
  // turning toward the spar. Update the pose while a pivot still fits.
  const bool front_scan = !open_lane_ && (recovery_ || tight_lane_) && axle.x < -HALF_PLANE.x &&
                          std::abs(axle.y) <= 0.265f && std::abs(axle.y) >= 0.160f && edge < 0.220f &&
                          since_fix > 0.075f && edge > turn_edge() + 0.024f && edge_gap(ahead) < edge + 0.00025f &&
                          forward.y * axle.y < 0;
  // The camera sits ahead of the axle. Looking back at the aircraft
  // swings the tail toward the rim or the parked rover. Take a fix
  // before entering that pinch, so the odometry budget spans the turn.
  if (open_lane_ && since_fix > 0.062f) {
    auto sweep_room = [&](Point hub) {
      const float rim = edge_gap(hub) - edge_floor_;
      const float peer = other_.present ? (hub - other_.xy).length() - PEER_DISTANCE : 10.f;
      return std::min(rim, peer) - arm;
    };
    const float space = sweep_room(axle);
    if (space >= 0.004f && space < 0.031f && sweep_room(ahead) < space - 0.001f) {
      acquire(now, Phase::TRANSIT);
      return {};
    }
  }
  // Farther out beside the fin, a stationary pivot to look back can
  // sweep the rear over an edge. Begin that turn on a forward arc
  // before the ordinary distance or time limit forces a stop.
  const auto age = now - last_fix_;
  const bool scan_due = age > 6400000;  // Leave 2.1 s to turn before the time limit.
  // In an edge passage, rotating in place can be more restrictive
  // than simply following the checked chord. Take the next fix at
  // the first opening. The extension is bounded in time AND distance,
  // requires a previous visual lock and never applies to final docking.
  const bool due = since_fix > SCAN_DISTANCE || age > 8500000;
  bool passing = false;
  if (open_lane_ && due && last_fix_ && age < 13000000 && since_fix < 0.46f && std::abs(turn_disagreement_) < 0.10f) {
    const float room =
        std::min(edge - edge_floor_, other_.present ? (axle - other_.xy).length() - PEER_DISTANCE : 10.f);
    passing = room < arm + 0.026f;
  }
  const bool near_edge = edge < 0.18f && axle.y * forward.y < 0 && scan_due;
  // A scan directly beside a fin can sweep the tail over the rim even
  // though both straight legs fit. Roll into the turn while the outward
  // leg still has room. The same drift and swept-body limits apply.
  if (open_lane_ && beside_fin && last_fix_ && edge < arm + 0.025f && since_fix > 0.29f && since_fix < 0.46f &&
      age < 12500000 && gap(p) > 0.045f && std::abs(turn_disagreement_) < 0.10f) {
    const float aim = wrap(bearing(Point{} - p) - yaw);
    if (std::abs(aim) > 0.45f && std::abs(aim) < 2.2f && edge_gap(axle - direction(yaw + aim) * arm) < 0.035f) {
      constexpr float rate = 0.76f;
      return move(1.6f * arm * rate, std::copysign(rate, aim));
    }
  }
  // Start rolling before a pivot would sweep the rear over the
  // boundary. Keep the scan time, travel and agreement gates above.
  if ((!due || passing) && (tight_lane_ || near_edge) && axle.x < -HALF_PLANE.x && std::abs(axle.y) > 0.32f &&
      edge < 0.20f && gap(p) > transit_gap() + 0.003f && since_fix < (open_lane_ ? 0.45f : 0.27f) &&
      age < (open_lane_ ? 12500000 : 8350000) && (since_fix > (open_lane_ ? 0.30f : 0.20f) || scan_due)) {
    const float aim = wrap(bearing(Point{} - p) - yaw);
    const Point after = axle - direction(yaw + aim) * geometry_.axle_ahead;
    if (std::abs(aim) > 0.35f && std::abs(aim) < 2.1f &&
        edge_gap(after) < turn_edge() + (open_lane_ ? 0.025f : 0.009f)) {
      constexpr float rate = 0.62f;
      return move(geometry_.axle_ahead * rate * 1.75f, std::copysign(rate, aim));
    }
  }
  if (front_scan || look_early || closing_peer || (due && !passing)) {
    acquire(now, Phase::TRANSIT);
    return {};
  }
  // A stream of single-tag fixes can keep transit active while the
  // controller shuttles between the wing buffer and the edge reserve.
  // If this leg has lasted 12 s in that pinch, keep its checked route
  // but allow the same steering room as an alternate edge approach.
  if (limits_.track_wing && !open_lane_ && now - phase_start_ > 12000000 && edge < DRIVE_EDGE + 0.030f &&
      gap(axle) < TRANSIT_GAP + 0.035f) {
    tight_lane_ = open_lane_ = true;
    edge_floor_ = std::min(edge_floor_, EDGE_ALLOWANCE);
  }
  if (now - phase_start_ > 45000000) {
    return hold("Return transit timed out");
  }
  // From the gear side, use a wider arc if the camera has been
  // looking away from the wing for most of the blind interval.
  // Budget another 10 mm for drift during the turn toward the fin.
  // The motion and observation limits apply throughout.
  const float span = std::abs(axle.y);
  const bool turning_in =
      edge < 0.21f && span > 0.38f && span < 0.605f && axle.y * forward.y > 0 && since_fix > 0.11f && scan_due;
  const float scan_edge = turn_edge() + geometry_.axle_ahead + (turning_in ? 0.018f : 0.008f);
  const bool near_back = since_fix > 0.195f && span < HALF_PLANE.y + 0.145f;
  if (!open_lane_ && (near_back || turning_in) && edge < scan_edge + 0.003f && gap(axle) < 0.130f &&
      axle.x > HALF_PLANE.x) {
    if (edge < scan_edge) {
      const float rate = turning_in ? 0.76f : 0.72f;
      const float aim = wrap(bearing(Point{} - p) - yaw);
      if (std::abs(aim) > 0.32f && gap(p) > transit_gap() + 0.003f) {
        const float radius = turning_in ? 1.5f * arm : std::min(arm, 0.040f);
        return move(radius * rate, std::copysign(rate, aim));
      }
    } else {
      acquire(now, Phase::TRANSIT);
      return {};
    }
  }
  // Aim the axle at the turn point. The original and adjusted turn
  // points both count within tolerance. Keep the final dock fixed.
  const Point waypoint = route_.points[next_];
  const bool last = next_ + 1 == route_.count;
  const float straight = last ? (waypoint - dock_.xy).length() : 0.f;
  const bool narrow = last && straight < 0.070f;
  const float swing = std::max(0.f, turn_edge() - EDGE_ALLOWANCE) + geometry_.axle_ahead;
  Point delta = waypoint - axle;
  if (last) {
    delta = stage_target(axle, waypoint, narrow) - axle;
    if (narrow) {
      const Point axis = direction(dock_.yaw);
      const float lateral = axis.x * delta.y - axis.y * delta.x;
      const float turn = wrap(dock_.yaw - yaw);
      const Point after = axle - axis * geometry_.axle_ahead;
      // If the dock points almost perpendicular to a nearby pad edge,
      // a stationary pivot swings the rear of the rover toward the edge.
      // Start with a wide rolling turn and tighten it as the rover aligns.
      const float along = delta.dot(axis);
      const bool edge_turn =
          tight_lane_ && arm > 0 && edge_gap(waypoint) < turn_edge() + 0.032f && edge_gap(after) < turn_edge() + 0.037f;
      if (edge_turn && std::abs(turn) > 0.6f && std::abs(turn) < 1.8f && along > (open_lane_ ? -0.034f : -0.006f) &&
          along < 0.080f && std::abs(lateral) < 0.095f) {
        bool perpendicular = false;
        for (Point normal : normals_) {
          perpendicular |= normal.dot(axis) > 0.94f;
        }
        // With u = 1 - cos(turn) and a radius linear in u, integrating
        // r(u) du gives the lateral travel still needed for this arc.
        const float bend = 1.f - std::cos(turn);
        const float radius = arm * (0.4f + 3.f * bend);
        const float sweep = 0.5f * (radius + 0.4f * arm) * bend;
        const float remaining = std::copysign(1.f, -turn) * lateral;
        const float excess = remaining - sweep;
        if (perpendicular && remaining > -0.0005f && excess < 0.010f) {
          const float rate = std::min(0.70f, 0.060f / radius);
          const float speed = std::clamp(radius * rate + 1.3f * excess, 0.f, 0.077f);
          return move(speed, std::copysign(rate, turn));
        }
      }
      // At this radius, finishing the turn sweeps the axle sideways
      // by r * (1 - cos(turn)). Starting sooner can make the pilot
      // turn back and forth while still short of the centerline.
      const float radius = std::min(geometry_.axle_ahead, 0.038f);
      const float reach = std::min(0.025f, 0.010f + radius * (1.f - std::cos(turn)));
      if (std::abs(lateral) < reach && std::abs(turn) > 0.45f && std::abs(turn) < 1.8f && delta.dot(axis) > 0 &&
          delta.length() < 0.060f && gap(p) >= transit_gap() && edge_gap(after) < turn_edge() + 0.011f) {
        // A pure pivot can put the rear over the edge. Roll into the
        // final heading, subject to the same command projection.
        constexpr float turn_rate = 0.60f;
        return move(radius * turn_rate, std::copysign(turn_rate, turn));
      }
    }
  } else if (delta.length() >= 0.035f && edge_gap(waypoint) < swing + 0.030f) {
    delta = turn_target(waypoint, swing + 0.030f, 0.022f) - axle;
  }
  // The waypoint is an axle guide, not a place to stop. An offset
  // pivot can carry the axle past a tangent point before the base
  // arrives. Never double back if the next chord already clears both
  // obstacles. The final approach must still stop and verify tag 21.
  if (open_lane_ && !last && delta.length() < (edge < 0.10f ? 0.15f : 0.080f)) {
    Point next = route_.points[next_ + 1];
    if (next_ + 2 == route_.count) {
      next = stage_target(axle, next, (next - dock_.xy).length() < 0.070f);
    }
    const Point step = next - axle;
    const bool passed = delta.dot(step) <= 0 || delta.dot(forward) <= 0;
    // If the rim blocks a late pivot, follow an earlier chord. Keep
    // more clearance than the live pivot guard even at the closest point.
    const float room = edge < 0.070f ? 0.024f : (passed ? 0.041f : 0.051f);
    const float t =
        other_.present ? std::clamp((other_.xy - axle).dot(step) / std::max(step.dot(step), 1e-8f), 0.f, 1.f) : 0.f;
    if ((!other_.present || (axle + step * t - other_.xy).length() >= 0.31f) &&
        !crosses_wing(axle, next, std::min(room, gap(axle) - 0.001f))) {
      ++next_;
      command_ = {};
      return {};
    }
  }
  // A short final straight needs a smaller lateral miss or the pilot
  // can turn past tag 21 when aligning with the spar.
  const float tolerance = !last ? (open_lane_ ? 0.031f : 0.035f) : (straight < 0.19f ? 0.012f : 0.030f);
  // Fresh tag 21 and an axle already on the docking line can make
  // another trip to a short staging point unnecessary. Check where
  // the base will sit after turning. ALIGN still requires new fixes.
  bool on_line = false;
  if (tight_lane_ && last && straight < 0.086f && front_fix_ && now - front_fix_ < 350000) {
    const Point axis = direction(dock_.yaw);
    const Point end = axle - axis * arm;
    const Point step = dock_.xy - end;
    const float to_go = step.dot(axis);
    on_line = std::abs(wrap(dock_.yaw - yaw)) < 0.85f &&
              std::abs(axis.x * step.y - axis.y * step.x) < std::min(limits_.stop_y, 0.016f) &&
              to_go > (open_lane_ ? 0.012f : 0.040f) && to_go < straight + 0.020f &&
              clear(end, turn_edge() + 0.007f, transit_gap());
    // A 14 mm approach has little lead left if the axle has already
    // reached the centerline. Avoid backing up to stage again. ALIGN
    // still needs fresh tag 21 fixes and can never accept a missed stop.
    if (open_lane_ && !on_line && std::abs(wrap(dock_.yaw - yaw)) < 1.20f &&
        std::abs(axis.x * step.y - axis.y * step.x) < 0.014f && to_go >= 0.f && to_go < 0.065f &&
        clear(end, 0.010f, transit_gap())) {
      on_line = true;
    }
  }
  // A final pivot near the line can still swing the rear out
  // of the DLZ. Roll into the heading when the current direction
  // gains edge clearance and the front of the rover has room.
  if (last && tight_lane_ && straight < 0.086f && delta.length() < 0.019f) {
    const Point end_of_swing = axle - direction(dock_.yaw) * arm;
    const float turn = wrap(dock_.yaw - yaw);
    if (edge_gap(end_of_swing) < turn_edge() + 0.010f && std::abs(turn) < 0.82f && gap(p) > transit_gap() + 0.006f &&
        edge_gap(p + forward * 0.010f) > edge_gap(p) + 0.001f &&
        clear(p + forward * 0.006f, turn_edge(), transit_gap())) {
      return move(0.018f, std::clamp(2.f * turn, -0.60f, 0.60f));
    }
  }
  if (on_line || delta.length() < tolerance) {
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

  // If the next camera scan falls on a narrow stretch, make room
  // before reaching it. Taper the shift over the last few centimetres
  // to avoid reversing the turn as the axle reaches a waypoint.
  const float length = delta.length();
  if (!open_lane_ && can_adjust && edge < 0.245f && length > 0.035f && delta.dot(forward) > 0.8f * length) {
    const float reach = std::min(length, std::max(0.050f, SCAN_DISTANCE - since_fix));
    const Point probe = axle + delta * (reach / length);
    const Point guide = turn_target(probe, swing + 0.042f, std::min(0.03f, 0.45f * reach));
    // An inward bias can aim through a fin even if the guide itself
    // is clear. Keep the original heading if that shortcut is blocked.
    if ((guide.x != probe.x || guide.y != probe.y) && !crosses_wing(
                                                          axle, guide,
                                                          open_lane_    ? transit_gap() + 0.010f
                                                          : tight_lane_ ? TURN_GAP
                                                                        : GUIDE_GAP
                                                      )) {
      delta = (guide - axle) * (length / (guide - axle).length());
    }
  }
  // A tangent can aim through the flat part of a wing or pass too
  // close for steering lag. Limit inward speed over one lookahead.
  // On a rounded corner the tangent below sets the turn direction.
  if (open_lane_ && length > 0.025f) {
    const Point offset = axle - nearest_airframe(axle);
    const float radius = offset.length();
    const float reach = std::min(length, 0.065f);
    const float room = radius - RADIUS - (edge < 0.065f ? 0.021f : 0.046f);
    if (radius > 0 && room < reach) {
      const Point normal = offset * (1.f / radius);
      const float outward = std::clamp(-room / reach, -1.f, 0.35f);
      const float projection = normal.dot(delta);
      if (projection < outward * length && std::abs(projection) < length * 0.98f) {
        delta = delta + normal * (outward * length - projection);
      }
    }
  }
  // Round a fin before the trailing body uses up the turning space at
  // the rim. The tangent check below still keeps the axle off the wing.
  if (open_lane_ && edge < 0.085f && length > 0.028f && gap(axle) < 0.145f) {
    for (int k = 0; k < 4; ++k) {
      const Point n = normals_[k];
      const float room = n.dot(axle) - distances_[k] - RADIUS;
      const float reach = std::min(0.115f, std::max(length, 0.055f));
      const float limit = std::min((0.025f - room) / reach, 0.18f);
      const float component = delta.dot(n);
      if (component < limit * length && std::abs(component) < 0.97f * length) {
        delta = delta + n * (limit * length - component);
      }
    }
  }
  delta = clear_fin(axle, delta, tight_lane_ && edge < 0.184f, open_lane_ && edge < 0.065f ? 0.018f : transit_gap());
  const float error = wrap(bearing(delta) - yaw);
  // A full pivot circle can overlap the wing even when this turn
  // moves away from it. Check whether the rear actually sweeps the
  // closest point. Otherwise noisy edge estimates can alternate
  // forward and reverse commands during a harmless turn.
  auto swings_toward_wing = [&]() {
    const float closest = wrap(bearing(axle - nearest_airframe(axle)) - yaw);
    return closest * error > 0 && std::abs(closest) < std::abs(error);
  };
  // The camera lock can shift the measured start closer to the
  // delivered rover. If the first pivot would swing toward it, make
  // room along the present heading. Recheck both obstacles each tick.
  if (other_.present && std::abs(error) > 0.25f &&
      (p - other_.xy).length() < PEER_DISTANCE + 2 * geometry_.axle_ahead) {
    Point away = p - other_.xy;
    Point end = axle - direction(yaw + error) * geometry_.axle_ahead;
    float sign = std::copysign(1.f, away.dot(forward));
    Point step = forward * (sign * 0.015f);
    if ((end - other_.xy).length() < 0.294f && (away + step).length() > away.length() + 0.003f &&
        clear(p + step, turn_edge() + 0.008f, transit_gap() + 0.018f)) {
      return move(sign * 0.028f, 0);
    }
  }
  // A nearby turn behind the axle can be reached in reverse. Facing
  // it first would swing the rear of the rover into the wing. Back up
  // only toward a wider gap and keep the normal command lookahead.
  // Avoid gating this on the current base gap. It changes during a
  // pivot about the stationary axle and can reverse the turn each tick.
  if (!last && std::abs(error) > 1.92f && delta.length() < 0.20f) {
    const float turn_gap = gap(axle) - geometry_.axle_ahead;
    const Point end = axle - direction(yaw + error) * geometry_.axle_ahead;
    const float swept_gap = swings_toward_wing() ? turn_gap : std::min(gap(p), gap(end));
    if (edge > RESERVE + geometry_.axle_ahead + 0.035f && swept_gap < transit_gap() + 0.020f &&
        gap(waypoint) > turn_gap + 0.035f && clear(waypoint, turn_edge(), transit_gap() + 0.025f)) {
      // When the rear is still beside the fin, even turning to
      // reverse can clip it. Move straight out of the pinch first.
      const Point back = p - forward * 0.015f;
      if (gap(p) < transit_gap() + 0.012f && gap(back) > gap(p) + 0.002f &&
          clear(back, turn_edge() + 0.008f, transit_gap())) {
        return move(-0.028f, 0);
      }
      const float backward = wrap(error + TAU / 2);
      const float speed = -0.040f * std::clamp(1.0f - 1.8f * std::abs(backward), 0.f, 1.f);
      return move(speed, std::clamp(2.2f * backward, -0.68f, 0.68f));
    }
  }
  // The base can be clear while the leading axle is too close to
  // the wing to turn parallel. Back out on a shallow arc until the
  // turn will fit. An edge route needs less pivot room or repeated
  // scans can keep undoing each other in the same narrow corridor.
  // Only go toward a wider gap. This movement counts
  // against the same observation deadlines as forward motion.
  if (tight_lane_ && last && axle.x < -HALF_PLANE.x && std::abs(axle.y) > 0.22f && std::abs(axle.y) < 0.45f &&
      axle.y * forward.y < 0 && gap(axle) < transit_gap() + 0.003f && forward.x > 0.015f && forward.x < 0.50f &&
      gap(p) > transit_gap() &&
      gap(axle - direction(yaw + error) * arm) < (open_lane_ ? 0.026f : transit_gap() + 0.004f)) {
    const Point back = p - forward * 0.018f;
    if (clear(back, turn_edge() + 0.006f, transit_gap()) && gap(back) > gap(p) && edge_gap(p) > turn_edge() + 0.010f) {
      const float rate = std::clamp(2.f * (0.28f - forward.x), 0.f, 0.40f);
      return move(-0.030f, std::copysign(rate, axle.y));
    }
  }

  // Turning away from a wing can swing the body into it. If the end
  // of the turn would consume the remaining steering margin,
  // ease back while still looking at the plane. Recheck every tick.
  // This counts against the same odometry and reacquisition budgets.
  if (std::abs(error) > (open_lane_ ? 0.7f : 0.25f) && gap(p) < 0.16f) {
    Point end = axle - direction(yaw + error) * geometry_.axle_ahead;
    Point away = forward * -0.015f;
    // Near a shallow station, reversing for the normal transit margin
    // can send the rover straight back into the parked peer.
    const float pivot =
        open_lane_ && narrow && std::abs(axle.y) < 0.05f ? 0.023f : transit_gap() + (narrow ? 0.009f : 0.018f);
    if (gap(end) < pivot && gap(end + away) > gap(end) + 0.002f &&
        clear(p + away, turn_edge() + 0.008f, transit_gap())) {
      return move(-0.028f, 0);
    }
    // With a fin on one side and the pad boundary behind, there
    // may only be room for a few millimetres of reverse. Keep
    // turning as we back away, checking the projected motion below.
    const Point back = p - forward * 0.009f;
    if (axle.x < -HALF_PLANE.x && std::abs(axle.y) > HALF_PLANE.y && gap(end) < transit_gap() + 0.015f &&
        gap(back) > gap(p) + 0.002f && edge > turn_edge() + geometry_.axle_ahead &&
        clear(back, turn_edge() + 0.001f, transit_gap())) {
      return move(-0.012f, std::clamp(2.4f * error, -0.85f, 0.85f));
    }
  }
  // The short way round can swing the base through a fin even with
  // both endpoints clear. The closest approach occurs when the rear
  // points toward the nearest point on the aircraft. Take the other
  // arc only when the pad and peer admit the entire pivot circle.
  const float axle_gap = gap(axle);
  if (std::abs(error) > TAU / 4 && axle_gap < transit_gap() + arm + 0.003f && edge >= turn_edge() + arm &&
      (!other_.present || (axle - other_.xy).length() >= PEER_DISTANCE + arm) &&
      gap(axle - direction(yaw + error) * arm) > transit_gap() + 0.003f) {
    if (swings_toward_wing()) {
      return move(0, -std::copysign(0.85f, error));
    }
  }
  // Close to a wing, turn before translating toward it.
  const bool closing = axle_gap < RESERVE && gap(axle + forward * 0.025f) < axle_gap;
  const float gain = closing ? (open_lane_ ? 2.3f : 8.f) : 2.3f;
  const bool open = open_space(axle);
  const float cruise = open_lane_ && axle_gap < 0.10f ? 0.064f : (open && std::abs(error) < 0.12f ? 0.105f : 0.091f);
  float speed = std::min(cruise, 0.95f * delta.length()) * std::clamp(1.0f - gain * std::abs(error), 0.f, 1.f);
  // Roll inward only when it advances the route and clears both bodies.
  const Point inward = p + forward * 0.015f;
  const bool can_roll = delta.dot(forward) > 0.025f && gap(inward) > transit_gap() + 0.030f &&
                        (!other_.present || (inward - other_.xy).length() > 0.30f);
  // At a shallow stop the other landing's heading error can
  // hide an outward swing. Gain some room before the first pivot.
  if (can_roll && travel_ < 0.060f && edge_gap(p) < turn_edge() + 0.05f && edge_gap(inward) > edge_gap(p) + 0.002f &&
      edge_gap(axle - direction(yaw + error) * arm) < edge_gap(p)) {
    return move(0.040f, 0);
  }
  if (can_roll && edge_gap(p) < turn_edge() + 0.025f && edge_gap(inward) > edge_gap(p) + 0.005f) {
    speed = std::max(speed, 0.020f);
  }
  const float rate = open && std::abs(error) > 0.60f ? 1.35f : 0.85f;
  return move(speed, std::clamp((open_lane_ ? 3.8f : 2.4f) * error, -rate, rate));
}

bool Pilot::rejoin(Point p, Point axle)
{
  // Two successive scans can be close in a narrow lane. Comparing
  // with the one before last also catches a trip back and forth.
  const bool repeat = travel_ > 0.10f && next_ < route_.count && (axle - last_scans_[1]).length() < 0.040f;
  last_scans_[1] = last_scans_[0];
  last_scans_[0] = axle;
  // Reacquiring in a narrow lane can otherwise send the rover back
  // around a fin it has just passed. Try to continue the previous course.
  const bool in_lane = open_lane_ && travel_ > 0.05f && next_ < route_.count;
  if (!repeat && !in_lane) {
    return false;
  }

  // Keep the old route for its direction only. Check the replacement
  // from scratch against the measured pose and the stationary rover.
  // If this preference blocks every route, retry without it.
  // Repeatedly seeing the same place means that even the nominally
  // clear path is not making progress. Try the inside of the reserve
  // before asking for the same turn again.
  if (repeat && limits_.track_wing && !open_lane_) {
    Route bypass;
    if (open_approach(p, other_, bypass, 0.f, 100.f)) {
      tight_lane_ = open_lane_ = true;
      edge_floor_ = std::min(edge_floor_, 0.005f);
      route_ = bypass;
      return true;
    }
  }
  const bool original = tight_lane_;
  tight_lane_ = tight_lane_ || axle.x >= -HALF_PLANE.x;
  Route alternative;
  rejoining_ = true;
  const bool found =
      (open_lane_ && open_approach(p, other_, alternative, 0.f, 100.f)) || approach(p, other_, alternative);
  rejoining_ = false;
  if (found) {
    route_ = alternative;
  } else {
    tight_lane_ = original;
  }
  return found;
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
  if ((phase_ == Phase::ACQUIRE || phase_ == Phase::TRANSIT) && gap(p) < swing_gap()) {
    return hold("Approach too close to airframe");
  }
  if (phase_ == Phase::ACQUIRE) {
    // The saved heading is only a starting estimate. Turn about the front
    // axle, with no commanded translation, until the map is seen again.
    // A print can first appear at the end of the last scan. Allow one
    // more second to brake and confirm it. No extra turning or blind travel.
    const bool seeing_map = last_fix_ && last_fix_ >= phase_start_ && now - last_fix_ <= 350000;
    if (now - phase_start_ > 9500000 && (!seeing_map || now - phase_start_ > 10500000)) {
      return hold("Cannot reacquire aircraft from parked pose");
    }
    // Slight changes in viewpoint can move a distorted or undersampled
    // marker off a bad pixel boundary. Never translate to hunt for a fix.
    constexpr float offsets[] = {0, 0.18f, -0.18f, 0.32f, -0.32f};
    float sign = p.y * p.x > 0 ? -1.f : 1.f;
    // At long range a small print can be just below the width
    // needed for decoding. Try the outer field of view on the last
    // two stationary scans, where the lens projects it wider.
    const float offset = scan_ >= 3 && distance > 1.80f ? std::copysign(0.53f, offsets[scan_]) : offsets[scan_];
    // A diagonal view past a fin can show tag 21 edge-on. If the
    // first stationary look failed, try the near fin and spar together
    // on the next scan, keeping every usual image and pose check.
    const bool corner_scan = limits_.track_wing && scan_ == 1 && travel_ > 0.05f && p.x < -0.23f && p.x > -0.48f &&
                             std::abs(p.y) > 0.48f && std::abs(p.y) < 0.71f && std::abs(look_.y) < 0.01f;
    float error = wrap(wrap(bearing(look_ - p) - yaw) + sign * (corner_scan ? 0.35f : offset));
    // Brake on a usable view instead of pivoting past it to reach a preset angle.
    // Require more observations of the same print for a wing-only start.
    // A distant spar and just one wing make a weak first range fix.
    // While the turn still fits, bring the opposite wing into view
    // before locking the survey. Never require a third tag to proceed.
    const bool one_wing_and_spar =
        s.tags == (3u << 20) || s.tags == (6u << 20) || s.tags == (3u << 23) || s.tags == (6u << 23);
    const bool center_view = phase_start_ == start_ && now - phase_start_ <= 9500000 && !scan_ && !fixes_ &&
                             distance > 1.60f && accepted_ && one_wing_and_spar && std::abs(error) > 0.25f &&
                             edge_gap(p) >= turn_edge() + 0.030f;
    if ((!seeing_map || center_view) && std::abs(error) > 0.095f) {
      fixes_ = 0;
      looking_since_ = 0;
      const float rate =
          !accepted_ && std::abs(error) > 0.60f && open_space(p + forward * geometry_.axle_ahead) ? 1.35f : 0.8f;
      // Slow the last part of a scan beside the edge after transit.
      // The initial lock keeps the original scan and timeout.
      const bool close = travel_ > 0.005f && edge_gap(p) < turn_edge() + 0.012f;
      // On a long, unobstructed scan the extra reserve need not slow
      // the entire pivot. Keep the creep when the rear is near the rim.
      const bool free_scan = limits_.track_wing && now - phase_start_ > 1600000 && edge_gap(p) > 0.070f &&
                             std::abs(error) > 0.12f && (!other_.present || (p - other_.xy).length() > 0.35f);
      const float turn_rate = close && !free_scan ? 0.20f : rate;
      return move(0, std::clamp(2.1f * error, -turn_rate, turn_rate));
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
    } else if (accepted_ && ++fixes_ >= (wing_lock_ ? 5 : 3)) {
      if (!rejoin(p, p + forward * geometry_.axle_ahead) && !choose_approach(p, other_, route_)) {
        return hold("No clear route after visual correction");
      }
      next_ = 0;
      phase_ = resume_;
      phase_start_ = now;
    }
    return {};
  }

  if (phase_ == Phase::TRANSIT) {
    return transit_step(now);
  }

  // Only tag 21 identifies the actual docking station. Require repeated
  // observations before the final approach and again at a verified stop.
  if (phase_ == Phase::ALIGN) {
    if (now - phase_start_ > 7000000) {
      return hold("Cannot align on front spar");
    }
    // Aim from axle to axle. Pointing the base at a very close
    // dock amplifies small cross-track errors as the base pivots
    // and can turn the only visible spar print out of frame.
    const Point axis = direction(dock_.yaw);
    const Point delta = dock_.xy - p + (axis - forward) * geometry_.axle_ahead;
    const float error = wrap(bearing(delta + axis * std::max(0.f, 0.12f - delta.dot(axis))) - yaw);
    if (std::abs(error) > 0.045f) {
      fixes_ = 0;
      // Near the pad edge a stationary pivot pushes the trailing base
      // outwards. If the spar is still in view, spend a few millimetres
      // of the final approach while turning. Never pass the stop early.
      const Point ahead = p + forward * 0.010f;
      const bool roll = open_lane_ && front_fix_ && now - front_fix_ < 250000 && std::abs(error) < 0.80f &&
                        delta.dot(axis) > 0.020f && edge_gap(p) < CLOSE_TRANSIT &&
                        edge_gap(ahead) > edge_gap(p) + 0.004f && clear(ahead, turn_edge(), transit_gap());
      return move(roll ? 0.018f : 0.f, std::clamp(2.f * error, -0.65f, 0.65f));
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

  // A stationary rover already inside the dock can wait out a short
  // burst of missed frames. The gap resets verification below. Never
  // extend the moving deadline or authorize a winch on an old fix.
  const bool waiting = phase_ == Phase::VERIFY && still_ && in_dock(estimate_);
  if (!front_fix_ || now - front_fix_ > (waiting ? 1250000 : 550000) || now - phase_start_ > 18000000) {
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
