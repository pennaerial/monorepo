#include <algorithm>
#include <array>
#include <cmath>

#include "parking.hpp"

namespace parking
{
namespace
{
// All distances refer to rover base centers. Include the peer's footprint and
// allowance for its saved fix, our tracking error and the offset front axle.
constexpr float PEER_PASS = 0.35f;
// The peer can carry a position error from an entirely different landing.
// Try for another 70 mm on the selected route. This is a preference only.
constexpr float WIDE_PASS = 0.42f;
// Only for short stops after the full search fails. Still leave more
// than the 0.27 m live limit plus the example axle offset. Replan with
// the measured stop before the waiting rover may move.
constexpr float TIGHT_PASS = 0.325f;
// Only after both roomier passes fail. On the reference rover this
// leaves the 42.5 mm axle offset plus 5 mm beyond the live peer guard.
// For a planned exchange also reserve the parking error below.
constexpr float LAST_PASS = 0.3175f;
constexpr float LAST_GAP = 0.080f;
constexpr float MIN_APPROACH_GAP = 0.075f;
constexpr float SHORT_STRAIGHT = 0.0455f;
constexpr float MIN_STRAIGHT = 0.0405f;
static_assert(TRANSIT_GAP < MIN_APPROACH_GAP && MIN_APPROACH_GAP < LAST_GAP);
static_assert(LAST_GAP > TRANSIT_GAP && LAST_GAP < NARROW_GAP);
constexpr float NEAR_CORNER_RANGE = 2.20f;
constexpr float LONGEST_STRAIGHT = 0.32f;
constexpr float STOP_ALLOWANCE = 0.045f;
constexpr float SHORT_STOP_ALLOWANCE = 0.020f;
// Even when the spar leaves the frame, a front wing print can stay
// visible. The reverse search and drive must use the same upper bound.
constexpr float WING_ANGLE = 1.17f;
constexpr float LAST_ANGLE = 1.24f;
// For the 14 mm exit, the wing at y = 315 mm is about 0.82 rad off
// the centerline. The print still has to fit the same 0.49 rad view.
// Continue to increase radius on each step of the reverse.
constexpr float EXIT_ANGLE = 1.31f;
constexpr float TURN_EDGE = RESERVE + 0.045f;
constexpr float SIDE_M = 2.4384f;
constexpr int EDGE_STEPS = 80;
constexpr int RING_POINTS = EDGE_STEPS * 4;
constexpr int INSETS = 6;
// Stress envelope used for ranking only. A heading error rotates a
// distant stop by up to range * angle. Keep alternatives on tighter pads.
constexpr float POSITION_ERROR = 0.025f;
constexpr float HEADING_ERROR = 0.044f;  // about 2.5 degrees
constexpr float SWING_ALLOWANCE = 0.025f;
static_assert(RING_POINTS * INSETS % 8 == 0);

float short_pass(bool tight)
{
  return tight ? LAST_PASS : TIGHT_PASS;
}

float lane_gap(bool tight)
{
  return tight ? LAST_GAP : NARROW_GAP;
}

float cross(Point a, Point b)
{
  return a.x * b.y - a.y * b.x;
}

float separation(Point a, Point b, Point p)
{
  Point d = b - a;
  float t = std::clamp((p - a).dot(d) / std::max(d.dot(d), 1e-10f), 0.f, 1.f);
  return (p - (a + d * t)).length();
}

// Estimate the short side of each print when looking back at the spar.
// The 800 px standard camera with the wider of the two lenses has roughly
// 616 px focal length. The oblique view of a wing foreshortens its print,
// even at the same range as a head-on print. Use this ONLY to rank stops.
// A measured two-tag fix is still required. Nominal tag centers are from
// aircraft_apriltag_map.yaml, expressed relative to the aircraft center.
// The last few pixels of a distant tag are sensitive to yaw and lens
// choice. Give a nearby corner a second chance before moving to an edge.
bool parking_view(Point p, bool marginal = false)
{
  float distance = p.length();
  if (distance <= SHORT_RANGE) {
    return true;
  }
  Point toward = p * (-1.f / distance);
  Point camera = p + toward * 0.058f;
  auto visible = [&](Point tag, bool fin, float pixels) {
    Point ray = tag - camera;
    float depth = ray.dot(toward);
    float normal = fin ? std::abs(ray.y) : ray.x;
    return 616.0f * 0.0508f * normal >= pixels * depth * depth;
  };
  const float minimum = marginal ? 13.f : 14.f;
  const float single = marginal ? 14.f : 16.f;
  Point left{-0.012f, 0.362f}, right{-0.013f, -0.315f};
  if (visible({-0.004f, 0}, false, minimum) + visible(left, false, minimum) + visible(right, false, minimum) >= 2) {
    return true;
  }
  // Near a fin the rover can lose the spar on the way out. Leave one
  // wing large enough to track by itself before the fin joins the view.
  return std::abs(p.y) > 0.50f && visible(p.y > 0 ? left : right, false, single) &&
         visible({-0.048f, std::copysign(0.410f, p.y)}, true, minimum);
}

bool usable_view(Point p, ParkChoice choice)
{
  return parking_view(p, choice == ParkChoice::CORNER && p.length() <= NEAR_CORNER_RANGE);
}

bool finite(Point p)
{
  return std::isfinite(p.x) && std::isfinite(p.y);
}
}  // namespace

// The squared distance to the rectangle is convex along the segment.
// If the distance increases inward from one endpoint, it is the minimum.
// Otherwise its minimum is also the minimum along the entire line.
// Project onto the line normal to test that distance without dividing.
bool crosses_wing(Point a, Point b, float safety)
{
  // Round out by half a micrometer at tangency. The midpoint keeps
  // the calculation identical when the endpoints are swapped.
  const float radius = RADIUS + safety + 5e-7f;
  const float r2 = radius * radius;
  const Point at_start = a - nearest_airframe(a);
  const Point at_end = b - nearest_airframe(b);
  if (at_start.dot(at_start) <= r2 || at_end.dot(at_end) <= r2) {
    return true;
  }
  const Point d = b - a;
  if (at_start.dot(d) >= 0 || at_end.dot(d) <= 0) {
    return false;
  }
  const float extent = HALF_PLANE.x * std::abs(d.y) + HALF_PLANE.y * std::abs(d.x);
  const float offset = std::abs(cross(d, (a + b) * 0.5f)) - extent;
  return offset <= 0 || offset * offset <= r2 * d.dot(d);
}

float Pilot::edge_gap(Point p) const
{
  float nearest = 10;
  for (int i = 0; i < 4; ++i) {
    nearest = std::min(nearest, normals_[i].dot(p) - distances_[i]);
  }
  return nearest - RADIUS;
}

bool Pilot::clear(Point p, float edge, float frame) const
{
  return finite(p) && edge_gap(p) >= edge && gap(p) >= frame &&
         (!other_.present || (p - other_.xy).length() >= PEER_DISTANCE);
}

bool Pilot::setup(const Point (&corners)[4], Pose dock, Parked other, Geometry geometry, Limits limits)
{
  *this = Pilot{};
  reason_ = "Check geometry, limits or dock pose";
  if (!(geometry.radius > 0 && geometry.radius < 0.1f && geometry.track > 0 && geometry.track < 0.5f &&
        geometry.axle_ahead >= 0 && geometry.axle_ahead < RADIUS && geometry.ticks_per_turn >= 1 &&
        geometry.ticks_per_turn < 1e6f && dock.xy.x <= -0.26f && dock.xy.x >= -0.35f && std::abs(dock.xy.y) < 0.10f &&
        std::abs(dock.yaw) < 0.15f && std::isfinite(limits.vision_range) && limits.vision_range >= 0 &&
        std::isfinite(limits.capture_range) && limits.capture_range >= 0 && limits.fallback_gap >= RESERVE &&
        limits.fallback_gap <= PARK_GAP && limits.stop_x > 0 && limits.stop_x <= 0.04f && limits.stop_y > 0 &&
        limits.stop_y <= 0.04f && limits.stop_yaw > 0 && limits.stop_yaw <= 0.2f)) {
    return false;
  }
  geometry_ = geometry;
  dock_ = dock;
  other_ = other;
  limits_ = limits;

  reason_ = "Invalid DLZ survey or touchdown";
  for (int i = 0; i < 4; ++i) {
    Point edge = corners[(i + 1) % 4] - corners[i];
    float length = edge.length();
    if (!(std::abs(length - SIDE_M) < 0.15f)) {
      return false;
    }
    Point n{-edge.y / length, edge.x / length};
    if (n.dot(corners[(i + 2) % 4] - corners[i]) < 0) {
      n = n * -1;
    }
    normals_[i] = n;
    distances_[i] = n.dot(corners[i]);
  }
  for (int i = 0; i < 4; ++i) {
    if (std::abs(normals_[(i + 3) % 4].dot(normals_[i])) > 0.12f || edge_gap(corners[i]) < -RADIUS - 0.001f ||
        edge_gap({}) < -RADIUS - 0.0001f) {
      return false;
    }
  }
  if (other.present && (!finite(other.xy) || edge_gap(other.xy) < RESERVE || gap(other.xy) < 0.06f)) {
    reason_ = "Parked rover overlaps aircraft or DLZ margin";
    return false;
  }
  reason_ = "";
  return true;
}

Point Pilot::reverse_end() const
{
  return dock_.xy + direction(dock_.yaw) * ((reverse_x_ - dock_.xy.x) / std::cos(dock_.yaw));
}

// Use the same steering bound for graph pruning and the curved reverse.
float Pilot::backing_angle() const
{
  if (!limits_.track_wing) {
    return BACKING_ANGLE;
  }
  if (last_try_ && reverse_x_ == FINAL_REVERSE_X) {
    return EXIT_ANGLE;
  }
  return tight_lane_ ? LAST_ANGLE : WING_ANGLE;
}

// The rover backs away while keeping the spar or a wing print in
// view. Clip the requested direction to the same cone for planning
// and driving. Only the direction of the returned vector matters.
// Return true outside the normal spar cone. Even if a wing extends
// the view, keep stepping the path to check the extra turn clearance.
bool Pilot::limit_reverse(Point from, Point& delta) const
{
  const float turn = cross(from, delta);
  if (std::abs(turn) <= std::tan(BACKING_ANGLE) * from.dot(delta)) {
    return false;
  }
  // In the reverse direction the cone is centered on the vector
  // from each print to the base. Cross products order the angles
  // without repeated atan2 calls inside the path search.
  const float side = std::copysign(1.f, turn);
  auto rotate = [side](Point v, float angle) {
    const float c = std::cos(angle), s = side * std::sin(angle);
    return Point{v.x * c - v.y * s, v.y * c + v.x * s};
  };
  Point limit = rotate(from, BACKING_ANGLE);
  if (limits_.track_wing) {
    // Use the smaller lateral offset of the two front wing prints.
    // On the shortest creep use the outer part of the lens when
    // alone or after the normal exchange search has failed.
    const Point wing{from.x, from.y - side * 0.315f};
    const bool outer_view = (recovery_ || !other_.present) && reverse_x_ > EARLY_REVERSE_X;
    // At 0.49 rad the wing center nears the edge of the standard
    // lens. Keep that option behind the roomier tracked reverses.
    const float side_view = tight_lane_ ? 0.49f : 0.42f;
    const Point edge = rotate(wing, outer_view ? side_view : 0.35f);
    if (side * cross(limit, edge) > 0.f) {
      const Point bound = rotate(from, backing_angle());
      limit = side * cross(edge, bound) < 0.f ? bound : edge;
      if (side * cross(limit, delta) <= 0.f) {
        return true;
      }
    }
  }
  delta = limit;
  return true;
}

bool Pilot::backing_sample(Point a, Point b, Point& next) const
{
  constexpr float step = 0.025f;
  Point delta = b - a;
  if (delta.dot(delta) < step * step || !limit_reverse(a, delta)) {
    return false;
  }
  next = a + delta * (step / delta.length());
  return true;
}

// Every reverse leg increases distance from the aircraft. At saturation,
// d(bearing) / d(log radius) = tan(max steering offset). These angle
// bounds add along a detour, so a waypoint that fails either bound could
// never participate in a successful route.
bool Pilot::reachable(Point a, Point b) const
{
  const float r0 = a.dot(a), r1 = b.dot(b);
  if (r1 <= r0 || b.x >= -0.24f) {
    return false;
  }
  const float slope = std::tan(backing_angle());
  const float area = std::abs(cross(a, b));
  const float dot = a.dot(b);
  const float bound = slope * (r1 - r0);
  // Avoid most log and atan2 calls. For t = r1 / r0 >= 1,
  // 2(t-1)/(t+1) <= log(t) <= (t-1)/sqrt(t).
  // Bound the angle with sine below and tangent above. Keep the
  // full test for the strip near either bound.
  const float epsilon = 1e-5f * r1;
  if (area > 0.5f * bound + epsilon) {
    return false;
  }
  if (dot > 0 && area * (r1 + r0) < dot * (bound - epsilon)) {
    return true;
  }
  return std::atan2(area, dot) <= 0.5f * slope * std::log(r1 / r0) + 1e-6f;
}

bool Pilot::backing_clear(Point a, Point b, Parked obstacle, float pass, float edge) const
{
  // The camera faces the aircraft. When the reverse direction is clipped,
  // the rover follows an outward arc before it can take the straight leg.
  if (!reachable(a, b)) {
    return false;
  }
  const float lane = recovery_ && pass <= TIGHT_PASS && reverse_x_ > EARLY_REVERSE_X ? lane_gap(tight_lane_) : RESERVE;
  // The final exit bends while still leaving the dock. Its first
  // point is 49 mm from the wing at the nominal body radius. For
  // that departure alone, allow an outward chord before reaching
  // transit clearance. Every sample must continue to open the gap.
  const float start_gap = reverse_x_ == FINAL_REVERSE_X ? 0.044f : TRANSIT_GAP;
  auto blocked = [lane, start_gap](Point p, Point q) {
    // The dock starts inside the additional transit cushion. A short
    // reverse may turn while leaving it, but every sample must increase
    // distance from the flat front face until the full buffer is clear.
    if (gap(p) <= lane && std::abs(p.y) <= HALF_PLANE.y) {
      return p.x > -HALF_PLANE.x - RADIUS - start_gap || q.x >= p.x;
    }
    return crosses_wing(p, q, lane);
  };
  // Check the curved part at 25 mm intervals. Once the heading is inside
  // the steering cone the angle shrinks along the remaining straight.
  for (int step = 0; step < BACKING_STEPS; ++step) {
    Point next;
    if (!backing_sample(a, b, next)) {
      return !blocked(a, b) && (!obstacle.present || separation(a, b, obstacle.xy) >= pass);
    }
    if (next.dot(next) > b.dot(b) || edge_gap(next) < edge || blocked(a, next) ||
        (obstacle.present && separation(a, next, obstacle.xy) < pass)) {
      return false;
    }
    a = next;
  }
  return false;
}

// A new pose can put the same two detours on opposite sides of
// a tie. When we revisit a scan, prefer a first turn that still
// makes progress. On the dock side use the spar as the reference.
// Behind a fin the route may legitimately lead away from the spar.
bool Pilot::reverses_course(Point p, Point to) const
{
  const Point forward = direction(estimate_.yaw);
  const Point axle = p + forward * geometry_.axle_ahead;
  const bool front = axle.x < -HALF_PLANE.x;
  const Point course = (front ? dock_.xy : route_.points[next_]) - axle;
  const Point step = to - axle;
  const float distance = course.length();
  if (distance <= 0.03f) {
    return false;
  }
  return step.dot(course) < (front ? -0.35f : -0.25f) * distance * step.length() ||
         (!front && step.dot(forward) < -0.7f * step.length());
}

// A new lock gives us the heading needed to check the first leg. The
// axle leads the body, so the line between two base poses is not the
// line it follows after the initial pivot.
bool Pilot::turn_fits(Point start, Point waypoint, bool last) const
{
  const bool near_fin = phase_ == Phase::ACQUIRE && gap(start) < 0.23f;
  const bool near_edge = edge_gap(start) < TURN_EDGE;
  if (!near_fin && !near_edge) {
    return true;
  }
  constexpr float margin = DRIVE_EDGE;
  const float axle = geometry_.axle_ahead;
  const Point pivot = start + direction(estimate_.yaw) * axle;
  const Point destination = last ? waypoint + direction(dock_.yaw) * axle : waypoint;
  Point delta = destination - pivot;
  const float length = delta.length();
  if (near_fin && length > 0.060f) {
    // Aiming straight for an open waypoint can cut across a fin. Test
    // the chord to where the base would trail the axle. If already
    // close, allow an outward departure with 1 mm rounding tolerance.
    const Point end = destination - delta * (axle / length);
    // In the strip alongside a fin, starting a new arc with more
    // clearance than its A* route can send the rover back to the same
    // turn after every camera fix. Let it finish the checked crossing.
    const bool passing_fin = tight_lane_ && !last && std::abs(delta.y) < geometry_.axle_ahead && gap(pivot) < RESERVE &&
                             std::abs(pivot.x) <= HALF_PLANE.x && std::abs(pivot.y) > HALF_PLANE.y &&
                             waypoint.x < -HALF_PLANE.x;
    const float guard = passing_fin ? LAST_GAP : 0.090f;
    if (gap(end) > guard && crosses_wing(pivot, end, std::min(guard, gap(pivot) - 0.001f))) {
      return false;
    }
  }
  if (!near_edge) {
    return true;
  }
  if (last && length < 0.012f) {
    delta = dock_.xy - start;
  }
  const float heading = std::atan2(delta.y, delta.x);
  if (edge_gap(start) < margin || edge_gap(pivot - direction(heading) * axle) < margin) {
    return false;
  }
  // The closest point to each edge is either an endpoint or the yaw
  // pointing along that edge's inward normal, if the turn passes it.
  const float half = wrap(heading - estimate_.yaw) / 2;
  for (int i = 0; i < 4; ++i) {
    Point n = normals_[i];
    if (n.dot(pivot) - distances_[i] - RADIUS - axle < margin &&
        std::abs(wrap(std::atan2(n.y, n.x) - estimate_.yaw - half)) <= std::abs(half)) {
      return false;
    }
  }
  return true;
}

bool Pilot::path(
    Point start,
    Point goal,
    Parked obstacle,
    float pass,
    bool reverse,
    Route& route,
    float margin,
    const Route* stages,
    bool shortest
) const
{
  route.count = 0;
  // Try the 95 mm approach before 80 mm, then 75 mm only if
  // both fail. Replan with a fresh stationary fix before driving.
  const float close_gap = shortest ? MIN_APPROACH_GAP : LAST_GAP;
  const float narrow_gap = margin < DOCK_EDGE_GAP ? (tight_lane_ ? close_gap : NARROW_GAP) : 0.100f;
  const bool side_lane =
      reverse && start.x > EARLY_REVERSE_X && pass <= TIGHT_PASS && goal.x <= -HALF_PLANE.x - RADIUS - TRANSIT_GAP;
  float cushion = !reverse && margin <= DOCK_EDGE_GAP ? narrow_gap : RESERVE;
  if (recovery_ && side_lane) {
    cushion = lane_gap(tight_lane_);
    margin = std::min(margin, tight_lane_ ? 0.168f : 0.185f);
  }
  auto connected = [&](Point a, Point b) {
    if (reverse) {
      // On the optional wider pass, keep the last reverse inside the
      // spar tracking cone. Otherwise a sharp final bend can cost the
      // second print right where we need to measure the parked pose.
      if (pass > PEER_PASS && b.x == goal.x && b.y == goal.y) {
        const Point delta = b - a;
        if (std::atan2(std::abs(cross(a, delta)), a.dot(delta)) > BACKING_ANGLE) {
          return false;
        }
      }
      // On the last exit the release itself has already cleared the
      // dock margin. Check the entire curve at the moving margin.
      const float edge = last_try_ && reverse_x_ == FINAL_REVERSE_X ? DRIVE_EDGE : DOCK_EDGE_GAP;
      return backing_clear(a, b, obstacle, pass, edge);
    }
    const bool first_leg = a.x == start.x && a.y == start.y;
    // Skip a blocked first turn while searching. An alternate path can
    // begin in a different direction even when the shortest one cannot.
    if (first_leg && rejoining_ && reverses_course(a, b)) {
      return false;
    }
    if (first_leg && phase_ == Phase::ACQUIRE && !turn_fits(a, b, b.x == goal.x && b.y == goal.y)) {
      return false;
    }
    // The shortest staging point can be inside the 120 mm planning
    // cushion. A chord wholly in front of it has the same or
    // greater clearance along its entire length. Never cut through a fin.
    const bool to_front = phase_ == Phase::ACQUIRE && b.x == goal.x && b.y == goal.y && a.x <= b.x &&
                          b.x < -HALF_PLANE.x - RADIUS - (tight_lane_ ? close_gap : 0.085f) &&
                          b.x >= -HALF_PLANE.x - RADIUS - RESERVE;
    if (!to_front && crosses_wing(a, b, cushion)) {
      // A landing can leave the waiting rover inside the extra planning
      // cushion. Only allow the first segment to leave it. The nearest
      // point on the box defines a supporting line, so a positive dot
      // product makes the distance to the box nondecreasing all the way.
      // At a stationary visual lock we know the new start. Keep the
      // same 65 mm limit as the live drive and require an outward leg.
      const float start_gap = phase_ == Phase::ACQUIRE ? TRANSIT_GAP : (shortest ? MIN_APPROACH_GAP : LAST_GAP);
      if (!first_leg || gap(a) < start_gap || gap(a) > cushion || gap(b) <= cushion ||
          (a - nearest_airframe(a)).dot(b - a) < 0) {
        return false;
      }
    }
    if (obstacle.present && separation(a, b, obstacle.xy) < pass) {
      // A fresh sighting on final may put the base just inside the
      // estimated peer cushion. The base follows the front axle during
      // a pivot. If a circle around the axle fits through the entire
      // chord with spare room, rejoin it instead of circling the fin.
      if (first_leg && phase_ == Phase::ACQUIRE && travel_ > 0.05f && pass <= TIGHT_PASS) {
        const Point axle = a + direction(estimate_.yaw) * geometry_.axle_ahead;
        const bool last = b.x == goal.x && b.y == goal.y;
        if (last && (b - a).length() < 0.20f) {
          const Point destination = b + direction(dock_.yaw) * geometry_.axle_ahead;
          if (separation(axle, destination, obstacle.xy) >= geometry_.axle_ahead + 0.290f) {
            return true;
          }
        }
        // After a stop to look at a fin, the base may swing just
        // inside the planning buffer. The next bend is an axle target.
        // If the axle chord and the full pivot circle clear the peer,
        // do not force a loop back to a turn we already completed.
        if (!last && (a - obstacle.xy).length() < pass && (b - obstacle.xy).length() >= pass &&
            separation(axle, b, obstacle.xy) >= std::max(pass, geometry_.axle_ahead + PEER_DISTANCE + 0.010f)) {
          return true;
        }
      }
      // Elsewhere, allow a pivot inside the planning cushion only
      // when the first leg leaves it with increasing separation.
      Point away = a - obstacle.xy;
      if (!first_leg || phase_ != Phase::ACQUIRE || away.length() < PEER_DISTANCE || away.dot(b - a) < 0 ||
          (b - obstacle.xy).length() < pass) {
        return false;
      }
    }
    return true;
  };
  if (connected(start, goal)) {
    route.points[route.count++] = goal;
    return true;
  }
  // A short release may need to back away from the spar, then turn
  // parallel to the wing. The pad itself can force that bend even with
  // no peer. Use this extra row only for stops in front of the transit
  // boundary. Sweeping back across it can clip the wing during a turn.
  if (reverse && ((!side_lane && !obstacle.present) || !reachable(start, goal))) {
    return false;
  }

  // A* on a visibility graph. The DLZ is convex and our only obstacles
  // are a rotated rectangle and a disc. Use exact segment tests instead
  // of allocating an occupancy grid or requiring a live ROS map service.
  // Keep graph capacity separate from the number of turns sent to the pilot.
  constexpr int SECTORS = 16;
  // These unit vectors are independent of the landing, pass and candidate.
  static const auto radial_directions = [] {
    std::array<Point, 2 * SECTORS> table{};
    for (int i = 0; i < 2 * SECTORS; ++i) {
      table[i] = direction(i * TAU / (2 * SECTORS));
    }
    return table;
  }();
  // Reverse can use a third ring plus up to three rows along the
  // front face and two more turns farther out. Capture uses
  // two fixed points and a quarter circle at each airframe corner.
  constexpr int INNER = 10, OUTER = 2;
  constexpr int QUADRANT = SECTORS / 4;
  constexpr int CAPTURE_NODES = (3 + QUADRANT) * 4;
  constexpr int REVERSE_NODES = SECTORS + 3 * INNER + OUTER;
  constexpr int MAX_NODES = 2 + 2 * SECTORS + std::max(CAPTURE_NODES, REVERSE_NODES);
  Point nodes[MAX_NODES] = {start, goal};
  int count = 2;
  auto add = [&](Point p) {
    // A corner sample can sit just beyond the available strip between a
    // fin and the DLZ edge. Slide it onto the inset boundary and retest
    // both obstacles instead of discarding the entire passage.
    for (int i = 0; i < 4; ++i) {
      const float shift = distances_[i] + RADIUS + margin - normals_[i].dot(p);
      if (shift > 0) {
        p = p + normals_[i] * (shift + 0.0001f);
      }
    }
    if (reverse && (!reachable(start, p) || !reachable(p, goal))) {
      return;
    }
    if (edge_gap(p) >= margin && gap(p) > cushion && (!obstacle.present || (p - obstacle.xy).length() >= pass)) {
      nodes[count++] = p;
    }
  };
  if (!reverse) {
    for (int i = 0; i < 4; ++i) {
      Point sign{i < 2 ? -1.f : 1.f, i % 2 ? -1.f : 1.f};
      add({sign.x * 0.43f, sign.y * 0.71f});
      add({sign.x * 0.38f, sign.y * 0.66f});
      // Keep the open arc and add two closer samples for tight fin
      // passages. Check every chord against the full rounded buffer.
      for (int k = 0; k <= QUADRANT; ++k) {
        Point offset = HALF_PLANE + radial_directions[2 * k] * (k % 2 ? 0.226f : 0.24f);
        add({sign.x * offset.x, sign.y * offset.y});
      }
    }
  }
  if (side_lane) {
    // Sample along the wing, concentrating turns in the first half
    // of the reverse. Each A* edge still has to be drivable in view.
    for (int i = 1; i <= INNER; ++i) {
      const float y = goal.y * (i / 16.f);
      add({-0.37f, y});
      if (recovery_) {
        add({-0.345f, y});
        if (tight_lane_) {
          add({-0.330f, y});
        }
      }
    }
    for (int i = 1; i <= OUTER; ++i) {
      add({-0.43f, goal.y * (i / 4.f)});
    }
  }
  if (obstacle.present) {
    for (int i = 0; i < SECTORS; ++i) {
      Point radial = radial_directions[2 * i];
      add(obstacle.xy + radial * (pass + 0.055f));
      add(obstacle.xy + radial * (pass + 0.015f));
      if (reverse) {
        // One more possible entry angle around the parked rover.
        const Point middle = radial_directions[2 * i + 1];
        add(obstacle.xy + middle * (pass + 0.015f));
      }
    }
  }

  float cost[MAX_NODES], remaining[MAX_NODES];
  bool visited[MAX_NODES]{};
  bool tight_turn[MAX_NODES]{};
  static_assert(MAX_NODES <= 256, "A route parent must fit in one byte");
  std::uint8_t previous[MAX_NODES]{};
  for (int i = 0; i < count; ++i) {
    cost[i] = 100.f;
    remaining[i] = (goal - nodes[i]).length();
    // The offset axle swings the body toward the edge when looking back
    // at a fin. Prefer an open detour worth up to one pad width per tight
    // turn, but keep the narrow passage available if it is the only way.
    tight_turn[i] = !reverse && i >= 2 &&
                    (edge_gap(nodes[i]) - geometry_.axle_ahead < TURN_EDGE || gap(nodes[i]) < RESERVE + 0.01f);
  }
  cost[0] = 0;
  for (int step = 0; step < count; ++step) {
    int u = -1;
    float best = 100.f;
    for (int i = 0; i < count; ++i) {
      float estimate = cost[i] + remaining[i];
      if (!visited[i] && estimate < best) {
        u = i;
        best = estimate;
      }
    }
    if (u < 0 && stages) {
      // A failed search settled every reachable node. Shorter final
      // approaches use the same obstacles and turn points, so only
      // their last chords remain to test, in staging preference order.
      for (int k = 1; k < stages->count && u < 0; ++k) {
        goal = stages->points[k];
        for (int j = 0; j < count; ++j) {
          if (!visited[j]) {
            continue;
          }
          const float total = cost[j] + (goal - nodes[j]).length();
          if (total < best && connected(nodes[j], goal)) {
            nodes[1] = goal;
            previous[1] = static_cast<std::uint8_t>(j);
            best = total;
            u = 1;
          }
        }
      }
    }
    if (u < 0) {
      return false;
    }
    if (u == 1) {
      for (int i = 1; i; i = previous[i]) {
        if (route.count == Route::MAX) {
          return false;
        }
        route.points[route.count++] = nodes[i];
      }
      std::reverse(route.points, route.points + route.count);
      return true;
    }
    visited[u] = true;
    for (int j = 1; j < count; ++j) {
      if (visited[j] || cost[j] <= cost[u]) {
        continue;
      }
      float next = cost[u] + (nodes[j] - nodes[u]).length() + (tight_turn[j] ? SIDE_M : 0.f);
      if (next < cost[j] && connected(nodes[u], nodes[j])) {
        cost[j] = next;
        previous[j] = static_cast<std::uint8_t>(u);
      }
    }
  }
  return false;
}

bool Pilot::approach(Point start, Parked other, Route& route) const
{
  // A fresh fix partway through a narrow passage can put the rover
  // inside the normal planning buffer. Avoid a loop back to the turn
  // just passed if the measured short-stop clearance permits a shortcut.
  const bool short_stop = other.present && other.xy.length() <= SHORT_RANGE + 0.075f;
  const bool mid_route = phase_ == Phase::ACQUIRE && next_ > 0 && next_ < route_.count;
  const Point previous = mid_route ? route_.points[next_ - 1] : Point{};
  if (!approach_with_pass(start, other, route, PEER_PASS, !short_stop)) {
    return short_stop && approach_with_pass(start, other, route, short_pass(tight_lane_), true);
  }
  if (mid_route && short_stop && route.count > 1 && (route.points[0] - previous).length() < 0.01f) {
    Route alternate;
    if (approach_with_pass(start, other, alternate, short_pass(tight_lane_)) &&
        (alternate.points[0] - previous).length() > 0.05f) {
      auto length = [&](const Route& path) {
        float total = 0;
        Point p = start;
        for (int i = 0; i < path.count; ++i) {
          total += (p - path.points[i]).length();
          p = path.points[i];
        }
        return total + (p - dock_.xy).length();
      };
      if (length(alternate) + 0.05f < length(route)) {
        route = alternate;
      }
    }
  }
  return true;
}

// Only a proof that both sides are blocked can skip A*. Starting on the
// gear side, a path must round one front corner to reach the dock. It
// crosses every outward ray of that rounded corner, then every perpendicular
// to the front face between the fin and the nearest possible staging point.
// A single fully blocked ray rules out that side. Missing a blockage here
// just costs a search. After a camera fix, start and clearance rules differ.
bool Pilot::both_sides_blocked(Point start, Point peer, float pass) const
{
  // Every final leg has the same endpoint.
  if ((dock_.xy - peer).length() + 1e-5f < pass) {
    return true;
  }
  if (phase_ == Phase::ACQUIRE || gap(start) < LAST_GAP) {
    return false;
  }
  // A rover starting inside the usual planning cushion may move away
  // from the airframe. Never assume more clearance than it starts with.
  const float lane = last_try_ ? MIN_APPROACH_GAP : lane_gap(tight_lane_);
  const float width = RADIUS + std::min(gap(start), lane);
  constexpr float epsilon = 1e-5f;
  auto blocked = [&](Point origin, Point outward) {
    // The first possible crossing is just outside the inflated wing.
    // If the peer covers it, the rover has to clear the far side of
    // the peer as well. Leave near-tangencies to the normal search.
    const Point off = peer - origin;
    const float along = off.dot(outward), side = cross(outward, off);
    const float half_chord = std::sqrt(std::max(0.f, pass * pass - side * side));
    const float first = std::abs(width - along) < half_chord - epsilon ? along + half_chord : width;
    const Point p = origin + outward * first;
    for (int i = 0; i < 4; ++i) {
      const Point n = normals_[i];
      if (n.dot(outward) <= 0 && n.dot(p) < distances_[i] + RADIUS + DRIVE_EDGE - epsilon) {
        return true;
      }
    }
    return false;
  };
  const float spread = LONGEST_STRAIGHT * std::abs(std::sin(dock_.yaw));
  // A waiting rover already on this face can start between two cuts.
  // It may be on the final straight already. Otherwise, only test
  // rays it must still cross on the way to the staging point.
  const bool front = start.x < -HALF_PLANE.x;
  if (front && std::abs(start.y - dock_.xy.y) <= spread + limits_.stop_y + epsilon) {
    return false;
  }
  auto closed = [&](float sign) {
    const Point corner{-HALF_PLANE.x, sign * HALF_PLANE.y};
    const bool inside = front && sign * (start.y - dock_.xy.y) > 0;
    auto cut = [&](Point outward) {
      if (inside && (sign * cross(outward, start - corner) >= -epsilon)) {
        return false;
      }
      return blocked(corner, outward);
    };
    // Test the closest approaches to each edge of the pad and to the peer.
    for (Point n : normals_) {
      if (n.x >= 0 && sign * n.y <= 0 && cut(n * -1.f)) {
        return true;
      }
    }
    const Point off = peer - corner;
    if (off.x < 0 && sign * off.y > 0 && off.length() > epsilon && cut(off * (1.f / off.length()))) {
      return true;
    }
    const float last = sign * dock_.xy.y + spread;
    for (float height : {HALF_PLANE.y, sign * peer.y, last + epsilon, sign * start.y - 2 * epsilon}) {
      if (height > last && height <= HALF_PLANE.y && (!inside || height < sign * start.y - epsilon) &&
          blocked({-HALF_PLANE.x, sign * height}, {-1.f, 0.f})) {
        return true;
      }
    }
    return false;
  };
  return closed(-1.f) && closed(1.f);
}

bool Pilot::approach_with_pass(Point start, Parked other, Route& route, float pass, bool last_pass) const
{
  if (edge_gap(dock_.xy) < DOCK_EDGE_GAP) {
    return false;
  }
  // A measured stop can fall just inside the extra turn allowance.
  // Require the moving margin even for the last attempt. Once the
  // camera has locked, turn_fits checks the actual pivot and heading.
  if (phase_ != Phase::ACQUIRE && edge_gap(start) < (last_try_ ? DRIVE_EDGE : TURN_EDGE)) {
    return false;
  }
  const Point axis = direction(dock_.yaw);
  const Point to_dock = dock_.xy - start;
  // A landing can leave the waiting rover already on the final straight.
  // Sending it back out to a staging point may require a U-turn against
  // the wing. Recheck this shortcut after a stationary visual lock.
  const float remaining = to_dock.dot(axis);
  if (remaining >= 0.04f && remaining <= LONGEST_STRAIGHT &&
      std::abs(cross(axis, to_dock)) <= std::min(limits_.stop_y, remaining * 0.15f) && gap(start) >= TRANSIT_GAP &&
      (!other.present || separation(start, dock_.xy, other.xy) >= pass) && turn_fits(start, start, true)) {
    route.points[0] = start;
    route.count = 1;
    return true;
  }
  // The last leg is always straight and tag-21 guided. A short approach
  // can fit between the spar and the surveyed edge when the usual one cannot.
  // Leave room for a full pivot when possible. If that closes a
  // passage, progressively reduce the planning allowance. Acquisition
  // always checks the first pivot again from a stationary visual lock.
  const bool locked = phase_ == Phase::ACQUIRE;
  const float margins[] = {
      DRIVE_EDGE + geometry_.axle_ahead,
      locked ? TURN_EDGE : RESERVE + 0.055f,
      (locked || recovery_) ? DRIVE_EDGE : DOCK_EDGE_GAP,
  };
  const int attempts = !locked || last_pass ? 3 : 2;
  // At the nominal dock an 85.5 mm straight still starts outside
  // the 120 mm planning cushion. Try each distance in this order.
  constexpr std::array<float, 4> approaches{LONGEST_STRAIGHT, 0.25f, 0.18f, 0.12f};
  constexpr std::array<float, 3> short_approaches{0.10f, 0.088f, 0.0855f};
  static_assert(approaches.size() + short_approaches.size() + 7 <= Route::MAX);
  constexpr float short_edges[] = {DOCK_EDGE_GAP, RESERVE + 0.030f, DRIVE_EDGE};
  for (int i = 0; i < attempts; ++i) {
    Route stages;
    auto add_stage = [&](float distance, float edge) {
      const Point staging = dock_.xy - axis * distance;
      if (edge_gap(staging) >= edge && (!other.present || separation(staging, dock_.xy, other.xy) >= pass)) {
        stages.points[stages.count++] = staging;
      }
    };
    const float room = locked ? DOCK_EDGE_GAP : short_edges[i];
    for (float distance : approaches) {
      add_stage(distance, TURN_EDGE);
    }
    for (float distance : short_approaches) {
      add_stage(distance, room);
    }
    // Back off the preferred approach length only after testing all
    // the longer straights. If the camera shifts the surveyed edge
    // again, recheck with the new position while stationary.
    // The tight lane adds a 45.5 mm straight. With the nominal
    // dock, its start is 80.5 mm from the wing after the rover radius.
    if ((!locked || last_pass) && i == 2) {
      add_stage(0.075f, RESERVE + 0.027f);
      if (locked || recovery_) {
        add_stage(0.068f, DRIVE_EDGE);
        add_stage(0.065f, DRIVE_EDGE);
        add_stage(0.061f, DRIVE_EDGE);
        if (locked || tight_lane_) {
          add_stage(0.056f, DRIVE_EDGE);
          add_stage(0.051f, DRIVE_EDGE);
          if (tight_lane_) {
            add_stage(SHORT_STRAIGHT, DRIVE_EDGE);
          }
        }
      }
      // Only add missing lengths. Each approach occupies at most one slot.
      for (float distance : short_approaches) {
        if (locked && edge_gap(dock_.xy - axis * distance) < room) {
          add_stage(distance, short_edges[i]);
        }
      }
    }
    if (stages.count && path(start, stages.points[0], other, pass, false, route, margins[i], &stages)) {
      return true;
    }
    if (i == 2 && tight_lane_ && (locked || last_try_)) {
      // Try the shortest staging chord if the usual one is outside
      // the pad margin. A fresh stationary camera lock must confirm
      // that the same opening still exists before the rover drives.
      const Point previous = dock_.xy - axis * SHORT_STRAIGHT;
      if (stages.count < Route::MAX && edge_gap(previous) < DRIVE_EDGE) {
        add_stage(MIN_STRAIGHT, DRIVE_EDGE);
      }
      if (stages.count && path(start, stages.points[0], other, pass, false, route, margins[i], &stages, true)) {
        return true;
      }
    }
  }
  return false;
}

bool Pilot::plan(
    float minimum_gap,
    std::uint8_t* unreachable,
    bool corners_only,
    float offset,
    float forecast,
    bool& turn_room
)
{
  // All candidates lie on an inset perimeter. Scaling a target down to
  // camera range could put the parked rover in the landing area.
  // Prefer room to swing behind the axle when looking toward a new landing.
  // In a centered landing the closer inset can violate the airframe gap.
  // Try each inset at a corner before moving along either edge.
  // The outer stop can leave the only passage alongside a fin. During
  // a short reverse, also test a shallow stop with 1 mm beyond the
  // nominal pivot allowance. A measured stop can close that passage,
  // so capture checks both poses afresh before either rover moves again.
  const float outer = RADIUS + RESERVE + (forecast < STOP_ALLOWANCE ? 0.061f : 0.070f);
  const float pivot = RADIUS + TURN_EDGE + std::max(0.05f, geometry_.axle_ahead);
  // A corner farther inboard may bring both prints into view or
  // allow one rover to pass a peer blocking the usual perimeter.
  // One more inset is for views along the span on an exchange.
  // A stopped peer can block the turn that would keep the spar in view.
  // Never choose it for a routine park in a clear corner.
  const float margins[INSETS] = {pivot + 0.040f, pivot, outer, RADIUS + TURN_EDGE + 0.001f, 0.435f, 0.520f};
  // The nominal pivot inset is nearest a foot. Prefer it when the survey
  // uncertainty leaves the same room for turning as the inner one.
  constexpr int priority[INSETS] = {2, 3, 1, 1, 1, 1};
  // The returning rover carries an independent position error from
  // its previous landing. Avoid parking beside its first pivot when
  // there is a comparable option. Keep the narrower passage available.
  const float peer_room =
      other_.present ? PEER_PASS + STOP_ALLOWANCE + 2 * POSITION_ERROR + HEADING_ERROR * other_.xy.length() : 0;
  auto swing_room = [&](Point p, int inset) {
    if (other_.present && (p - other_.xy).length() < peer_room) {
      return false;
    }
    if (inset == 0) {
      return true;
    }
    // Project the small heading rotation onto each pad normal. A long
    // reverse along one edge mainly affects that edge, not the far end.
    for (int edge = 0; edge < 4; ++edge) {
      const Point n = normals_[edge];
      const float shift =
          HEADING_ERROR * std::abs(cross(n, p)) + 0.5f * HEADING_ERROR * HEADING_ERROR * std::abs(n.dot(p));
      // The first rover parks facing the aircraft. Its axle stays fixed
      // when it looks for the new landing. Project the full outward
      // swing of the base on this edge and allow 6 mm for steering.
      float swing = SWING_ALLOWANCE;
      if (!other_.present) {
        const float toward = std::clamp(-n.dot(p) / p.length(), -1.f, 1.f);
        swing = std::max(swing, geometry_.axle_ahead * (1.f - toward)) + 0.006f;
      }
      if (n.dot(p) - distances_[edge] < RADIUS + RESERVE + POSITION_ERROR + swing + shift) {
        return false;
      }
    }
    return true;
  };
  Point rings[INSETS][4];
  for (int i = 0; i < 4; ++i) {
    int prev = (i + 3) % 4;
    Point a = normals_[prev], b = normals_[i];
    for (int k = 0; k < INSETS; ++k) {
      Point v = b * (distances_[prev] + margins[k]) - a * (distances_[i] + margins[k]);
      rings[k][i] = Point{v.y, -v.x} * (1 / cross(a, b));
    }
  }
  const Point turn = reverse_end();
  const float pass = forecast < STOP_ALLOWANCE ? short_pass(tight_lane_) : PEER_PASS;
  const float regular = std::max(0.65f, minimum_gap);
  const float allowance = last_try_ && reverse_x_ == FINAL_REVERSE_X ? 0.020f : 0.030f;
  // Prefer the nearest corner, then walk the two adjoining edges. Within
  // each step prefer room for the first pivot on the next landing.
  // When only tighter spaces exist, search the entire perimeter.
  // Rank 0 is a close stop. Each inset has two ranks, one for a
  // regular gap and one for the preferred gap.
  // Rank predicted views ahead of room to turn, then compare gaps.
  // A weak prediction alone cannot exclude an otherwise drivable stop.
  constexpr int TURN_BONUS = 2 * INSETS + 1;
  constexpr int VIEW_BONUS = 2 * TURN_BONUS;
  constexpr int CLEAR_VIEW = 2 * VIEW_BONUS;
  int best_rank = -1;
  int corner_rank = -1;
  float best_cost = 100.f;
  int best_step = EDGE_STEPS / 2 + 1;
  // A fractional pass visits the inside of each interval once. From
  // the opposite end of the edge, reverse the interval numbering.
  const bool refine = offset > 0;
  const int last_step = corners_only ? 0 : EDGE_STEPS / 2 - (refine ? 1 : 0);
  for (int j = 0; j <= last_step; ++j) {
    for (int k = 0; k < INSETS; ++k) {
      // Try the deepest corners when no closer inset gave a clear view.
      // Search the whole inner perimeter only for a blocked exchange.
      const bool corner = !refine && j == 0;
      const bool inboard = k >= INSETS - 2;
      const bool extra_view = k == INSETS - 1;
      if (extra_view && (!recovery_ || !other_.present || !limits_.track_wing)) {
        continue;
      }
      if (inboard && !(recovery_ && other_.present) && (!corner || best_rank >= CLEAR_VIEW)) {
        continue;
      }
      const bool outermost = k == INSETS - 3;
      // The shallowest inset leaves only 46 mm beyond the reserve.
      // A rotation or a biased first fix can spend nearly all of that.
      // Try the other stops first and keep this path for recovery.
      if (outermost && (forecast >= STOP_ALLOWANCE || (best_rank >= 0 && !refine) || !recovery_)) {
        continue;
      }
      const auto& inset = rings[k];
      for (int i = 0; i < 4; ++i) {
        for (int sign : {-1, 1}) {
          if (!refine && sign == 1 && (j == 0 || j == EDGE_STEPS / 2)) {
            continue;
          }
          // A particular parking spot leaves the same return path for
          // the waiting rover whichever reverse point got us there. Index
          // intervals once per inset, clearing the cache between passes.
          const int interval = sign * j - (refine && sign < 0 ? 1 : 0);
          const int index = k * RING_POINTS + (i * EDGE_STEPS + interval + RING_POINTS) % RING_POINTS;
          auto& failed = unreachable[index / 8];
          const unsigned bit = 1u << (index % 8);
          if (failed & bit) {
            continue;
          }
          Point p = inset[i] + (inset[(i + 4 + sign) % 4] - inset[i]) * ((j + offset) / EDGE_STEPS);
          constexpr float END_VIEW = 0.85f;
          if (extra_view && (p.x < -0.42f || std::abs(p.y) < END_VIEW)) {
            continue;
          }
          float clearance = gap(p);
          // The tight pass runs only after every regular candidate at
          // every turn point has failed. Avoid repeating those searches.
          if (!refine && minimum_gap < STANDARD_GAP && clearance >= STANDARD_GAP + 0.030f) {
            continue;
          }
          // Near the far end of the span, a final swing around the
          // waiting rover can leave just one visible fin print. Try
          // a less oblique stop first. The final pass still tests
          // every target and the rover must always measure a pair.
          if (inboard && other_.present && !last_try_ && limits_.track_wing && std::abs(p.y) > END_VIEW &&
              p.x > -0.28f) {
            continue;
          }
          if (p.x >= -0.24f || clearance < minimum_gap + allowance ||
              edge_gap(p) < (outermost ? TURN_EDGE : RESERVE + 0.060f) ||
              (limits_.vision_range > 0 && p.length() > limits_.vision_range) ||
              (forecast < STOP_ALLOWANCE && p.length() > SHORT_RANGE) ||
              (other_.present && (p - other_.xy).length() < pass + forecast + 0.010f)) {
            continue;
          }
          bool preferred = clearance >= PARK_GAP + 0.030f;
          bool tight = clearance < regular + 0.030f;
          int rank = tight ? 0 : 2 * priority[k] - (preferred ? 0 : 1);
          // A parked rover can be closer to an edge than its saved fix
          // suggests. Favor the deepest inset or enough estimated room
          // for both the survey error and an outward swing on capture.
          const bool room = swing_room(p, k);
          if (room) {
            rank += TURN_BONUS;
          }
          // Turning immediately beside the spar can leave only the
          // fin visible by the end of a long, nearly spanwise reverse.
          // In this last-resort exit, favor a less oblique view of
          // the wing. Keep the other spots available as fallbacks.
          const float span = std::abs(p.y);
          constexpr float view_slope = 0.25f;
          const bool grazing = reverse_x_ >= SHORT_REVERSE_X && span > 0.90f && p.x > -view_slope * span;
          if (!limits_.track_wing || (parking_view(p) && !grazing)) {
            rank += CLEAR_VIEW;
          } else if (corner && usable_view(p, ParkChoice::CORNER)) {
            rank += VIEW_BONUS;
          }
          // At a square corner, moving both edges of the inset by d
          // shifts the rover by sqrt(2) * d. Credit that extra pivot room.
          float space_cost = std::sqrt(2.f) * std::max(0.f, pivot - margins[k]) - clearance;
          float lower_bound = tight ? space_cost : (p - turn).length();
          if (rank < best_rank || (rank == best_rank && (lower_bound >= best_cost || (!tight && j > best_step)))) {
            continue;
          }
          if (other_.present && both_sides_blocked(other_.xy, p, pass + forecast)) {
            failed |= bit;
            continue;
          }
          Route outbound, check;
          if (!path(turn, p, other_, pass, true, outbound, DRIVE_EDGE + geometry_.axle_ahead)) {
            continue;
          }
          if (other_.present && !approach_with_pass(other_.xy, {true, p}, check, pass + forecast)) {
            failed |= bit;
            continue;
          }
          float cost = space_cost;
          if (!tight) {
            Point prev = turn;
            cost = 0;
            for (int n = 0; n < outbound.count; ++n) {
              cost += (outbound.points[n] - prev).length();
              prev = outbound.points[n];
            }
          }
          if (rank > best_rank || cost < best_cost) {
            if (!refine && !j) {
              corner_rank = rank;
              choice_ = ParkChoice::CORNER;
            } else if (refine) {
              choice_ = ParkChoice::EDGE_REFINED;
            } else if (corner_rank < 0) {
              choice_ = ParkChoice::EDGE_ROUTE;
            } else if (corner_rank < VIEW_BONUS && rank >= VIEW_BONUS) {
              choice_ = ParkChoice::EDGE_VIEW;
            } else {
              choice_ = ParkChoice::EDGE_SPACE;
            }
            route_ = outbound;
            target_ = p;
            turn_room = room;
            park_gap_ = preferred ? PARK_GAP : (tight ? minimum_gap : regular);
            best_step = j;
            best_rank = rank;
            best_cost = cost;
          }
        }
      }
    }
    // After testing this distance from a corner, stop at a predicted
    // view with both turning room and at least a regular airframe gap.
    if (best_rank >= VIEW_BONUS && best_rank % VIEW_BONUS > TURN_BONUS) {
      return true;
    }
  }
  return best_rank >= 0;
}

bool Pilot::prepare(const Point (&corners)[4], Pose release, Geometry geometry, Parked waiting, Limits limits)
{
  if (!setup(corners, release, waiting, geometry, limits)) {
    return false;
  }
  if (waiting.present && limits_.capture_range > 0 && waiting.xy.length() > limits_.capture_range) {
    reason_ = "Waiting rover beyond acquisition range";
    return false;
  }
  reason_ = "No clear initial reverse corridor";
  if (edge_gap(release.xy) < DOCK_EDGE_GAP) {
    return false;
  }
  // A more demanding turn must not displace a workable route. Try it
  // only if every previous combination of departure and return failed.
  bool can_exit = false;
  if (search_parking(can_exit)) {
    return true;
  }
  if (!waiting.present && !limits_.track_wing) {
    return false;
  }
  recovery_ = true;
  if (can_exit && search_parking(can_exit)) {
    return true;
  }
  tight_lane_ = true;
  // Keep the very short departure behind all roomier alternatives.
  if (search_parking(can_exit) || (limits_.track_wing && search_parking(can_exit, true))) {
    return true;
  }
  if (!can_exit) {
    return false;
  }
  // Only now consider the shortest approach and widest departure arc.
  // A route with less stopping room must not displace a working one.
  last_try_ = true;
  return (waiting.present && search_parking(can_exit)) || (limits_.track_wing && search_parking(can_exit, true));
}

bool Pilot::search_parking(bool& can_exit, bool last_exit)
{
  const auto& release = dock_;
  const auto& waiting = other_;
  bool corridor = false;
  // Search all turn points for an actual corner before settling for
  // the edge. Only use the close clearance band after these searches.
  // Keep a route with a weak predicted view as a last resort. The pixel
  // estimate can be wrong in either direction, so it must not veto motion.
  struct Fallback {
    Route route;
    Point target;
    float gap;
    float reverse;
    ParkChoice choice;
    bool short_stop;
  } fallback{};
  auto finish = [&]() {
    // A wing can disappear in mid-curve. Prefer a turn with room to
    // swing the base back toward the spar, keeping the exact same first
    // waypoint and return route. Retain the original if no turn improves it.
    if (limits_.track_wing && reverse_x_ < EARLY_REVERSE_X && release.xy.x >= -0.30f) {
      const float room = DRIVE_EDGE + geometry_.axle_ahead;
      const Point first = route_.points[0];
      if (!backing_clear(reverse_end(), first, waiting, PEER_PASS, room)) {
        const float original = reverse_x_;
        reverse_x_ = EARLY_REVERSE_X;
        const Point end = reverse_end();
        if (edge_gap(end) < room || (waiting.present && separation(release.xy, end, waiting.xy) < PEER_PASS) ||
            !backing_clear(end, first, waiting, PEER_PASS, room)) {
          reverse_x_ = original;
        }
      }
    }
    // At the early turn the full ramp and an uncertain release
    // can still spend the survey allowance. Try the shorter exit
    // if the first chord still fits. On an exchange, reserve another
    // 10 mm for steering around the other rover. Otherwise keep the
    // longer reverse for more wing clearance during the pivot.
    const float turn_room = TURN_EDGE + (waiting.present ? 0.010f : 0.f);
    if (limits_.track_wing && reverse_x_ == EARLY_REVERSE_X && release.xy.x >= SHORT_REVERSE_X + 0.025f &&
        edge_gap(reverse_end()) < turn_room) {
      reverse_x_ = SHORT_REVERSE_X;
      if (edge_gap(reverse_end()) < DOCK_EDGE_GAP ||
          !backing_clear(reverse_end(), route_.points[0], waiting, PEER_PASS)) {
        reverse_x_ = EARLY_REVERSE_X;
      }
    }
    // A short chord around the stored position can cut close to the real
    // rover. Widen the reverse where possible, preserving the same stop
    // and return route. Never reject a narrow path for lack of extra room.
    if (waiting.present) {
      const Point end = reverse_end();
      const float room = std::min((target_ - waiting.xy).length(), separation(release.xy, end, waiting.xy));
      for (float width : {WIDE_PASS, (PEER_PASS + WIDE_PASS) * 0.5f}) {
        if (room < width) {
          continue;
        }
        // An already clear path needs no additional turns.
        Point from = end;
        int i = 0;
        while (i < route_.count && backing_clear(from, route_.points[i], waiting, width)) {
          from = route_.points[i++];
        }
        if (i == route_.count) {
          break;
        }
        Route wider;
        if (path(end, target_, waiting, width, true, wider, TURN_EDGE + geometry_.axle_ahead + POSITION_ERROR)) {
          route_ = wider;
          break;
        }
      }
    }
    reason_ = "";
    estimate_ = release;
    phase_ = Phase::REVERSE;
    return true;
  };
  auto use_fallback = [&]() {
    route_ = fallback.route;
    target_ = fallback.target;
    park_gap_ = fallback.gap;
    reverse_x_ = fallback.reverse;
    choice_ = fallback.choice;
    short_stop_ = fallback.short_stop;
    return finish();
  };
  const float normal = std::max(STANDARD_GAP, limits_.fallback_gap);
  enum class Search {
    CORNERS,
    PERIMETER,
    CLOSE_CORNERS,
    CLOSE
  };
  // First search regular corners under both parking error budgets.
  // Then run each budget on the edges and close stops. Do not let a
  // shorter route to a close corner outrank an open edge spot.
  // A narrow opening can fall between adjacent targets, about 22 mm
  // apart. Only if *every* original route failed, fill those intervals
  // to about 4 mm spacing. Reuse the same bitmap on each pass.
  constexpr float offsets[] = {0.f, 0.f, 0.5f, 1.f / 3, 2.f / 3, 1.f / 6, 5.f / 6};
  for (unsigned attempt = 0; attempt < 2 * sizeof(offsets) / sizeof(offsets[0]); ++attempt) {
    const bool first_corners = attempt < 2;
    const float offset = offsets[attempt / 2];
    const bool refine = offset > 0;
    if (refine && (!corridor || fallback.route.count)) {
      break;
    }
    const float forecast = attempt % 2 ? SHORT_STOP_ALLOWANCE : STOP_ALLOWANCE;
    if (forecast < STOP_ALLOWANCE && !waiting.present && !corridor) {
      break;
    }
    const float pass = forecast < STOP_ALLOWANCE ? short_pass(tight_lane_) : PEER_PASS;
    std::uint8_t unreachable[RING_POINTS * INSETS / 8]{};
    for (Search search : {Search::CORNERS, Search::PERIMETER, Search::CLOSE_CORNERS, Search::CLOSE}) {
      // Corners were tested on the original grid. Check both distance
      // bands in a single scan of the new points between them.
      if (refine && search != Search::PERIMETER) {
        continue;
      }
      const bool close = search == Search::CLOSE || search == Search::CLOSE_CORNERS;
      const bool corners = search == Search::CORNERS || search == Search::CLOSE_CORNERS;
      if (first_corners != (search == Search::CORNERS)) {
        continue;
      }
      if ((search != Search::CORNERS && !corridor) || (close && limits_.fallback_gap >= normal)) {
        break;
      }
      bool saved_tight_turn = false;
      for (float x : {-0.395f, -0.375f, -0.367f, EARLY_REVERSE_X, SHORT_REVERSE_X, FINAL_REVERSE_X}) {
        if ((x == FINAL_REVERSE_X) != last_exit) {
          continue;
        }
        const bool early = x > -HALF_PLANE.x - RADIUS - RESERVE;
        if (early && (!limits_.track_wing || x > release.xy.x - (last_exit ? 0.0135f : 0.025f))) {
          continue;
        }
        reverse_x_ = x;
        Point end = reverse_end();
        // The wing-tracked early turn is still moving away from the
        // spar. Keep the same survey tolerance as at the release pose.
        const float initial_gap = tight_lane_ && x >= SHORT_REVERSE_X ? DRIVE_EDGE : DOCK_EDGE_GAP;
        if (edge_gap(end) < (early ? initial_gap : RESERVE + 0.043f) ||
            (waiting.present && separation(release.xy, end, waiting.xy) < pass)) {
          continue;
        }
        Route available;
        can_exit = true;
        if (!corridor && waiting.present && !approach(waiting.xy, {}, available)) {
          reason_ = "No clear approach to the payload side of the spar";
          return false;
        }
        corridor = true;
        reason_ = "No perimeter target with a clear exchange route";
        bool turn_room = false;
        const float gap = close || refine ? limits_.fallback_gap : normal;
        if (plan(gap, unreachable, corners, offset, forecast, turn_room)) {
          // Preserve the chosen stopping budget even for a corner
          // with plenty of airframe clearance but a narrow return lane.
          short_stop_ = waiting.present && forecast < STOP_ALLOWANCE;
          if (!limits_.track_wing || usable_view(target_, choice_)) {
            if (choice_ != ParkChoice::CORNER && fallback.route.count && fallback.choice == ParkChoice::CORNER) {
              choice_ = usable_view(fallback.target, fallback.choice) ? ParkChoice::EDGE_SPACE : ParkChoice::EDGE_VIEW;
            }
            if (turn_room) {
              return finish();
            }
            // Another reverse length may open a corner with more room
            // to swing. Keep this one if no better view or turn fits.
            if (!saved_tight_turn && (!fallback.route.count || !usable_view(fallback.target, fallback.choice))) {
              fallback = {route_, target_, park_gap_, reverse_x_, choice_, short_stop_};
              saved_tight_turn = true;
            }
          }
          if (!fallback.route.count) {
            fallback = {route_, target_, park_gap_, reverse_x_, choice_, short_stop_};
          }
        }
      }
      // The first rover will have to turn after an unknown landing.
      // Prefer a roomier edge if the only available corner is tight.
      if (saved_tight_turn && (!limits_.track_wing || waiting.present)) {
        return use_fallback();
      }
    }
  }
  if (fallback.route.count) {
    return use_fallback();
  }
  return false;
}

bool Pilot::capture(
    const Point (&corners)[4],
    Pose dock,
    Pose waiting,
    Parked delivered,
    Geometry geometry,
    Limits limits
)
{
  if (!setup(corners, dock, delivered, geometry, limits)) {
    return false;
  }
  if (limits_.capture_range > 0 && waiting.xy.length() > limits_.capture_range) {
    reason_ = "Waiting rover beyond acquisition range";
    return false;
  }
  reason_ = "No clear approach to the payload side of the spar";
  if (!finite(waiting.xy) || !(std::abs(waiting.yaw) <= TAU / 2 + 1e-5f)) {
    return false;
  }
  if (!approach(waiting.xy, delivered, route_)) {
    recovery_ = true;
    if (!approach(waiting.xy, delivered, route_)) {
      tight_lane_ = true;
      if (!approach(waiting.xy, delivered, route_)) {
        last_try_ = true;
        if (!approach(waiting.xy, delivered, route_)) {
          return false;
        }
      }
    }
  }
  reason_ = "";
  estimate_ = waiting;
  parked_axle_ = waiting.xy + direction(waiting.yaw) * geometry_.axle_ahead;
  target_ = dock.xy;
  returning_ = true;
  phase_ = Phase::ACQUIRE;
  return true;
}
}  // namespace parking
