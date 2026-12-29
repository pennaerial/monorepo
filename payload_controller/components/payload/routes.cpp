#include <algorithm>
#include <cmath>

#include "parking.hpp"

namespace parking
{
namespace
{
// All distances refer to rover base centers. Include the peer's footprint and
// allowance for its saved fix, our tracking error and the offset front axle.
constexpr float PEER_PASS = 0.35f;
constexpr float PEER_PARK = 0.48f;
constexpr float TURN_EDGE = RESERVE + 0.045f;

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

// Segment vs. the wing rectangle expanded for the rover and its off-center
// pivot. Test the whole segment, even when both endpoints are clear.
bool crosses_wing(Point a, Point b)
{
  Point d = b - a;
  float first = 0, last = 1;
  auto clip = [&](float p, float v, float extent) {
    if (std::abs(v) < 1e-6f) {
      return std::abs(p) <= extent;
    }
    float t0 = (-extent - p) / v, t1 = (extent - p) / v;
    first = std::max(first, std::min(t0, t1));
    last = std::min(last, std::max(t0, t1));
    return first <= last;
  };
  return clip(a.x, d.x, 0.365f) && clip(a.y, d.y, 0.645f);
}

bool finite(Point p)
{
  return std::isfinite(p.x) && std::isfinite(p.y);
}
}  // namespace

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
  return finite(p) && edge_gap(p) >= edge && gap(p) >= frame && (!other_.present || (p - other_.xy).length() >= 0.27f);
}

bool Pilot::setup(const Point (&corners)[4], Pose dock, Parked other, Geometry geometry, Limits limits)
{
  *this = Pilot{};
  reason_ = "Check geometry, limits or dock pose";
  if (!(geometry.radius > 0 && geometry.radius < 0.1f && geometry.track > 0 && geometry.track < 0.5f &&
        geometry.axle_ahead >= 0 && geometry.axle_ahead < RADIUS && geometry.ticks_per_turn >= 1 &&
        geometry.ticks_per_turn < 1e6f && dock.xy.x <= -0.26f && dock.xy.x >= -0.35f && std::abs(dock.xy.y) < 0.10f &&
        std::abs(dock.yaw) < 0.15f && limits.vision_range >= 1.f && limits.vision_range <= 3.f &&
        limits.capture_range >= 0.5f && limits.capture_range <= 3.5f && limits.stop_x > 0 && limits.stop_x <= 0.04f &&
        limits.stop_y > 0 && limits.stop_y <= 0.04f && limits.stop_yaw > 0 && limits.stop_yaw <= 0.2f)) {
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
    if (!(std::abs(length - 2.4384f) < 0.15f)) {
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

bool Pilot::approach(Point start, Parked other, Route& route, float stop_allowance) const
{
  // Enter the final straight on the docking face. The only path allowed to
  // enter the enlarged airframe envelope is this checked final segment.
  Point staging = dock_.xy - direction(dock_.yaw) * 0.32f;
  float pass = PEER_PASS + stop_allowance;
  if (edge_gap(start) < TURN_EDGE || edge_gap(staging) < TURN_EDGE || edge_gap(dock_.xy) < RESERVE + 0.035f ||
      (other.present && separation(staging, dock_.xy, other.xy) < pass)) {
    return false;
  }
  Point nodes[Route::MAX] = {start, staging};
  int n = 2;
  auto add = [&](Point p) {
    float turn_margin = RESERVE + geometry_.axle_ahead + 0.025f;
    if (edge_gap(p) >= turn_margin && (!other.present || (p - other.xy).length() >= pass)) {
      nodes[n++] = p;
    }
  };
  for (int i = 0; i < 4; ++i) {
    Point sign{i < 2 ? -1.f : 1.f, i % 2 ? -1.f : 1.f};
    Point corner{sign.x * 0.43f, sign.y * 0.71f};
    // Keep the turn inside a narrow DLZ while preserving the same inflated
    // wing exclusion rectangle and the same segment checks.
    if (edge_gap(corner) < TURN_EDGE + 0.04f) {
      Point inner = corner - sign * 0.05f;
      if (edge_gap(inner) > edge_gap(corner)) {
        corner = inner;
      }
    }
    add(corner);
  }
  if (other.present) {
    for (int i = 0; i < 8; ++i) {
      add(other.xy + direction(i * TAU / 8) * (0.405f + stop_allowance));
    }
  }

  // Dijkstra on at most 14 points. The inset DLZ is convex, so clear
  // endpoints suffice for the boundary. The wing and peer need segment tests.
  float cost[Route::MAX];
  bool visited[Route::MAX]{};
  int previous[Route::MAX]{};
  std::fill_n(cost, n, 100.f);
  cost[0] = 0;
  route.count = 0;
  for (int step = 0; step < n; ++step) {
    int u = -1;
    for (int i = 0; i < n; ++i) {
      if (!visited[i] && cost[i] < 100 && (u < 0 || cost[i] < cost[u])) {
        u = i;
      }
    }
    if (u < 0) {
      return false;
    }
    if (u == 1) {
      for (int j = 1; j; j = previous[j]) {
        route.points[route.count++] = nodes[j];
      }
      std::reverse(route.points, route.points + route.count);
      return true;
    }
    visited[u] = true;
    for (int j = 0; j < n; ++j) {
      if (visited[j] || crosses_wing(nodes[u], nodes[j]) ||
          (other.present && separation(nodes[u], nodes[j], other.xy) < pass)) {
        continue;
      }
      float travel = cost[u] + (nodes[j] - nodes[u]).length();
      if (travel < cost[j]) {
        cost[j] = travel;
        previous[j] = u;
      }
    }
  }
  return false;
}

bool Pilot::plan()
{
  // All candidates lie on an inset perimeter. Scaling a target down to camera
  // range can put it right in the landing area, so reject it instead.
  // Prefer room to swing behind the axle when looking toward a new landing.
  // In a centered landing the closer inset can violate the airframe gap.
  // Try both insets at a corner before moving along either edge.
  constexpr float outer = RADIUS + RESERVE + 0.07f;
  const float margins[] = {RADIUS + TURN_EDGE + std::max(0.05f, geometry_.axle_ahead), outer};
  Point rings[2][4];
  for (int i = 0; i < 4; ++i) {
    int prev = (i + 3) % 4;
    Point a = normals_[prev], b = normals_[i];
    for (int k = 0; k < 2; ++k) {
      Point v = b * (distances_[prev] + margins[k]) - a * (distances_[i] + margins[k]);
      rings[k][i] = Point{v.y, -v.x} * (1 / cross(a, b));
    }
  }
  float best = -1;
  Point turn = dock_.xy - direction(dock_.yaw) * 0.115f;
  for (int j = 0; j <= 20; ++j) {
    for (const auto& inset : rings) {
      for (int i = 0; i < 4; ++i) {
        for (int sign : {-1, 1}) {
          float t = j / 40.f;
          Point p = inset[i] + (inset[(i + 4 + sign) % 4] - inset[i]) * t;
          if (p.length() > limits_.vision_range || p.x > -0.72f || std::abs(p.y) > -1.12f * p.x ||
              edge_gap(p) < RESERVE + 0.06f || gap(p) < PARK_GAP + 0.030f) {
            continue;
          }
          if (other_.present && ((p - other_.xy).length() < PEER_PARK || separation(turn, p, other_.xy) < PEER_PASS)) {
            continue;
          }
          if (gap(p) <= best) {
            continue;
          }
          // Before allowing delivery, reserve a route for the waiting rover
          // with the new parking position acting as an obstacle.
          Route check;
          if (other_.present && !approach(other_.xy, {true, p}, check, 0.045f)) {
            continue;
          }
          target_ = p;
          best = gap(p);
        }
      }
      if (best > 0) {
        return true;
      }
    }
  }
  return false;
}

bool Pilot::prepare(const Point (&corners)[4], Pose release, Geometry geometry, Parked waiting, Limits limits)
{
  if (!setup(corners, release, waiting, geometry, limits)) {
    return false;
  }
  Point end = release.xy - direction(release.yaw) * 0.27f;
  if (waiting.present && waiting.xy.length() > limits_.capture_range) {
    reason_ = "Waiting rover beyond acquisition range";
    return false;
  }
  if (edge_gap(release.xy) < RESERVE + 0.035f || edge_gap(end) < RESERVE + 0.035f ||
      (waiting.present && separation(release.xy, end, waiting.xy) < PEER_PASS)) {
    reason_ = "No clear initial reverse corridor";
    return false;
  }
  if (!plan()) {
    reason_ = "No perimeter target with a clear exchange route";
    return false;
  }
  estimate_ = release;
  phase_ = Phase::REVERSE;
  return true;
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
  if (waiting.xy.length() > limits_.capture_range) {
    reason_ = "Waiting rover beyond acquisition range";
    return false;
  }
  if (!finite(waiting.xy) || !(std::abs(waiting.yaw) <= TAU / 2 + 1e-5f) || !approach(waiting.xy, delivered, route_)) {
    reason_ = "No clear approach to the payload side of the spar";
    return false;
  }
  estimate_ = waiting;
  target_ = dock.xy;
  returning_ = true;
  phase_ = Phase::ACQUIRE;
  return true;
}
}  // namespace parking
