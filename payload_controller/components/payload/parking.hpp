#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "wheel_drive.hpp"

namespace parking
{
// Metres in the landed aircraft frame. +X points from the dock toward the gear.
struct Point {
  float x;
  float y;

  Point operator+(Point b) const
  {
    return {x + b.x, y + b.y};
  }
  Point operator-(Point b) const
  {
    return {x - b.x, y - b.y};
  }
  Point operator*(float k) const
  {
    return {x * k, y * k};
  }
  float dot(Point b) const
  {
    return x * b.x + y * b.y;
  }
  float length() const
  {
    // Distances are local to a meter-scale landing pad.
    return std::sqrt(dot(*this));
  }
};

struct Pose {
  Point xy;
  float yaw;
};

struct Geometry {
  float radius = 0.01611839f;
  float track = 0.12132f;
  float axle_ahead = 0.0425f;
  float ticks_per_turn = 617.0f;
};

constexpr float RESERVE = 0.12f;
// The hatched band is preferred parking space to leave free. The surveyed
// pad boundary is measured from the rim of the rover, never its center.
constexpr float EDGE_ALLOWANCE = 0.025f;
constexpr float DRIVE_EDGE = RESERVE + EDGE_ALLOWANCE;  // Preferred planning inset.
constexpr float PEER_DISTANCE = 0.27f;                  // Center to center.
constexpr float TRANSIT_GAP = 0.065f;
constexpr float SWING_GAP = 0.016f;      // Preferred pivot clearance for a narrow passage.
constexpr float MIN_BODY_GAP = 0.006f;   // Experimental lower bound for either disk.
constexpr float CLOSE_TRANSIT = 0.035f;  // Same nominal rim gap as the dock.
// Preferred approach margin. A constrained approach can use a smaller
// one when the full body and offset axle still clear the aircraft.
constexpr float NARROW_GAP = 0.095f;
constexpr float SHORT_RANGE = 1.10f;
constexpr float STANDARD_GAP = 0.35f;

struct Limits {
  // Zero means no preflight distance veto. Fresh fixes are still required in motion.
  float vision_range = 0.f;
  float stop_x = 0.020f;
  float stop_y = 0.020f;
  float stop_yaw = 0.10f;
  float capture_range = 0.f;
  float fallback_gap = RESERVE;
  bool track_wing = false;
  // Experimental tight-release geometry. Opt in after measuring the loaded rover.
  bool compact_delivery = false;
};

// A stationary rover is an obstacle for the entire maneuver. Only one drives at a time.
struct Parked {
  bool present = false;
  Point xy{};
};

struct Route {
  static constexpr int MAX = 14;
  Point points[MAX]{};
  int count = 0;
};

constexpr float RADIUS = 0.10f;
constexpr float NEAR_PEER = 2 * RADIUS + MIN_BODY_GAP;
// Preferred clearance at release and the first turn. The standard-lens
// fallback can spend this reserve down to the physical rim.
constexpr float DOCK_EDGE_GAP = RESERVE + 0.035f;
constexpr float EARLY_REVERSE_X = -0.325f;
constexpr float SHORT_REVERSE_X = -0.311f;
// Only for a blocked exit with a view of the front wing. At the
// example dock the base is still moving away from the spar here.
constexpr float FINAL_REVERSE_X = -0.294f;
constexpr Point HALF_PLANE{0.145f, 0.425f};
constexpr float PARK_GAP = 0.80f;
constexpr float BACKING_ANGLE = 0.70f;
constexpr int BACKING_STEPS = 160;
enum class ParkChoice {
  CORNER,
  EDGE_ROUTE,
  EDGE_VIEW,
  EDGE_SPACE,
  EDGE_REFINED,
  RETURN_LANE,
  EDGE_BAND,
  CLEAR_DOCK
};
constexpr float TAU = 6.283185307f;
Point direction(float yaw);
float wrap(float angle);
inline Point nearest_airframe(Point p)
{
  return {std::clamp(p.x, -HALF_PLANE.x, HALF_PLANE.x), std::clamp(p.y, -HALF_PLANE.y, HALF_PLANE.y)};
}
float gap(Point p);
bool crosses_wing(Point a, Point b, float safety);

// All timestamps are monotonic microseconds on the consumer clock. The caller
// must supply newly sampled, paired encoder counts and the interval mean gyro.
struct Sample {
  int64_t now_us;
  int64_t left_ticks;
  int64_t right_ticks;
  float gyro_z;
  bool telemetry_ok;
  int64_t camera_us;  // Zero for no valid camera fix this tick.
  Pose camera_base;
  uint32_t tags = 0;  // Bit i indicates an accepted observation of aircraft tag i.
};

enum class Phase {
  HOLD,
  REVERSE,
  DRIVE,
  SETTLE,
  READY,
  ACQUIRE,
  TRANSIT,
  ALIGN,
  DOCK,
  VERIFY
};

class Pilot
{
public:
  // corners must trace the perimeter in either direction. Call before release.
  bool
  prepare(const Point (&corners)[4], Pose release, Geometry geometry = {}, Parked waiting = {}, Limits limits = {});
  bool capture(
      const Point (&corners)[4],
      Pose dock,
      Pose waiting,
      Parked delivered = {},
      Geometry geometry = {},
      Limits limits = {}
  );
  bool delivery_only() const
  {
    return delivery_only_;
  }
  bool transit_delivery() const
  {
    return transit_delivery_;
  }
  const Route& route() const
  {
    return route_;
  }
  // Call at 10 Hz only after confirming release. A hold cannot restart itself.
  WheelDrive::Pair step(const Sample& sample);
  Phase phase() const
  {
    return phase_;
  }
  const char* reason() const
  {
    return reason_;
  }
  Pose estimate() const
  {
    return estimate_;
  }
  Point target() const
  {
    return target_;
  }
  float park_gap() const
  {
    return park_gap_;
  }
  Point reverse_end() const;
  // Return the next point on the sampled reverse. A false return
  // means the rest is a straight segment inside the normal spar view.
  bool backing_sample(Point from, Point to, Point& next) const;
  ParkChoice park_choice() const
  {
    return choice_;
  }
  // Report a route that needs the outer band or the smallest turn clearances.
  float moving_edge() const
  {
    return edge_floor_;
  }
  bool close_pass() const
  {
    return close_pass_;
  }
  bool tight_clearance() const
  {
    return tight_lane_;
  }
  float reverse_speed() const
  {
    // On the last, shortest exit the normal ramp can use most of the
    // available travel. Creep so the pivot can start before the edge.
    // A lateral release error can put the rear closer to the pad edge
    // than the nominal dock. Leave room for yaw and the wheel ramp.
    if (transit_delivery_) {
      return reverse_x_ > EARLY_REVERSE_X || edge_gap(reverse_end()) < EDGE_ALLOWANCE ? 0.018f : 0.055f;
    }
    if (reverse_x_ == FINAL_REVERSE_X && edge_gap(dock_.xy) < EDGE_ALLOWANCE) {
      return 0.012f;
    }
    const bool creep = reverse_x_ > EARLY_REVERSE_X || edge_gap(reverse_end()) < RESERVE + 0.080f;
    return creep ? 0.030f : 0.071f;
  }
  float reverse_switch() const
  {
    if (transit_delivery_) {
      return std::min(dock_.xy.x, reverse_x_ + (reverse_speed() < 0.03f ? 0.003f : 0.008f));
    }
    // Leave 8 mm for the ramp at the example dock. A closer
    // release still has to reach the same side of the front face.
    if (reverse_x_ == FINAL_REVERSE_X) {
      if (edge_gap(dock_.xy) < EDGE_ALLOWANCE) {
        return std::min(-0.280f, dock_.xy.x - 0.002f);
      }
      return std::min(-0.284f, dock_.xy.x - 0.006f);
    }
    // Brake 20 mm before the 31 mm turn in very little space.
    // On longer exits allow 5–10 mm for the wheel ramp and tracking error.
    if (reverse_x_ > EARLY_REVERSE_X && edge_gap(reverse_end()) < RESERVE + 0.052f) {
      return reverse_x_ + 0.020f;
    }
    return reverse_x_ + (reverse_x_ > -0.395f ? 0.010f : 0.005f);
  }
  struct Guidance {
    float speed;
    float turn;
    bool settle;
  };
  Guidance guidance(Pose base, Point waypoint, bool final, bool stale);
  bool accepted() const
  {
    return accepted_;
  }

private:
  bool plan_delivery();
  bool transit_parking(bool corners_only);
  Point inset_corner(int i, float inset) const;
  bool preferred_parking();
  bool search_parking(bool& can_exit, bool last_exit = false);
  bool flexible_parking(bool have_plan);
  bool open_approach(Point start, Parked other, Route& route, float forecast, float bound, bool tightest_only = false)
      const;
  bool choose_approach(Point start, Parked other, Route& route);
  bool
  setup(const Point (&corners)[4], Pose dock, Parked other, Geometry geometry, Limits limits, bool delivery = false);
  bool
  plan(float minimum_gap, std::uint8_t* unreachable, bool corners_only, float offset, float forecast, bool& turn_room);
  float backing_angle() const;
  bool reachable(Point from, Point to) const;
  bool limit_reverse(Point from, Point& delta) const;
  bool path(
      Point start,
      Point goal,
      Parked obstacle,
      float pass,
      bool reverse,
      Route& route,
      float margin,
      const Route* stages = nullptr,
      bool shortest = false,
      float channel = -1.f
  ) const;
  bool backing_clear(Point a, Point b, Parked obstacle, float pass, float edge = RESERVE + 0.035f) const;
  bool turn_fits(Point start, Point waypoint, bool last, bool flexible = false) const;
  bool reverses_course(Point p, Point to) const;
  bool rejoin(Point p, Point axle);
  bool approach(Point start, Parked other, Route& route) const;
  bool both_sides_blocked(
      Point start,
      Point peer,
      float pass,
      float wing = 0.f,
      float margin = DRIVE_EDGE,
      float bound = 100.f
  ) const;
  bool approach_with_pass(Point start, Parked other, Route& route, float pass, bool last_pass = false) const;
  bool clear(Point p, float edge, float frame) const;
  // In a narrow corridor a sideways pivot may need the clearance
  // normally reserved for docking. The footprint is included in gap().
  float transit_gap() const
  {
    return open_lane_ ? CLOSE_TRANSIT : TRANSIT_GAP;
  }
  // A scan on the offset axle can use part of the free space left by
  // the planned chord. Keep a positive margin outside the full footprint.
  float peer_limit() const
  {
    return close_pass_ ? NEAR_PEER : PEER_DISTANCE;
  }
  float swing_gap() const
  {
    if (close_pass_) {
      return MIN_BODY_GAP;
    }
    return open_lane_ ? SWING_GAP : TRANSIT_GAP;
  }
  float turn_edge() const
  {
    return open_lane_ ? edge_floor_ : DRIVE_EDGE;
  }
  bool open_space(Point axle) const;
  Point stage_target(Point axle, Point waypoint, bool narrow) const;
  Point turn_target(Point point, float room, float limit) const;
  WheelDrive::Pair transit_step(int64_t now);
  WheelDrive::Pair return_step(const Sample& s);
  void acquire(int64_t now, Phase resume);
  bool in_dock(Pose p) const;
  float edge_gap(Point p) const;
  bool predict(const Sample& s);
  void correct(const Sample& s);
  bool can_align_survey() const;
  void align_survey(Pose fix);
  WheelDrive::Pair steer_clear(WheelDrive::Pair nominal, float speed, float turn, float allowance) const;
  WheelDrive::Pair move(float speed, float turn);
  WheelDrive::Pair hold(const char* reason);

  Geometry geometry_{};
  Limits limits_{};
  Parked other_{};
  Pose dock_{};
  Route route_{};
  int next_ = 0;
  // Retry with smaller planning buffers only after the ordinary search.
  // A fresh lock during capture can also require a tight lane on its own.
  bool recovery_ = false;
  bool rejoining_ = false;
  bool tight_lane_ = false;
  bool last_try_ = false;
  bool open_lane_ = false;
  float edge_floor_ = DRIVE_EDGE;
  bool delivery_only_ = false;
  bool transit_delivery_ = false;
  bool close_pass_ = false;
  bool returning_ = false;
  Phase resume_ = Phase::TRANSIT;
  int64_t phase_start_ = 0;
  int64_t front_fix_ = 0;
  int64_t stopped_since_ = 0;
  float last_fix_travel_ = 0;
  Point look_{};
  Point parked_axle_{};
  Point last_scans_[2]{};
  int64_t first_pair_us_ = 0;
  bool short_stop_ = false;
  bool position_seen_ = false;
  bool shifted_fix_ = false;
  float late_fix_margin_ = 0;
  bool survey_aligned_ = false;
  int64_t survey_brake_us_ = 0;
  int scan_ = 0;
  int64_t looking_since_ = 0;
  float turn_disagreement_ = 0;
  int fixes_ = 0;
  uint32_t wing_lock_ = 0;
  Point normals_[4]{};
  float distances_[4]{};
  Pose estimate_{};
  Point target_{};
  ParkChoice choice_ = ParkChoice::CORNER;
  float reverse_x_ = -0.395f;
  float park_gap_ = PARK_GAP;
  Phase phase_ = Phase::HOLD;
  const char* reason_ = "Not prepared";
  WheelDrive::Pair command_{};
  int64_t start_ = 0;
  int64_t previous_ = 0;
  int64_t last_fix_ = 0;
  int64_t settled_ = 0;
  int64_t left_ = 0;
  int64_t right_ = 0;
  float dt_ = 0.1f;
  float travel_ = 0;
  float advance_ = 0;
  bool correcting_ = false;
  Point correction_target_{};
  bool still_ = false;
  bool accepted_ = false;
};

}  // namespace parking
