#pragma once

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
    return std::hypot(x, y);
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

struct Limits {
  float vision_range = 1.42f;
  float stop_x = 0.020f;
  float stop_y = 0.020f;
  float stop_yaw = 0.10f;
  float capture_range = 2.35f;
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
constexpr float RESERVE = 0.12f;
constexpr float PARK_GAP = 0.80f;
constexpr float TAU = 6.283185307f;
Point direction(float yaw);
float wrap(float angle);
float gap(Point p);

// All timestamps are monotonic microseconds on the consumer clock. The caller
// must supply newly sampled, paired encoder counts and the interval mean gyro.
struct Sample {
  int64_t now_us;
  int64_t left_ticks;
  int64_t right_ticks;
  float gyro_z;
  bool telemetry_ok;
  int64_t camera_us;  // Zero for no valid multi-tag solution this tick.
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
  bool accepted() const
  {
    return accepted_;
  }

private:
  bool setup(const Point (&corners)[4], Pose dock, Parked other, Geometry geometry, Limits limits);
  bool plan();
  bool approach(Point start, Parked other, Route& route, float stop_allowance = 0.f) const;
  bool clear(Point p, float edge, float frame) const;
  WheelDrive::Pair return_step(const Sample& s);
  void acquire(int64_t now, Phase resume);
  bool in_dock(Pose p) const;
  float edge_gap(Point p) const;
  bool predict(const Sample& s);
  void correct(const Sample& s);
  WheelDrive::Pair move(float speed, float turn);
  WheelDrive::Pair hold(const char* reason);

  Geometry geometry_{};
  Limits limits_{};
  Parked other_{};
  Pose dock_{};
  Route route_{};
  int next_ = 0;
  bool returning_ = false;
  Phase resume_ = Phase::TRANSIT;
  int64_t phase_start_ = 0;
  int64_t front_fix_ = 0;
  int64_t stopped_since_ = 0;
  float last_fix_travel_ = 0;
  Point look_{};
  int scan_ = 0;
  int64_t looking_since_ = 0;
  float turn_disagreement_ = 0;
  int fixes_ = 0;
  Point normals_[4]{};
  float distances_[4]{};
  Pose estimate_{};
  Point target_{};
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
  bool still_ = false;
  bool accepted_ = false;
};

}  // namespace parking
