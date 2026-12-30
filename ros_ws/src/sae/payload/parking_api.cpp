// Caller-owned storage keeps independent missions isolated, even in one replay process.
#include <cstddef>
#include <new>

#include "parking.hpp"

using parking::Pilot;

extern "C" int pilot_abi()
{
  return 7;
}

extern "C" std::size_t pilot_bytes()
{
  static_assert(alignof(Pilot) <= alignof(double));
  return sizeof(Pilot);
}

extern "C" const char* plan_maneuver(
    void* storage,
    const float* xy,
    const float* dock,
    const float* start,
    const float* peer,
    const float* geometry,
    const float* limits,
    float* target,
    float* route,
    int capacity
)
{
  auto& pilot = *new (storage) Pilot{};
  parking::Point corners[4];
  for (int i = 0; i < 4; ++i) {
    corners[i] = {xy[2 * i], xy[2 * i + 1]};
  }
  parking::Parked other{};
  if (peer) {
    other = {true, {peer[0], peer[1]}};
  }
  parking::Pose station{{dock[0], dock[1]}, dock[2]};
  parking::Geometry vehicle{geometry[0], geometry[1], geometry[2], geometry[3]};
  parking::Limits config{limits[0], limits[1], limits[2],      limits[3],
                         limits[4], limits[5], limits[6] != 0, limits[7] != 0};
  bool ok = start ? pilot.capture(corners, station, {{start[0], start[1]}, start[2]}, other, vehicle, config)
                  : pilot.prepare(corners, station, vehicle, other, config);
  if (!ok) {
    return pilot.reason();
  }
  if (capacity < pilot.route().count) {
    return "Route buffer too small";
  }
  target[0] = pilot.target().x;
  target[1] = pilot.target().y;
  target[2] = static_cast<float>(pilot.route().count);
  target[3] = pilot.park_gap();
  target[4] = pilot.reverse_switch();
  target[5] = pilot.reverse_speed();
  target[6] = pilot.moving_edge();
  target[7] = pilot.delivery_only() ? 1.f : 0.f;
  // Keep the transit bit stable. Bit 1 marks a last-resort narrow exchange.
  target[8] = static_cast<float>((pilot.transit_delivery() ? 1 : 0) | (pilot.close_pass() ? 2 : 0));
  for (int i = 0; i < pilot.route().count; ++i) {
    route[2 * i] = pilot.route().points[i].x;
    route[2 * i + 1] = pilot.route().points[i].y;
  }
  return nullptr;
}

extern "C" bool delivery_guidance(
    void* storage,
    float x,
    float y,
    float yaw,
    float wx,
    float wy,
    bool final,
    bool stale,
    float* command
)
{
  auto plan = static_cast<Pilot*>(storage)->guidance({{x, y}, yaw}, {wx, wy}, final, stale);
  command[0] = plan.speed;
  command[1] = plan.turn;
  return plan.settle;
}

extern "C" const char* navigate(
    void* storage,
    int64_t now_us,
    int64_t left,
    int64_t right,
    float gyro,
    bool valid,
    int64_t camera_us,
    const float* pose,
    uint32_t tags,
    float* output
)
{
  auto& pilot = *static_cast<Pilot*>(storage);
  auto target = pilot.step({now_us, left, right, gyro, valid, camera_us, {{pose[0], pose[1]}, pose[2]}, tags});
  output[0] = target.left;
  output[1] = target.right;
  output[2] = pilot.estimate().xy.x;
  output[3] = pilot.estimate().xy.y;
  output[4] = pilot.estimate().yaw;
  output[5] = static_cast<float>(pilot.phase());
  output[6] = pilot.accepted();
  return pilot.reason();
}
