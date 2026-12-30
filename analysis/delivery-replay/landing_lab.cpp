// Minimal browser adapter. The native pilot owns the geometry and every route decision.
#include "parking.hpp"

namespace
{
// Keep the browser-only rendering buffer off the rover. A valid arc is
// bounded by the same iteration and waypoint limits as the route checker.
constexpr int ARC = 96;
float data[ARC + 2 * parking::Route::MAX * parking::BACKING_STEPS];
}  // namespace

extern "C" float* work()
{
  // The page can locate the first blocked point even when no route
  // was returned. Keep the shortest reverse and its margin in sync.
  data[50] = parking::FINAL_REVERSE_X;
  data[51] = parking::RESERVE;
  data[52] = parking::RADIUS;
  data[53] = parking::PEER_DISTANCE;
  data[56] = parking::CLOSE_TRANSIT;
  data[59] = parking::MIN_BODY_GAP;
  data[60] = parking::NEAR_PEER;
  return data;
}

extern "C" const char* run(int capture, int has_peer)
{
  using namespace parking;
  Point corners[4];
  for (int i = 0; i < 4; ++i) {
    corners[i] = {data[2 * i], data[2 * i + 1]};
  }
  Pose dock{{-0.28f, 0}, 0};
  Pose start{{data[8], data[9]}, data[10]};
  Parked peer{has_peer != 0, {data[11], data[12]}};
  Pilot pilot;
  Limits limits;
  limits.track_wing = true;
  limits.compact_delivery = true;
  bool valid =
      capture ? pilot.capture(corners, dock, start, peer, {}, limits) : pilot.prepare(corners, dock, {}, peer, limits);
  if (!valid) {
    return pilot.reason();
  }
  data[54] = pilot.tight_clearance() ? 1.f : 0.f;
  data[55] = pilot.moving_edge();
  data[57] = pilot.delivery_only() ? 1.f : 0.f;
  data[58] = pilot.transit_delivery() ? 1.f : 0.f;
  data[61] = pilot.close_pass() ? 1.f : 0.f;
  data[16] = pilot.target().x;
  data[17] = pilot.target().y;
  data[18] = static_cast<float>(pilot.route().count);
  data[19] = pilot.park_gap();
  data[14] = pilot.reverse_end().x;
  data[15] = pilot.reverse_end().y;
  static_assert(20 + Route::MAX * 2 <= 48);
  data[49] = static_cast<float>(pilot.park_choice());
  Point from = pilot.reverse_end();
  int n = 0;
  for (int i = 0; i < pilot.route().count; ++i) {
    data[20 + i * 2] = pilot.route().points[i].x;
    data[21 + i * 2] = pilot.route().points[i].y;
    if (!capture && data[13] != 0) {
      Point to = pilot.route().points[i];
      for (int step = 0; step < BACKING_STEPS; ++step) {
        Point next;
        bool curve = pilot.backing_sample(from, to, next);
        from = curve ? next : to;
        data[ARC + 2 * n] = from.x;
        data[ARC + 2 * n + 1] = from.y;
        ++n;
        if (!curve) {
          break;
        }
      }
    }
  }
  data[48] = static_cast<float>(n);
  return nullptr;
}

#ifdef LANDING_PROBE
// Linux-only cross-check. Feed geometry and host decisions from
// landing_check.py --probe-input. The syscall markers match arm_counter.c
// and leave input parsing, formatting and printing out of the count.
#include <unistd.h>

#include <iostream>

int main()
{
  int id = 0;
  int rows = 0;
  while (std::cin >> id) {
    for (int i = 0; i <= 10; ++i) {
      if (!(std::cin >> data[i])) {
        return 2;
      }
    }
    data[11] = data[8];
    data[12] = data[9];
    for (int mode = 0; mode < 3; ++mode) {
      int expected = 0;
      if (!(std::cin >> expected)) {
        return 2;
      }
      getuid();
      geteuid();
      bool planned = !run(mode == 1, mode == 2);
      if (mode == 2 && planned) {
        // A can have a valid stop when B is blocked. The exchange
        // column counts both legs with A parked exactly on target.
        data[11] = data[16];
        data[12] = data[17];
        planned = !run(1, 1);
      }
      getgid();
      if (planned != (expected != 0)) {
        std::cerr << "Plan mismatch at landing " << id << ", mode " << mode << '\n';
        return 1;
      }
      std::cout << id << ',' << mode << ',' << (planned ? "ok" : "hold") << '\n';
    }
    ++rows;
  }
  return rows && std::cin.eof() ? 0 : 2;
}
#endif
