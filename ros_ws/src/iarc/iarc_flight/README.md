# iarc_flight

Trajectories, controllers, and flight modes for IARC Mission 10.

- `trajectories/`: what to fly. A `Trajectory` gives the reference position, velocity, acceleration, and yaw at time `t`. Includes `circle` (changing speed, laps, `reverse`), `figure_eight`, and `min_snap` (minimum-snap polynomial through keyframes, optionally time-optimal).
- `controllers/`: how to track it. A `Controller` turns the vehicle state and a trajectory into the setpoint sent to PX4:
  - `feedforward`: sends the reference as-is and lets PX4 track it.
  - `mpc`: linear double-integrator MPC (CVXPY + Clarabel) with tilt/accel/speed limits, jerk penalty, floor control barrier (`h_min`, disable with `h_min: null`), and drone control barriers (`d_safe`, `max_drones`, right-hand-rule wall rotation, and GPS/age uncertainty margin).
  - `quick_mpc`: fast DAQP linear MPC without barriers or jerk cost (also powers `StopMode`).
- `modes/track_mode.py`: `iarc_flight.TrackMode` flies a trajectory with a controller, both picked by `type` in the mission:

```yaml
circle:
  mode: iarc_flight.TrackMode
  params:
    trajectory: {type: circle, radius: 5, laps: 2}
    controller: {type: mpc}
```

When the trajectory finishes, it logs RMS/max tracking error, max controller step time, and max flown speed.

## Multi-drone avoidance

Drones stay on their planned paths (because vision depends on it). The primary avoidance mechanism is **slowing down along the path** (`PathClock`), with the MPC's drone CBF as a **spatial backup**.

- **Shared state & plans (`/shared/drone_state`)**: Every `TrackMode` node broadcasts its `iarc_interfaces/msg/DroneState` at 10 Hz (position, accuracy, velocity, `armed`, `tracking`, and its 2 s planned trajectory as relative 3D NED offsets) and discovers every other drone automatically (bridged across ROS domains by `zenoh-bridge-ros2dds` on hardware). Outside `TrackMode` (takeoff, landing, stopping, idle, or manual pilot takeover), it publishes `tracking=false` with empty plan arrays so peers fall back to constant-velocity prediction. Disarmed drones count toward pre-flight discovery (`expect_drones`), are ignored as obstacles, and don't trigger `drone_loss` when powered off.
- **Priority (lowest drone ID wins)**: `uav_2` yields to `uav_0` and `uav_1`; `uav_0` stays at full speed when other tracking drones have higher IDs. Any armed drone that is not `tracking` (takeoff, landing, hovering, stopping, `ghost_drone`) cannot yield, so everyone avoids it regardless of ID.
- **Slowing down (`avoid`)**: `TrackMode` keeps a path clock advancing at a rate in `[0, 1]` of real time (`rates`: `1.0, 0.75, 0.5, 0.25, 0.0`, rate-limited by `max_drop`/`max_rise`). Each tick it picks the fastest rate whose reference stays at least `clearance` (+ horizontal GPS/age uncertainty) from every drone it must avoid (`clearance` defaults to `d_safe / cos(rotation_angle) + 0.8`).
- **Backup CBF**: The MPC's drone CBF (`d_safe`, `drone_alpha`, `rotation_angle`) stays dormant while `PathClock` maintains `clearance`, and kicks in (sorted closest threat first) if a drone cannot yield, sits on our path, or if a higher-ID drone intrudes inside `(d_safe + uncertainty) / cos(rotation_angle)`.

```yaml
cross:
  mode: iarc_flight.TrackMode
  params:
    trajectory: {...}
    controller: {type: mpc, d_safe: 1.0, drone_alpha: 4.0}
    avoid: {clearance: 1.8}  # or `avoid: true` for defaults
    expect_drones: 1         # hold at the start until 1 other fresh drone is heard (0 = don't wait)
    stop_on: [drone_loss]    # optional: brake if an armed peer goes silent
  transitions: {complete: land, stop: stop}
```

### Testing avoidance

Closed-loop multi-drone simulation (no ROS or PX4):

```bash
python3 -m pytest ros_ws/src/iarc/iarc_flight/test/test_avoidance.py
```

In SITL, launch with `auto_launch:=false` so all drones wait, then start them together:

```bash
# Two crossing circles
ros2 launch uav uavs_sitl.launch.py world:=iarc num_uavs:=2 mission_package:=iarc_flight \
  mission:=iarc_avoid_circle,iarc_avoid_circle_reverse auto_launch:=false

# Four overlapping figure eights
ros2 launch uav uavs_sitl.launch.py world:=iarc num_uavs:=4 mission_package:=iarc_flight \
  mission:=iarc_avoid_eight,iarc_avoid_eight_reverse,iarc_avoid_eight,iarc_avoid_eight_reverse auto_launch:=false
```

Once every UAV is ready, trigger all of them together:

```bash
for i in 0 1 2 3; do ros2 service call /uav_$i/mode_manager/start_mission std_srvs/srv/Trigger & done; wait
```

To practise avoidance with a single real drone, run `ros2 run iarc_flight ghost_drone` (see `iarc_flight/tools/ghost_drone.py` and `missions/iarc_ghost_cbf_hw.yaml`).

## Stopping

`iarc_flight.StopMode` brakes to `v = 0` as fast as tilt and vertical acceleration limits allow at the height the stop began, using `QuickMPC` (DAQP), and completes once speed stays under `stopped_speed` for `stopped_time`.

To make a `TrackMode` stoppable, list triggers in `stop_on` and map its `stop` transition to a `StopMode`:

```yaml
circle:
  mode: iarc_flight.TrackMode
  params:
    trajectory: {...}
    controller: {type: mpc}
    stop_on: [service, rtk_loss]
  transitions: {complete: land, stop: stop}
stop:
  mode: iarc_flight.StopMode
  transitions: {complete: land}
```

The stoppable `TrackMode` steps `StopPlanner` every update so a brake setpoint is ready immediately when a trigger fires:

- `service`: `ros2 service call /uav_0/mpc_stop std_srvs/srv/Trigger`
- `rtk_loss`: `vehicle_gps_position` reports a fix below RTK fixed, goes silent for `gps_timeout` (default 1 s), or isn't RTK fixed on entry.
- `drone_loss`: an armed peer goes silent, GPS origin is missing, or fewer than `expect_drones` peers are heard within `avoid_wait`.

PX4 SITL only reports a 3D fix, so in sim set `gps_topic: spoof/vehicle_gps_position` and run `gps_spoof` (as `iarc_rtk_stop` does):

```bash
ros2 launch uav uav_sitl.launch.py world:=iarc mission_package:=iarc_flight mission:=iarc_rtk_stop
ros2 run iarc_flight gps_spoof --ros-args -r __ns:=/uav_0    # publishes rtk_fixed
ros2 param set /uav_0/gps_spoof fix rtk_float                # brakes, then lands
```

`fix` is one of `no_fix`, `2d`, `3d`, `dgps`, `rtk_float`, `rtk_fixed`, `extrapolated`, or `off` (silent, so `gps_timeout` fires).

## Run in sim

IARC missions live in `iarc_flight/missions` (`ros2 run pennair_cli pennair mission iarc_flight` lists them).

Start QGroundControl first, then launch in the `iarc` world:

```bash
ros2 launch uav uavs_sitl.launch.py world:=iarc mission_package:=iarc_flight mission:=iarc_circle      # feedforward
ros2 launch uav uavs_sitl.launch.py world:=iarc mission_package:=iarc_flight mission:=iarc_circle_mpc  # MPC
```

For a single UAV use `uav_sitl.launch.py` with the same arguments. `num_uavs:=N` changes the count, and `mission:=m0,m1,...` assigns per-UAV missions. Each UAV's LOCAL frame starts at its own spawn point.
