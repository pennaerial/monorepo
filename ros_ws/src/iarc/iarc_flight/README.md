# iarc_flight

Trajectories, controllers, and flight modes for IARC Mission 10.

- `trajectories/`: what to fly. A `Trajectory` gives the reference position, velocity, acceleration, and yaw at time `t`. Includes `circle` (changing speed, laps) and `min_snap` (minimum-snap polynomial through keyframes, optionally time-optimal).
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

Every `TrackMode` node shares this drone's `iarc_interfaces/msg/DroneState` at 10 Hz on `/shared/drone_state` and automatically discovers every other drone on the same topic (bridged across ROS domains by `zenoh-bridge-ros2dds` on hardware). Disarmed drones count toward pre-flight discovery, are ignored as flight obstacles, and don't trigger `drone_loss` when powered off.

To enable avoidance in a `TrackMode`, use `controller: {type: mpc}` (with `max_drones > 0`) and set `avoid: true`:

```yaml
cross:
  mode: iarc_flight.TrackMode
  params:
    trajectory: {...}
    controller: {type: mpc, d_safe: 1.5}
    avoid: true
    expect_drones: 1        # hold at the start until 1 other fresh drone is heard (0 = don't wait)
    stop_on: [drone_loss]   # optional: brake if an armed peer goes silent
  transitions: {complete: land, stop: stop}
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
