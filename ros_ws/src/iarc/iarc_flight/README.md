# iarc_flight

Trajectories, controllers and flight modes for IARC Mission 10.

- `trajectories/`: what to fly. A `Trajectory` gives the reference position, velocity, acceleration and yaw at time `t`. Has `Circle` (changing speed, laps).
- `controllers/`: how to track it. A `Controller` turns the vehicle state and a trajectory into the setpoint sent to PX4. Has `feedforward` (send the reference, PX4 tracks it) and `mpc` (linear MPC with acceleration and speed limits, needs `cvxpy`).
- `modes/track_mode.py`: `iarc_flight.TrackMode` flies a trajectory with a controller, both picked by `type` in the mission:

```yaml
circle:
  mode: iarc_flight.TrackMode
  params:
    trajectory: {type: circle, radius: 5, laps: 2}
    controller: {type: mpc}
```

Tracking and stopping publish the controller's position, velocity, acceleration
and yaw directly to PX4.

When the trajectory is done it logs the position error and controller step time.

## Stopping

`iarc_flight.StopMode` brakes to v = 0 as fast as the tilt and vertical accel limits allow, at the height the stop began. Each update it solves a stop MPC and completes once speed stays under `stopped_speed` for `stopped_time`.

To make a `TrackMode` stoppable, list what can stop it in `stop_on` and map its `stop` transition to a `StopMode`. An unmapped `stop` crashes the mode manager on the first trigger:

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

The stoppable `TrackMode` solves the stop MPC alongside tracking every update. When a trigger fires, that stop setpoint is sent at once from the callback and the mode returns `stop`; `StopMode` keeps braking with the same solver. It never resumes tracking.

`TrackMode` retains the shared `tracking.TrajectoryFollower` for normal planning
and tracking. Stop handling takes priority over follower updates, including while
a trajectory is being planned; pending planning is discarded when stopping.
The stop settings belong to `modes.track_mode.TrackParams`, which extends the
shared follower parameters. `SearchMode` also accepts `stop_on`, `gps_topic`, and
`gps_timeout`, using the same trigger, RTK monitor, and braking solver.
A stoppable track requires a `StopMode` in the mission to configure its braking solver.

- `service`: `ros2 service call /uav_0/mpc_stop std_srvs/srv/Trigger`
- `rtk_loss`: `vehicle_gps_position` reports a fix below RTK fixed, nothing for `gps_timeout` (default 1 s), or no RTK fix when the mode starts.

`iarc_search` enables manual service stopping and transitions
`search -> stop -> land`. Normal simulation surveys need no GPS spoof node:

```bash
ros2 launch uav uav_sitl.launch.py airframe:=mono_cam_down world:=iarc \
  mission_package:=iarc_flight mission:=iarc_search
```

To stop the survey, brake, and land:

```bash
ros2 service call /uav_0/mpc_stop std_srvs/srv/Trigger '{}'
```

The partial mine map records the stop reason and `search_complete: false`.

To explicitly test RTK loss during a search, set `stop_on: [service, rtk_loss]`
and `gps_topic: spoof/vehicle_gps_position` in the search mission params,
rebuild `iarc_flight`, and start the spoof **before launching the mission**:

```bash
ros2 run iarc_flight gps_spoof --ros-args -r __ns:=/uav_0
```

Then use `ros2 param set /uav_0/gps_spoof fix rtk_float` to drop the fix,
or `ros2 param set /uav_0/gps_spoof fix off` to stop publishing. Missing GPS
or a non-RTK fix on search entry stops immediately; it does not wait for a fix.
Restart the mission and restore `rtk_fixed` for another RTK-stop test.
For hardware requiring RTK stopping, enable `rtk_loss` and omit `gps_topic`
so the monitor watches PX4 GPS. The spoof only tests supervisor fix monitoring;
it does not change PX4's navigation estimate.
`iarc_boustrophedon_minsnap` retains its existing MPC/path configuration.

PX4 SITL only reports a 3D fix, so in sim set `gps_topic: spoof/vehicle_gps_position` and run `gps_spoof`, as `iarc_rtk_stop` does (it also stops on the service):

```bash
ros2 launch uav uav_sitl.launch.py world:=iarc mission_package:=iarc_flight mission:=iarc_rtk_stop
ros2 run iarc_flight gps_spoof --ros-args -r __ns:=/uav_0    # publishes rtk_fixed
ros2 param set /uav_0/gps_spoof fix rtk_float                # brakes, then lands
```

`fix` is one of `no_fix`, `2d`, `3d`, `dgps`, `rtk_float`, `rtk_fixed`, `extrapolated`, or `off` (silent, so `gps_timeout` fires).

## Run in sim

IARC missions live in `iarc_flight/missions` (`ros2 run pennair_cli pennair mission iarc_flight` lists them).

Start QGroundControl first, then four UAVs flying the circle in the `iarc` world:

```bash
ros2 launch uav uavs_sitl.launch.py world:=iarc mission_package:=iarc_flight mission:=iarc_circle      # feedforward
ros2 launch uav uavs_sitl.launch.py world:=iarc mission_package:=iarc_flight mission:=iarc_circle_mpc  # MPC
```

For a single UAV use `uav_sitl.launch.py` with the same arguments, e.g.:

```bash
ros2 launch uav uav_sitl.launch.py world:=iarc mission_package:=iarc_flight mission:=iarc_circle_mpc
```

`num_uavs:=N` changes the number of UAVs. To give each UAV its own mission, pass a comma-separated list in uav order, e.g. `mission:=iarc_circle_mpc,iarc_circle,iarc_circle,iarc_circle`. Each UAV's LOCAL frame starts at its own spawn point.

## Generated IARC minefield

`world:=iarc` now automatically starts `sim`'s `iarc_world_node` through the
existing simulation launch. See [the minefield documentation](../../common/sim/README.md#iarc-mission-10-minefield)
for dimensions, placement settings, rebuilding, and the current simulation scope.

## Single-drone search mission

The `iarc_search` mission performs takeoff, a full-field survey with
`iarc_flight.SearchMode`, stopping at the final survey waypoint, and landing. Use the
existing downward-camera X500, from `ros_ws` inside the ROS environment:

```bash
colcon build --packages-select uav iarc_flight
source install/setup.bash
ros2 launch uav uav_sitl.launch.py airframe:=mono_cam_down world:=iarc \
  mission_package:=iarc_flight mission:=iarc_search
```

Start QGroundControl before launching, as with the other missions. Add
`headless:=true` for a server-only Gazebo run. The PennAiR 5-inch model and the
common vision package are not changed by this implementation.
Headless rendering defaults to software; set `LIBGL_ALWAYS_SOFTWARE=0` explicitly
to use a GPU with working headless/EGL support. Trajectory progress and waypoint
settling use Gazebo's bridged `/clock`, so slow rendering does not advance the
target ahead of the simulated aircraft. The SITL launch disables
DDS timestamp synchronization (`UXRCE_DDS_SYNCT=0`) so PX4 exposure-pose
samples and camera stamps share Gazebo time even during slow rendering. Camera
deadlines still use wall time. Set `use_sim_clock: false` for hardware. With the
default `true`, a missing clock prevents the survey from starting.

### Prototype search pipeline (placeholders to expand)

`SearchMode` owns the Gazebo `/clock` subscription and uses its elapsed time for
trajectory progress. On hardware set `use_sim_clock: false`. Camera/pose health
checks use wall time. Search surveys the field, stops at its final waypoint,
and lands there. Failures use the `stop` transition and MPC braking.
A `StopMode` must be configured in the mission.

`perception.py` is deliberately a **placeholder**: retain the latest image and
calibration, select the nearest timestamped position and attitude within
`pose_max_gap`, run a detector, and add the results to the map. The default
`SimMineDetector` recognizes dark green simulation objects using colour/contrast;
it is not a real-world mine recognizer. Detection is synchronous in the update
loop: keep it lightweight. Search checks health and publishes flight control before
processing an image, so detection and mapping do not delay that command. A heavy
or blocking model needs asynchronous execution.
TODOs identify detector replacement and exposure-time pose interpolation.

`minemap.py` is deliberately a **placeholder**: project pixel centres through a
rectified pinhole camera onto a flat ground plane, merge the nearest observation
within `association_radius`, and average position/confidence. Expand it with
calibrated mounting rotations, terrain, uncertainty and confirmed tracks.
The current mounting assumes the downward X500 camera. Set `camera_offset_frd`
and `ground_z` for its translation and flat ground height. Nonzero distortion is
rejected; supply rectified images and corresponding `CameraInfo`.

Perception subscribes to vehicle-relative `camera`, `camera_info`, PX4 local
position and attitude. It does not own or generate a clock. Images and pose sample
timestamps must share a clock; in the default SITL launch DDS timestamp shifting
is disabled. With it enabled in SITL, use `px4_dds_time_sync: true`. On hardware,
ROS, camera exposure stamps and DDS-adjusted telemetry must share the companion's
clock. Approximate pose matching can produce mapping errors during motion.

`planning.py` still defines the simulation field and camera footprint. Adapt
those assumptions for a different camera, field or hardware. The nominal survey
has four lanes and ends at the final lane endpoint. Like `iarc_boustrophedon_minsnap`,
it uses evenly spaced waypoints along each lane (at most 5 m apart, 79 total by default),
turns yaw toward the next lane, and uses `move` limits for
cross-lane transitions and `scan` limits along lanes. Search configures the
route and starts its asynchronous minimum-snap solve in `on_enter()`, using the
measured entry position. `planning_timeout` counts monotonic wall time from solver
submission, including camera and clock startup waits. The trajectory passes through the entire route, with no forced stops at
intermediate waypoints. Search checks position and speed only at the final survey
waypoint before completing. The route is fixed for the duration of the search.
`time_optimal: true` (the default) selects durations using the configured scan
speed and acceleration limits. If false, the planner must supply `T` for each waypoint.

On exit the map is saved to `/tmp/iarc/<vehicle_name>/mine_map.json` (override
with `output_path`). JSON includes detector/frame counts, completion/reason, planned waypoint count,
world origin, and mine IDs, local-NED positions, confidence and observation counts.
Export is a simple JSON write. Ground truth is never fed into detection or mapping.

### Compare a survey map with simulator truth

The offline comparison tool queries Gazebo's read-only scene service for actual
mine model positions. It sends no flight commands and does not restart the sim.
Capture truth before closing that run's Gazebo world, then compare it with the
mine map exported when search exits. Use files from the same run; the survey
map path is overwritten by each mission.

From `ros_ws` in a sourced ROS terminal (no rebuild needed for direct execution):

```bash
compare_tool=src/iarc/iarc_flight/iarc_flight/tools/mine_map_compare.py
python3 "$compare_tool" capture --output /tmp/iarc/ground_truth.json
python3 "$compare_tool" compare /tmp/iarc/uav_0/mine_map.json \
  /tmp/iarc/ground_truth.json --radius 0.2 --output-dir /tmp/iarc/comparison
```

After rebuilding `iarc_flight`, `ros2 run iarc_flight mine_map_compare` provides
the same subcommands. Comparison writes `comparison.png`, `comparison.json`,
and copies of both input maps into the output directory. The overlay uses
world ENU; detected local-NED positions are converted using `world_origin_enu`.
No fitted alignment is applied. Matching maximizes one-to-one pairs within the
chosen horizontal radius, then minimizes their distance. Extra estimates
include duplicates and estimates outside the radius. The report includes
precision, recall, F1, missed mines, extra estimates, and errors for matched
pairs only. A partial survey is labeled using its `search_complete` metadata.
Ground truth remains isolated from flight and perception.
