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
`iarc_flight.SearchMode`, return to the takeoff position, and landing. Use the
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
samples and camera stamps share Gazebo time even during slow rendering. Camera/worker
deadlines still use wall time. Set `use_sim_clock: false` for hardware. With the
default `true`, a missing clock prevents the survey from starting.

### Search and trajectory ownership

`SearchMode` coordinates flight execution and RTK stopping. The other responsibilities
are split into standalone components:

- `planning.py`: `plan_path()` is the replaceable high-level policy. Its current
  boustrophedon derives lane count from the camera footprint. It receives altitude, world origin and the
  current `MineMap`, and returns local-NED `Keyframe` targets. `SearchPlanner`
  owns the remaining queue, deferred replacements and automatic return home.
- `perception.py`: camera/telemetry subscriptions, timestamp matching, image
  freshness, detector execution, and bounded delivery of results to the map.
- `minemap.py`: detection/frame data, cached ground projection, incremental
  map updates, observation association and atomic JSON export.

Keep a new planning algorithm in `planning.py`; it need not import ROS or edit
camera or controller code. `SearchMode.replace_path()` remains the interface
for replacing remaining targets during flight.

`tracking.TrajectoryFollower` handles asynchronous trajectory
generation, controller execution, setpoint publication and tracking metrics.
The original `TrackMode` delegates to the same follower and continues to accept
its existing trajectory/controller configuration. Neither mode needs to nest
another registered mode or change the common mode manager.

The initial survey is a deterministic boustrophedon over the existing
91.44 x 24.384 m field. `planning.py` computes the lane count from altitude and
the downward X500 camera geometry (1.74 rad horizontal FOV, 1280 x 960), reserving
25% of the footprint for overlap and edge/tracking margin. At the default 4 m
altitude this gives four north/south lanes, spaced 6.096 m apart, and mines are
roughly 16 x 9 pixels at nadir. Changing altitude recomputes the number of lanes.
Endpoints are at most 2 m inside the start/finish edges, reduced at lower
altitudes to retain coverage. This assumes a level camera over flat ground;
large attitude changes can still cause gaps. North yaw is fixed on every lane.
The final target returns to the measured takeoff position before landing.
The separate `iarc_boustrophedon_minsnap` mission is unchanged.

Each leg is minimum-snap, starts/ends at rest, and uses the existing time
allocator. Default scan limits are 3 m/s and 1 m/s²; the lower acceleration
reduces camera tilt. After a trajectory ends,
the mode also requires position error <0.3 m and speed <0.2 m/s before advancing.
While a plan is computed the follower streams a hold setpoint. Planning failures,
a 30-second planning timeout, and failure to settle within 10 seconds trigger
the mission's `failed -> land` transition. No calibrated camera frames within
10 seconds after detector initialization also triggers that transition. Losing synchronized imagery or pose after startup also triggers `failed -> land`.
RTK/service stopping retains priority over all perception work.

The default path assumes PX4's local NED origin is at Gazebo world ENU (0, 0, 0).
The field is defined in ENU, then converted to NED: north=world Y, east=world X,
down=-world Z. `world_origin_enu` specifies the world location of the NED origin
for a different spawn. This is a translation between ENU/NED, not a heading
rotation based on the initial vehicle yaw. The camera model and projection
assume the existing `x500_mono_cam_down` mounting geometry. The IARC world
magnetic field matches PX4's WMM lookup at its geographic reference, so
estimated heading and world north agree for projecting repeated observations.

### Replacing the high-level path

Future planning code running in the mode manager's executor can call:

```python
from iarc_flight.trajectories.min_snap import Keyframe

search_mode.replace_path([
    Keyframe(x=30, y=2, z=-3, yaw=0),  # Local NED metres and yaw radians.
    Keyframe(x=60, y=2, z=-3, yaw=0),
])
```

The latest replacement wins. It replaces remaining survey targets only after
the current leg reaches its endpoint and the aircraft has stopped. The mode
then plans from the measured position. Passing `[]` ends the survey at the next
stop and returns home. Return-home is appended automatically. Calls while the
mode is inactive and non-finite/below-ground targets are rejected. Requests
arriving during planning wait for that leg to finish too; this API deliberately
does not brake immediately or splice a trajectory while moving. It is an
internal Python interface, not a new ROS command topic. Explicit TODOs in the
mode reserve inter-drone observation exchange and shared-frame registration.

### Camera, detection and map output

`detection.py` supplies the default `SimMineDetector`, an OpenCV detector for
this simulation's dark, muted-green mines on a solid brighter green plane.
It accepts RGB/BGR and RGBA/BGRA ROS images, including padded rows. HSV colour
and relative brightness/saturation separate mines from ground and its shadows;
connected components provide pixel centres. Tiny speckles, large blobs,
elongated shapes and clipped objects are rejected. Overlapping sweeps provide
another opportunity to see mines rejected at an image edge. Detector confidence
is relative darkness, not a calibrated probability. No simulator truth is read.
This is a simulation testing detector, not a real-world PFM-1 recognizer.
Install its declared `python3-opencv` dependency through rosdep if needed.

`Perception.start()` subscribes to vehicle-relative `camera`, `camera_info`,
PX4 `vehicle_local_position_v1`, and `vehicle_attitude`. In simulation it also
subscribes to `/clock`. With `px4_dds_time_sync: true`, it also subscribes
to PX4 DDS `timesync_status`. `update()` polls detection
and asks the map to fuse a bounded batch; `status` reports `starting`, `waiting`, `ready`,
`stale`, `failed`, or `stopped`. `stop()` releases subscriptions and terminates
the detector process. The supervisor decides when a health problem ends flight.

Images are matched to bracketing position/attitude samples at their exposure
stamp. Position is interpolated linearly and attitude uses shortest-arc SLERP;
there is no extrapolation or latest-pose fallback. Pose history is bounded to
2 seconds and 512 samples per stream, with a maximum interpolation gap of 0.2 s.
The default SITL launch sets `UXRCE_DDS_SYNCT=0`; perception therefore uses
PX4 `timestamp_sample` directly in simulation time. This avoids jumps caused
by continuously estimating an offset between slow simulation time and agent
wall time. Launches that keep DDS timestamp synchronization enabled must use
`px4_dds_time_sync: true` in the search params. For that configuration, perception
adds the DDS `estimated_offset` back to `timestamp_sample`, requires fresh
time-sync data, and clears history on large offset changes. The launch honours
an explicit `PX4_PARAM_UXRCE_DDS_SYNCT` environment override.
On hardware (`use_sim_clock: false`), image stamps, ROS time and DDS-adjusted
PX4 stamps must share the companion's epoch. Configure/synchronize the camera
clock accordingly. Receipt time is never substituted for an unknown sample time.

A single killable worker process owns the detector, with one in-flight image
and one latest waiting image. Worker process imports and detector construction
have a separate `detector_startup_timeout` (30 wall seconds). A readiness signal
prevents frames from being queued until initialization finishes. The aircraft
holds position through initialization and until the first successful detector
result; queuing a frame alone does not make perception ready. Camera startup
gets its own 10-second window after worker initialization.

Intermediate images are dropped, results are capped at 256 detections, and a
frame taking over `detector_timeout` (5 wall seconds, including IPC) is terminated
and reported as failed. Detector initialization failures, exceptions and process
exits are also reported. Stopping never waits indefinitely for detector work. Supply a module-level,
spawn-picklable detector factory to `Perception(..., detector_factory=...)`;
the model is initialized inside its worker process. Implement
`detect(image, context)` to return `minemap.PixelDetection(u, v, confidence)`
objects, and define `name` and `available=True` on the factory/class.

`camera_timeout` (10 wall seconds) bounds startup and the age of the last usable
synchronized frame. `pose_timeout` (2 wall seconds) detects stopped pose streams.
These are wall-time liveness checks even when Gazebo runs slowly; adjust them
for intentionally slow/paused simulations. A PX4 position-frame reset is a
failure because existing mine positions can no longer be merged safely.

`MineMap.start_frame()` prepares camera intrinsics, body rotation and camera
position once per detected frame. `MineMap.update()` projects and associates
at most 32 detections per call with a 2 ms soft time budget. It finishes the
current result before another detection is submitted. Projection uses the
flat local-NED ground plane, including the downward camera's 0.1 m upward body
offset. Invalid pixels/scores and rays pointing away from the ground are rejected.
Use rectified images: nonzero distortion coefficients are rejected until a
rectification stage is supplied. Arbitrary mounting rotations and uneven terrain
remain unsupported. Pixel centres are assumed to lie on the ground plane.

The in-memory map associates each observation with the nearest estimate within
0.1 m by horizontal distance. Repeated observations update arithmetic mean
position/confidence, observation count, and first/last image timestamps.
Confidence is a detector score average, not a calibrated probability. This
simple association is a starting point rather than a complete tracking system.
A TODO in `MineMap` reserves tentative/confirmed mines and uncertainty-aware
association; those changes are deliberately deferred.

On mode exit (completion, failure, or manager shutdown), an atomic JSON snapshot
is saved to `/tmp/iarc/<vehicle_name>/mine_map.json`. Set `output_path` in the
search mission params to override it. Each run replaces that file. Export errors
are logged and do not interrupt landing. The JSON contains:

- `frame: local_ned`, vehicle name and `world_origin_enu`.
- `detector`, `detection_available`, received/processed/dropped frame, truncated-result and error counts.
- `search_complete`, exit reason and completed leg count (normally 9).
- `mines`: IDs, NED positions, confidence, observation count, and first/last timestamps.

`search_complete` means the planned flight and return finished, not that mine
detection was available. A frame still being processed at exit may be omitted;
the detector is terminated and unfinished map fusion is discarded during landing.
Settings for speed/acceleration, controller, projection mount/ground plane,
association radius, output, camera topics and timeouts are `SearchParams` fields.

Four lanes reduce sweep distance and turn count compared with the previous
seven-lane survey. Flight duration also includes rest-to-rest acceleration,
planning, settling and return home; the configured speed is a peak limit.
Run the detector and geometry regression checks with:

```bash
python3 -m pytest src/iarc/iarc_flight/test/test_detection.py src/iarc/iarc_flight/test/test_planning.py
```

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
