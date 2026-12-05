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

`iarc_search` enables both stop sources and transitions `search -> stop -> land`.
Start the existing GPS spoof node **before launching the mission** for SITL:

```bash
ros2 run iarc_flight gps_spoof --ros-args -r __ns:=/uav_0
```

In another sourced terminal, launch the search with its downward camera:

```bash
ros2 launch uav uav_sitl.launch.py airframe:=mono_cam_down world:=iarc \
  mission_package:=iarc_flight mission:=iarc_search
```

Once moving, test an RTK drop with `ros2 param set /uav_0/gps_spoof fix rtk_float`,
or GPS silence with `ros2 param set /uav_0/gps_spoof fix off`. To force the same
braking path without changing GPS, use the existing service:

```bash
ros2 service call /uav_0/mpc_stop std_srvs/srv/Trigger '{}'
```

The drone brakes, then lands; it does not resume the survey when RTK returns.
The partial mine map records the stop reason and `search_complete: false`.
Restart the mission and restore the spoof to `rtk_fixed` for another test.
For hardware, remove `gps_topic` from the mission so the monitor watches PX4 GPS.
The spoof only tests the supervisor's fix monitoring; it does not change PX4's
navigation estimate. `iarc_boustrophedon_minsnap` retains its existing MPC/path
configuration without RTK-stop settings.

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
colcon build --packages-select iarc_flight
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
target ahead of the simulated aircraft. DDS time synchronization adjusts PX4
timestamps, so those are not used to advance the trajectory. Camera/worker
deadlines still use wall time. Set `use_sim_clock: false` for hardware. With the
default `true`, a missing clock prevents the survey from starting.

### Search and trajectory ownership

`SearchMode` coordinates flight execution and RTK stopping. The other responsibilities
are split into standalone components:

- `planning.py`: `plan_path()` is the replaceable high-level policy. Its current
  boustrophedon is a placeholder. It receives altitude, world origin and the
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

The initial survey is a deterministic boustrophedon with seven equally spaced
north/south lanes over the existing 91.44 x 24.384 m field. Lane endpoints are
2 m inside the start and finish edges. At 3 m altitude, the X500 camera's nominal
footprints overlap across the full rectangle. This is a geometric coverage
check for a level camera, not a guarantee of recognition or coverage during
arbitrary attitude changes. The aircraft keeps north yaw, travelling backwards
on alternating lanes. The final target returns to its measured takeoff XY and
height before handing control to `LandingMode`.

Each leg is minimum-snap, starts/ends at rest, and uses the existing time
allocator. Default scan limits are 2 m/s and 1.5 m/s². After a trajectory ends,
the mode also requires position error <0.3 m and speed <0.2 m/s before advancing.
While a plan is computed the follower streams a hold setpoint. Planning failures,
a 30-second planning timeout, and failure to settle within 10 seconds trigger
the mission's `failed -> land` transition. No calibrated camera frames within
10 seconds of mode entry also triggers that transition. Losing synchronized imagery or pose after startup also triggers `failed -> land`.
RTK/service stopping retains priority over all perception work.

The default path assumes PX4's local NED origin is at Gazebo world ENU (0, 0, 0).
The field is defined in ENU, then converted to NED: north=world Y, east=world X,
down=-world Z. `world_origin_enu` specifies the world location of the NED origin
for a different spawn. This is a translation between ENU/NED, not a heading
rotation based on the initial vehicle yaw. The camera model and projection
assume the existing `x500_mono_cam_down` mounting geometry.

### Replacing the high-level path

Future planning code running in the mode manager's executor can call:

```python
from iarc_flight.trajectories.min_snap import Keyframe

search_mode.replace_path(
    [
        Keyframe(x=30, y=2, z=-3, yaw=0),  # Local NED metres and yaw radians.
        Keyframe(x=60, y=2, z=-3, yaw=0),
    ]
)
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

### PruneSweep planner

`planner: prunesweep` in the search params replaces the fixed lanes with PruneSweep,
ported from PennAiR's BetterThanBous grid simulator (`iarc_flight/prunesweep/`, no ROS).
`iarc_search_prunesweep` is `iarc_search` with it turned on:

```bash
ros2 launch uav uav_sitl.launch.py airframe:=mono_cam_down world:=iarc \
  mission_package:=iarc_flight mission:=iarc_search_prunesweep
```

The field is a 40 x 150 grid of 2 ft cells (row 0 is the far edge; the walker starts at the
bottom-centre cell). The planner proves the widest walkable path, as clearance in cells:

- The optimistic map counts unread cells as free (an upper bound on the width); the
  pessimistic map counts cells without a clean reading as mines (a lower bound). When they
  meet, the answer is proven and the drone flies home.
- Only unread cells within U - 1 of the start's region at the optimistic width U can affect
  a crossing at U. The solver reuses this region to select which lane segments to scan.
- At each stop the solver gives the next lane run: a `move` leg to its entry at
  `transit_speed`, then a `scan` leg along the lane at `scan_speed`.

Coverage (`survey_grid.py`) counts every grid cell lying wholly inside a detected
frame's ground footprint, shrunk by `coverage_inset` (0.3 m) for position error, once per
leg. Lanes are spaced from the camera footprint at the survey altitude (11 cells across,
7 along at 3 m). `MineMap` shares one frame projector between coverage and detections
and converts mine estimates to grid cells. With the path on cell centres, avoiding
a mine's cell keeps the path at least 1 ft from it, as the rules require.

`deadline` (seconds of search) ends the survey early with the best unproven answer. The
exported map adds `planner`, `survey_end` (`proven`, `deadline`, `no work left` or
`replaced`), `answer` (`clearance_cells`, `proven`, the path as cells and local NED), and
coverage counts. **With the placeholder detector every frame reads as clean, so a "proven"
answer only exercises the flight loop until a real detector exists**
(`detection_available: false`).

`test/test_prunesweep.py` replays BetterThanBous traces (fixtures from commit 90d93b3)
and requires the same decision on every call. `test/test_prunesweep_planning.py` flies
the planner closed-loop with a level camera and a perfect detector. Single drone only
for now; the solver already handles several drones (lane groups and row claims).

### Camera, detection and map output

There is currently no PFM-1 detector in `pennair_vision`: it contains AprilTag
detection, example processing and image republishing. `PlaceholderDetector`
therefore accepts real camera frames and returns no detections. It does not
read simulator mine positions. **The saved map will be empty until an actual
detector is supplied; an empty map does not mean the field is mine-free.**

`Perception.start()` subscribes to vehicle-relative `camera`, `camera_info`,
PX4 `vehicle_local_position_v1`, and `vehicle_attitude`. In simulation it also
subscribes to `/clock` and PX4 DDS `timesync_status`. `update()` polls detection
and asks the map to fuse a bounded batch; `status` reports `waiting`, `ready`,
`stale`, `failed`, or `stopped`. `stop()` releases subscriptions and terminates
the detector process. The supervisor decides when a health problem ends flight.

Images are matched to bracketing position/attitude samples at their exposure
stamp. Position is interpolated linearly and attitude uses shortest-arc SLERP;
there is no extrapolation or latest-pose fallback. Pose history is bounded to
2 seconds and 512 samples per stream, with a maximum interpolation gap of 0.2 s.
PX4 DDS translates both `timestamp` and `timestamp_sample` to agent time. In
Gazebo, perception adds the DDS `estimated_offset` back to `timestamp_sample`
to recover simulation time. It requires fresh DDS time-sync data and rejects
samples inconsistent with `/clock`; large offset changes clear pose history.
On hardware (`use_sim_clock: false`), image stamps, ROS time and DDS-adjusted
PX4 stamps must share the companion's epoch. Configure/synchronize the camera
clock accordingly. Receipt time is never substituted for an unknown sample time.

A single killable worker process owns the detector, with one in-flight image
and one latest waiting image. Intermediate images are dropped, results are
capped at 256 detections, and a detector taking over 5 wall seconds is terminated
and reported as failed. Detector exceptions/process exits are also reported.
Stopping never waits indefinitely for detector work. Supply a module-level,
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
- `search_complete`, exit reason and completed leg count (normally 15).
- `mines`: IDs, NED positions, confidence, observation count, and first/last timestamps.

`search_complete` means the planned flight and return finished, not that mine
detection was available. A frame still being processed at exit may be omitted;
the detector is terminated and unfinished map fusion is discarded during landing.
Settings for speed/acceleration, controller, projection mount/ground plane,
association radius, output, camera topics and timeouts are `SearchParams` fields.

At the default 2 m/s peak speed, seven full-length rest-to-rest sweeps plus the
return can exceed the competition's ten-minute limit. This mission exercises
single-drone coverage; faster cruise profiles and sharing the field among four
drones are future optimizations.
