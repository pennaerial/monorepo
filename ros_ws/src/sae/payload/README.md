# Payload delivery, capture and camera simulation

The rover camera can see eight AprilTags around the nose-up V3.2 aircraft. Each view shows a different subset. The [parking controller](#parking-controller) uses those tags, aircraft RTK and attitude, the DLZ survey and rover odometry to park one rover and bring another back to the spar. The complete exchange runs in simulation. Physical drive and winch integration remain open.

![Oblique view of the wrapped aircraft from the rover camera](../../../../records/assets/wrapped-angle.png)

See the [numbered mounting layout](../../../../records/payload-modifications.md#aircraft-scene). If you have an older local model, rerun the STEP importer below before launching Gazebo. The black squares are baked into the meshes.

## Try it without CAD or Gazebo

From the repository root, run these checks with [uv](https://docs.astral.sh/uv/).

```bash
uv run --no-project --with opencv-python-headless ci/test_payload_detection.py
uv run --no-project --with pyyaml ci/test_payload_scene.py
uv run --no-project --with opencv-python-headless --with pyyaml ci/test_payload_delivery.py
for test in parking capture interlock; do
  uv run --no-project --with opencv-python-headless --with pyyaml "ci/test_payload_${test}.py"
done
```

The first check decodes the [saved camera views](../../../../records/payload-behavior-map.md). The second compares the Gazebo models with the ROS maps. It skips one mesh check until you generate the aircraft locally.
The third checks delivery coordinates and saving with recorded frames and synthetic telemetry. The remaining tests compile the same C++17 pilot used by Gazebo with g++ and exercise motion, records and interlocks.

## Choose a world

| ROS launch argument | What you get | Setup |
|---|---|---|
| `world:=payload_apriltags` (default) | A ring of flat targets for testing the camera | Ready to use in the configured simulation environment |
| `world:=payload_aircraft` | A stationary aircraft with tags on the curved wrap, rear spar and outer fins | Generate the meshes once, as described below |

## Local aircraft mesh

Get the V3.2 `Wrapped airframe.step` export from the Advanced Class team. The original CAD and generated meshes stay outside Git. Replace the example path with your export's location and run from the repository root.

```bash
uv run --no-project gz-models/models/advanced_aircraft/wrap_tags.py "/path/to/Wrapped airframe.step"
uv run --no-project --with pyyaml ci/test_payload_scene.py
```

The importer verifies the STEP file, generates the frame, film and tag meshes, then updates the tag poses in the model and ROS map. All four scene tests should now pass. If the importer rejects the export, check that you have the wrapped V3.2 file. A different export requires checking the part order, surface clearance and [tag locations](../../../../records/payload-modifications.md) before updating the expected digest.

## Gazebo only

With Gazebo Harmonic installed, run the following from the checkout root in Bash. The world contains the aircraft. The second command block spawns the rover independently of ROS and firmware.

```bash
export GZ_SIM_RESOURCE_PATH="$PWD/gz-models/models:$PWD/gz-models/worlds${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export GZ_SIM_SERVER_CONFIG_PATH="$PWD/gz-models/server.config"
gz sim -r gz-models/worlds/payload_aircraft.sdf
```

In a second terminal at the checkout root, run

```bash
gz service -s /world/payload_aircraft/create --reqtype gz.msgs.EntityFactory \
  --reptype gz.msgs.Boolean --timeout 5000 \
  --req "sdf_filename: \"$PWD/gz-models/models/payload_pwm/model.urdf\", name: \"payload_0\", pose: {position: {z: 0.1}}"
```

The spawn service should return `data: true`. Open **Image Display** in Gazebo and select `/world/payload_aircraft/model/payload_0/link/camera_link/sensor/camera/image`. Compare the view with the [front camera frame](../../../../records/assets/wrapped-front.png). The center tag sits on the rear spar.

## Camera localization with firmware

The following launch path still needs an end-to-end test. The localizer uses known tag positions to estimate the rover's position. The approach planner needs a separate estimate of the aircraft's position on `/drone_pose`.

Stop any standalone simulation first. In the configured Penn AiR ROS 2 environment with ESP-IDF, the ROS dependencies and Micro XRCE-DDS Agent installed, run from the checkout root

```bash
source dev_env.sh
(cd payload_controller && direnv exec . make linux)
(cd ros_ws && colcon build --packages-up-to payload pennair_vision)
source ros_ws/install/setup.bash
ros2 launch payload payload_camera_sitl.launch.py world:=payload_aircraft
```

The launch starts Gazebo, spawns the rover, starts the firmware and selects the aircraft tag map. In a second ROS terminal, check `ros2 topic echo /cv/result` for detections, then `ros2 topic echo /camera_position` for the estimated position. Compare the estimate with the rover's Gazebo pose before using it to steer.

## Delivery coordinates

For autonomous delivery see [parking controller](#parking-controller). The following recorder can also run independently.

For a worked example, see the [corner parking replay](../../../../analysis/delivery-replay/README.md). It includes a camera view, the rover path and a CSV of accepted and rejected fixes.

Keep the aircraft stationary and the camera facing the payload side of the rear spar as the rover backs away. The recorder needs at least two reliable tags in one frame, including one of 20, 21 or 22. Either outward fin tag can supply a second measurement at an angle. The aircraft supplies the global position and attitude. A single visible tag or a gap in detections interrupts the save window. The recorder sends no drive or winch commands.

### Calibration

Measure these on the assembled aircraft before using the recorder.

* `antenna_to_tag21_frd_m` is the vector from the RTK antenna phase center to the center of tag 21, in aircraft forward, right, down axes (FRD) in metres.
* `map_to_frd_xyzw` is a unit quaternion rotating vectors from the landed model axes into PX4 body FRD. In the model +X points through the front toward the back, +Y toward fin 26 and +Z toward the nose. Verify the body axes against the flight controller setup. Absolute accuracy depends on the heading estimate.
* Check the rover's `camera_offset_m` from base to lens in forward, left, up axes and `base_height_m` above the ground. Defaults match the simulated rover. Measure `camera_yaw_rad` toward the left, `camera_pitch_rad` nose up and `camera_roll_rad` with image right down, starting from a horizontal forward lens. Calibrate intrinsics and distortion at the selected resolution. Check the tag positions, sizes and wrap deformation against the map.

Use the [offline mount fit](../../../../analysis/delivery-replay/README.md#check-the-camera-mount-from-photos) to estimate and cross-check the camera transform with measured poses. Keep images at both docking and parking distances out of the fit for validation.

Use the [drivetrain measurements](../../../../analysis/delivery-replay/README.md#measure-the-drivetrain) to check `wheel_radius_m`, `track_m`, `axle_ahead_m` and `ticks_per_turn` on each loaded rover. The effective track width describes the measured turning response. Confirm encoder resolution separately on both sides, including the motor controller's speed conversion.

### Run one delivery

Use a ROS environment built with `payload` and matching `px4_msgs`. The camera scene alone does not supply aircraft telemetry. Provide `/fmu/out/vehicle_gps_position` (SensorGps), `/fmu/out/vehicle_attitude`, `/cv/result` and `/payload_0/camera/camera_info`. Remap these names for the actual aircraft and rover. Set `-p use_sim_time:=true` when images use the simulated clock.

The values below illustrate the argument format only. Replace both arrays with measured calibration.

```bash
ros2 run payload delivery_position --ros-args -p payload_id:=0 \
  -p 'antenna_to_tag21_frd_m:=[-0.30, 0.10, -0.05]' \
  -p 'map_to_frd_xyzw:=[0.70710678, 0.0, 0.70710678, 0.0]'
```

Monitor `ros2 topic echo /delivery_position/relative` for rover base position in metres from tag 21, along the model axes. Once the rover has stopped and before the plane leaves, the mission or test operator calls

```bash
ros2 service call /delivery_position/park std_srvs/srv/Trigger '{}'
```

The service requires fresh RTK fixed, attitude and camera data, plus five or more fixes spanning at least 0.5 s within 4 cm of the latest fix. This checks consistency only. Confirm the rover is parked separately. If the call fails, resolve the reported issue and retry. A successful call returns a unique JSON path in `~/.ros/payload_deliveries/` (override with `directory`). Read `latitude_deg` and `longitude_deg` for the parked WGS84 estimate. The record also includes offsets from the antenna, payload ID, input timestamps and calibration. Restart the recorder for a new delivery.

## Parking controller

[Replay the standard-lens exchange](../../../../analysis/delivery-replay/README.md#standard-lens-camera-trials) to see both legs. Read the [evidence and field limits](../../../../records/payload-autonomy.md) before treating any value below as a calibration. The plane stays still during each leg. Nothing here commands PX4, the tether, a release servo or the winch.

1. **Measure the landing.** Survey the four DLZ corners in perimeter order. The aircraft's RTK antenna position, lever arm and full attitude locate the tag map inside that survey. The aircraft's actual position and yaw can change on every landing. No commanded yaw or rover GPS is required.
2. **Plan before release.** The [planner](../../../../payload_controller/components/payload/routes.cpp) checks the release corridor, then tries corners 315 mm and 290 mm from both edges, about one foot in. The larger inset leaves [room to pivot](../../../../records/payload-behavior-map.md#steering-and-fault-checks) on a later landing. If necessary, the planner checks nearby spots along the inset perimeter. The preferred route must leave room to reverse, keep the plane in view and stop at least 0.80 m clear of the airframe. A separately configured [edge fallback](payload/tracked.py) is available for testing. With a second rover present, the planner treats it as an obstacle and reserves its return route, including an allowance for the actual parking error. A blocked plan means keep the tether attached.
3. **Deliver.** Start on the ground in front of tag 21, opposite the landing gear. The [standard-lens controller](payload/tracked.py) needs a near-spar fix before the first nonzero command. It reverses about 0.11 m and steers backward toward the goal. The encoders and gyro predict motion around the offset axle. A single wing tag can correct drift during a turn. A coherent pair gives a stronger correction. Losing fixes for over 1.25 s or travelling more than 0.10 m without one stops the drive. Saving requires a stationary interval and multiple fresh paired observations.
4. **Capture.** Transform the parked WGS84 position and heading into the new aircraft frame. [Turn to reacquire](../../../../payload_controller/components/payload/capture.cpp), confirm the view, and replan around the wing and the newly delivered rover. When a turn hides the plane, stop and look back after at most 0.29 m of travel or 8.5 s. An [oblique view](payload/capture.py) can use either wing face or a fin. A distant fin mainly corrects heading. Near the station, only repeated observations including tag 21 can authorize the final approach and confirm the stop.
5. **Hand off.** Stop at the configured release pose, facing the spar. The automatic bridge stops the drive and rechecks both IMUs, encoder motion, contact state and tag 21 before indicating readiness. Alignment alone cannot start a winch or authorize takeoff.

The controller assumes a level pad, a stationary parked rover and no unmodeled obstacles. It checks the mapped airframe, rover footprints and DLZ boundaries. There is no sensor here for people, loose tether or debris.

### Compute split

The [electrical plan](https://github.com/pennaerial/advanced-class-2026-2027/blob/main/payload/electrical-architecture.md) assigns camera processing and planning to a Pi and the IMU, encoders, timing and PWM to the ESP32. The fallback evaluated here is a Pi 4B. The [Pi 4B benchmark](../../common/tools/benchmark/vision_results.md#test-6-camera_ros-camera_node--uav-camera_node--payload_apriltag_node-vision-node-no-rqt) used a different pipeline. Measure end-to-end latency on the selected board.

* **Companion.** The [ROS bridge](payload/parking_node.py) performs tag fitting, flight checks, coordinate conversion, record validation and storage. It calls the native route planner and capture pilot through [a small native interface](parking_api.cpp). Standard-lens delivery runs on the companion. The older wide-lens delivery mode uses the native pilot throughout. A rover without a companion still needs a source for those inputs and services.
* **Portable pilot.** The [C++ API](../../../../payload_controller/components/payload/parking.hpp) takes four corners in aircraft coordinates, calibrated geometry and a timed sequence of signed wheel counts, mean yaw rate, flight validity and optional camera poses. It uses fixed arrays for a graph of at most 14 nodes. The [verification record](../../../../records/payload-behavior-map.md#compute-and-hardware) gives ESP32-S3 build measurements.
* **Wheel drive.** The [speed loop](../../../../payload_controller/components/payload/wheel_drive.hpp) receives `/payload/wheel_target` as a Vector3. The x and y components are left and right output shaft speeds in rad/s. Zero speeds with z = 1 start a stream. Subsequent packets increase z. A zero vector disarms. Invalid or repeated sequence numbers and out-of-range targets stop the drive. Its 300 ms watchdog depends on the task continuing to run.

### PX4 inputs

The baseline is Penn AiR's [advanced/flight DDS configuration](https://github.com/pennaerial/PX4-Autopilot/blob/ac2a0e84b03e5a65a002cbfffc4d829ef0b708f9/src/modules/uxrce_dds_client/dds_topics.yaml). The message interfaces match [the pinned px4_msgs definitions](https://github.com/PX4/px4_msgs/tree/86d8239e962f6939e05c3737784f60c02fa884db/msg). Bridge these outputs from one aircraft to each participating rover and verify their clocks. No PX4 write is used. Verify stream availability, message version suffixes, throughput and QoS on the actual radio and ROS bridge. In particular, the aircraft must be able to disarm on the DLZ and keep sending telemetry.

| ROS topic | Type | Motion requirement |
|---|---|---|
| `/fmu/out/vehicle_gps_position` | SensorGps | RTK fixed, positive reported horizontal accuracy at most 35 mm, no detected jamming or spoofing |
| `/fmu/out/vehicle_attitude` | VehicleAttitude | Valid FRD to NED quaternion, no estimator reset |
| `/fmu/out/vehicle_land_detected` | VehicleLandDetected | Landed, at rest, in contact, with no motion flags or free fall |
| `/fmu/out/vehicle_status_v1` | VehicleStatus | Correct system ID and disarmed with no failsafe, calibration or failure flag |
| `/fmu/out/sensor_combined` | SensorCombined | Fresh, unclipped aircraft acceleration and gyro. Automatic gate only |

[Ground checks](payload/interlock.py) run before preparation and throughout the mission. Arrival limits are 0.5 s for GPS and attitude, 1.6 s for land detection and 0.9 s for vehicle status. The GPS and attitude timestamps must agree within 250 ms. Movement of the mapped center by 35 mm or rotation by about 2.3° from the prepared landing cancels the plan. These are engineering gates for integration tests. RTK accuracy alone does not establish the heading, calibration accuracy or achievable docking tolerance.

### Standard camera

Run one `ros2 run payload payload_tags` process on the Pi for each isolated camera. Install OpenCV, NumPy, PyYAML and `pupil-apriltags` in the ROS Python environment. Field contacts also use `gpiozero`. Use the [camera and timing tests](../../../../analysis/delivery-replay/README.md#standard-lens-camera-trials) to choose a starting resolution. Use fixed focus or lock the focus used for calibration.

* Publish synchronized `sensor_msgs/Image` and `CameraInfo` on `/payload_0/camera/image_raw` and `/payload_0/camera/camera_info`. Use mono8, rgb8 or bgr8, with correct strides, image size and matching frame IDs. Stamp at exposure on the ROS time base. The controller locks the camera model when driving starts. A change in intrinsics, distortion, frame ID, resolution, binning or crop stops the maneuver.
* Match `camera_pitch_rad` and `camera_roll_rad` on the detector and drive node. [The detector](payload/camera_node.py) processes a full-density band around the horizon, restores full-image corner coordinates and publishes even empty frames. Disable any other publisher to `/cv/result`.
* Run the measured intrinsics and an actual spar view through the detector at the lowered distance. Confirm tag 21 fits. Check an oblique pair, the opposite face and each fin under outdoor lighting. Processing empty frames fast enough proves throughput only.

### Camera check on the Pi

Keep the rover stationary with motor power isolated. Run the camera driver and `payload_tags` at the intended settings. The [camera check](payload/camera_check.py) only listens to `/cv/result` and `/payload_0/camera/camera_info`. It needs neither flight telemetry nor a drive process. Each invocation prints a JSON report. The default duration is 20 s.

```bash
ros2 run payload camera_check --ros-args -p duration_s:=30.0
ros2 run payload camera_check --ros-args -p view:=dock -p measured_pose:="[-0.28, 0.0, 0.0]"
ros2 run payload camera_check --ros-args -p view:=park -p measured_pose:="[-0.9144, 0.9144, -0.785398]"
```

Replace the example poses with independently measured rover base [x m, y m, yaw rad] in the **landed aircraft** frame. Use the same mount parameters as the controller and detector. Put the actual spar in front of the rover for `dock` and test both oblique corners for `park`. A desk test of a single print cannot show whether the installed pair fits. Run the checks under realistic CPU load and outdoor lighting.

* `received_hz` counts new timestamped results, including frames without tags. `usable_hz` counts distinct results still within 150 ms at a drive tick. `camera_gate_percent_after_2s` reports how often both timing windows passed after startup. Look for sustained coverage. Recheck transport and load if an apparently fast stream repeatedly misses ticks.
* `fitted_hz` further requires a spar fit or a parking pair. Compare the fit error percentiles with the measured dock tolerance and clearance budget. The fit starts from the supplied pose and may stay close to that prior, particularly with one tag. These are consistency checks, never an independent calibration or permission to move.
* A missing stream or no requested fits returns status 2. Inspect `rejected`, `longest_gap_ms` and the per-ID counts even when the check exits successfully.

### Companion integration

Build the shared library on the companion from the checkout root. Build and source the ROS workspace including `payload`, `payload_interfaces`, `pennair_vision` and the matching `px4_msgs`.

```bash
src=payload_controller/components
mkdir -p analysis/delivery-replay/dist
g++ -std=c++17 -O2 -shared -fPIC -I "$src/payload" -I "$src/util" \
  "$src/payload/parking.cpp" "$src/payload/routes.cpp" "$src/payload/capture.cpp" \
  ros_ws/src/sae/payload/parking_api.cpp -o analysis/delivery-replay/dist/libparking.so
```

Use `ros2 run payload delivery_parking` or `ros2 run payload capture_approach` with the [recorder calibration](#calibration) and the parameters below. Leave the wheel bridge disabled until the hardware checks are complete.

| Parameter | Meaning |
|---|---|
| `pilot_library`, `survey` | Absolute library path and path to JSON containing four WGS84 [latitude, longitude] pairs in degrees. Use the same surveyed corners and datum across flights. |
| `release_pose` | [x m, y m, yaw rad] from the landed airframe center. Used for both delivery and capture. Gazebo uses [−0.28, 0.0, 0.0]. |
| `dock_tolerance` | Allowed absolute x, y and heading error. Simulation uses [0.020 m, 0.020 m, 0.10 rad]. Measure the actual winch acceptance envelope. |
| `wheel_radius_m`, `track_m`, `axle_ahead_m`, `ticks_per_turn` | Measure loaded geometry and signed quadrature counts per output turn. [Defaults](payload/pilot.py) correspond to Gazebo. |
| `vision_range_m`, `capture_range_m` | Delivery goal and initial return distance limits from the aircraft center. The 1.42 m and 2.35 m simulation gates reflect different tag requirements. Set them from camera tests. |
| `parked_record` | Own previous parking JSON, required only for capture. |
| `peer_record` | Other stationary rover's JSON. Omit only if the pad is otherwise empty or the capture node is waiting for a live exchange. |
| `exchange_id`, `peer_id` | For a live exchange use the same new nonempty exchange ID on both nodes and the opposite rover's numerical ID. Leave the exchange ID empty for standalone maneuvers. |
| `standard_lens` | Defaults true. Use false only to reproduce the earlier wide-lens study. |
| `fallback_gap_m` | Defaults to 0.80 m. A smaller verified value down to 0.65 m permits a secondary perimeter search only if the preferred search fails. The smaller gap is experimental. |
| `mission_file`, `contact_pins` | Path to the preflight JSON and three distinct BCM numbers for support, attached and line clear in that order. No assigned pins are assumed. |
| `simulation_only`, `enable_drive` | Both default to false. Set simulation mode for synthetic data. A simulated ROS clock also forces simulation mode. Drive disabled creates no wheel publisher. |

The bridge needs fresh paired `/motor_state` counts, timestamped forward-left-up `/imu` gyro readings in rad/s, `/cv/result` frames including empty detections and `/payload_0/camera/camera_info`. Remap for the camera on each rover. Synchronize image timestamps to the ROS clock. The pilot accepts poses at most 150 ms old. Wheel targets are capped at 7 rad/s and ramped at 12 rad/s² except on stops.

### Capture handoff

1. Keep the two ESP32 endpoints in separate ROS domains or use isolated bridges. Each wheel topic needs one publisher and one receiver. Keep the two cameras, motors, IMUs and contact inputs separate. Each control input needs a single matching sensor publisher. A second encoder, IMU, tag, calibration or flight data publisher stops an active drive. The detector also drops ambiguous camera streams. One publisher alone cannot prove its physical identity. The [ROS integration test](../../../../ci/test_payload_ros.py) shows isolated remappings and synthetic sources.
2. For an exchange give delivery the waiting rover's `peer_record` and give capture that identical file as its `parked_record`. Use the same fresh `attempt_id` and `exchange_id`, opposite rover roles and distinct numerical IDs. The payload that was just delivered stays parked. The other payload must already be eligible from a different attempt.
3. Relay delivery's `~/parked` to capture's `~/handoff` over the verified onboard link. The [checks](payload/interlock.py) match rover and exchange IDs, prior record, observation history, survey, antenna calibration and current landing. The receiving rover must measure rest again after receipt. Allow only one rover to drive. With no verified handoff the waiting rover holds and times out.
4. Monitor `~/status` on each rover. The sole live drive service is `~/abort` for a safety stop. Stop **both** controllers and use independent shutdown on a fault. A hold is terminal for that attempt. Verify positions before any fresh setup and invalidate a saved record if its rover moved.

The waiting rover checks both wheels and its gyro throughout the wait and requires new feedback after the handoff. It holds if either wheel moves more than 10 mm from its starting count or a fresh yaw rate exceeds 0.06 rad/s. A skid with stationary wheels can go undetected. Capture therefore checks the saved position against the tags before driving toward the aircraft.

A verified delivery saves WGS84, parked heading, surveyed corners, local east/north coordinates, calibration and observation evidence. The rover commands stop before starting the disk write. Sensor checks continue during the write. Only a completed save and new stationary feedback can release the handoff. A failed save, a delay over 1.5 s or motion during the save cancels it. An in-progress write may still leave a file after cancellation. Never pass that file to the other rover. Field motion rejects simulated records and incomplete legacy files. A capture stop does not overwrite the parked file.

### Automatic release and capture checks

The [automatic gate](payload/permission.py) loads a local mission before flight. This deliberately incomplete example describes a first delivery to an empty DLZ. A null reserve or an unverified flag prevents motion. Use a different, unique ID for each attempt. Keep `delivery_motion_approved` false until SAE confirms the timing of the proposed reverse.

```json
{
  "role": "delivery",
  "payload_id": 0,
  "aircraft_id": 1,
  "attempt_id": "replace-before-flight",
  "exchange_id": "",
  "reserve_s": null,
  "calibration_verified": false,
  "delivery_motion_approved": false
}
```

For capture set `role` to `capture` and use the parked rover's ID. A standalone operation uses an empty exchange ID. For any capture and for delivery with a waiting peer, the JSON also needs a `prior` object. Copy `attempt_id`, `saved_utc` and `payload_id` exactly from the waiting record. Set `eligible` and `still_supported` true only when independently confirmed. Keep a one-to-one pairing between robot IDs and the physical competition numbers. This software cannot judge a previous mission or see an uninstrumented skid.

* Start the read-only streams before arming. The gate requires the sequence disarmed → armed → sustained airborne → landed and disarmed on the surveyed pad. It compares local elapsed time and PX4 time against a 240 s engineering cutoff from observed arming, less the required `reserve_s`. Include remaining work and uncertainty in that reserve. It cannot see the judge's clock.
* A quiet aircraft IMU, stationary pose, healthy RTK and no movement flags must agree. The rover then checks the plan, its own feedback and the rate of usable camera results. A view of the aircraft never grants drive permission.
* `~/ready_to_lower` is a **live Boolean permission**, issued with the line attached and the rover still. The separate lowering mechanism must verify its own conditions and stop on lost permission. The gate next needs measured detachment, a clear line, positive ground support, a stationary rover and fresh spar views. A servo request cannot substitute for these measurements.
* Capture with an exchange waits for the new verified fix. After docking, `~/ready_to_winch` is a live Boolean indication requiring the stopped rover and aircraft and renewed near-spar views. Require fresh true messages at the mechanism and independent clearance checks. Both outputs drop on a fault. No servo code is included.

**Bench and simulation only.** With drive disabled, `~/prepare` previews a plan. The simulated service sequence is `~/prepare` on both nodes, `/capture_approach/start` first for an exchange, then `/delivery_parking/released`. Synthetic contact injection is restricted to tests. An enabled simulation requires isolated wheel remapping. A field drive cannot use those start services or simulated records.

### Before powering a drivetrain

The [ESP32 entry point](../../../../payload_controller/main/payload_controller.cpp) still runs an IMU test and [hardware encoders](../../../../payload_controller/components/drivers/encoder/encoder_hw.cpp) are unfinished. Use a separate electrical inhibit and prove a safe braking distance including watchdog delay under load. The reference contact reader uses pull-ups with switches to ground for true. Verify all three switches and open-circuit, short-circuit and contradictory cases on a disconnected mechanism. Wire breaks and stuck switches require independent protection. Verify motor and IMU signs, camera calibration, clock continuity and independent shutdown. The rover gyro stamp is elapsed time since ESP boot. The bridge checks source and arrival progress. The encoder message has no source timestamp, so delayed counts need a transport test. The motor simulation assumes 6 V. The hardware driver currently allows full duty and needs a verified limit for the switched 8.4 V supply. Confirm the actual telemetry link, onboard compute budget and rover isolation before a powered trial.
