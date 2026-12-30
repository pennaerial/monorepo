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

[Try an arbitrary landing offline](../../../../analysis/delivery-replay/README.md#offline-landing-planner) or [replay the standard-lens exchange](../../../../analysis/delivery-replay/README.md#standard-lens-camera-trials) to see both legs. Read the [evidence and field limits](../../../../records/payload-autonomy.md) before treating any value below as a calibration. The plane stays still during each leg. Nothing here commands PX4, the tether, a release servo or the winch.

1. **Measure the landing.** Survey the four DLZ corners in perimeter order. The aircraft's RTK antenna position, lever arm and full attitude locate the tag map inside that survey. The aircraft's actual position and yaw can change on every landing. No commanded yaw or rover GPS is required.
2. **Plan the exchange before release.** The [planner](../../../../payload_controller/components/payload/routes.cpp) tests corners about a foot in, then tries different insets, edge stops and shorter initial reverses. A* searches around a parked rover and around the fins. A drives first with B fixed. B then drives with A fixed at its measured stop. Their paths may cross or overlap. The standard-lens search compares a detour around A with a different parking spot when the detour would take B around the aircraft. It can keep the original stop for a short detour. If the exchange fails, A searches again with B held stationary. A delivery-only plan gives B no permission to move. The ground controller cannot decide if it is safe to lower the rover.
3. **Deliver.** Start on the ground in front of tag 21, opposite the landing gear. The [standard-lens controller](payload/tracked.py) locks onto the spar before the first nonzero command. The usual straight reverse is about 0.11 m. If space is tight, it tests shorter exits. At the example dock, a 31 mm exit starts turning 10 to 20 mm before the turn point. The shorter exits usually request 30 mm/s, down from 71 mm/s. If every longer exit fails, it can try a 14 mm turn point and start steering after 6 mm of reverse. With less than 25 mm of footprint clearance at the dock, that last exit requests 12 mm/s and starts steering after 2 mm from the nominal dock. The first curve must lead away from the spar. These distances describe the planned turn and the command ramp. The actual turn depends on wheel motion. Check motor breakaway speed and braking distance on the actual tracks. The encoders and gyro track movement around the offset axle. One wing or fin tag can help during a turn. A stale view makes the rover brake and look back. On the usual reverse, losing fixes for over 1.25 s or travelling over 0.10 m without one stops delivery. A route around a fin can take the camera away from every print. After the first reverse, the tracked controller on that route stops translating to look back after 4.5 s or 0.36 m without a fix. Its hard limits are 8 s or 0.60 m. The drive budget is 65 s for these turns and 45 s otherwise, subject to the independent mission clock. A short forward correction can recover a missed waypoint. To keep the rear clear of the waiting rover, the controller can roll forward during a turn if that increases separation and the nose has room. A stale fix cannot justify a wider stopping tolerance if that pivot would crowd the waiting rover. At a close stop the camera can turn to find a second print. It brakes as soon as the pair is usable and resumes the turn if it loses the pair. Saving requires multiple fresh pairs while stationary. If only the last pair puts the stop outside tolerance, the drive stays at zero for one fresh verification window. Another miss, motion or loss of the pair ends the attempt.
4. **Capture.** Transform the saved WGS84 position and heading into the new aircraft frame. [Look back at the plane](../../../../payload_controller/components/payload/capture.cpp), confirm the view while stationary and replan around the wing and the measured stop. The rover can back up slightly before a pivot that would swing it toward a wing. The normal final approach is 0.32 m straight toward tag 21. When an edge blocks that approach, the standard-lens planner can shorten the final straight to 14 mm. This is the planned lead into the same stop. It requires unusually precise tracking. Before driving, B stops for a fresh camera fix and repeats this check with the measured geometry. It can roll through the turn to keep its rear inside the pad. If two scans show B at the same place or a leg takes over 12 s beside both the wing and the painted strip, B can use the strip to get through. It still checks the rover body, peer and survey edges before moving. The final station and acceptable docking errors stay fixed. Verify that the camera can still see the spar at this distance. A rover already on the docking line can approach directly. The controller aims the drive axle at the dock’s axle position so a turn does not swing the base past the goal. When a turn hides the aircraft, the usual limit for another camera fix is 0.29 m or 8.5 s. B can look back early before an edge or a parked rover limits the swing. If a pivot would use too much room, it can follow a checked passage for up to 0.46 m or 13 s since the previous fix, whichever comes first. This requires a previous lock and less than 0.10 rad of wheel and gyro disagreement. It never extends the initial search or final docking window. Near the station, only repeated observations including tag 21 authorize the final approach and confirm the stop.
5. **Hand off.** Stop at the configured release pose, facing the spar. The automatic bridge stops the drive and rechecks both IMUs, encoder motion, contact state and tag 21 before indicating readiness. Alignment alone cannot start a winch or authorize takeoff.

**Where it parks.** With the example axle, the planner favors a 315 mm inset at a corner. A 355 mm inset can leave extra room to pivot on the next landing. A stop 435 mm in can improve the view or leave room to pass another rover. In a tight exchange the camera may see just one fin at a shallow angle to the wing. The planner can try a 520 mm inset to help it see a second print. It keeps the more oblique stop available if the better angles leave no route. The outer stops at 290 or 281 mm can open room beside a fin. The 266 mm inset leaves only 1 mm beyond the nominal turn allowance. If needed, the standard-lens search tests additional insets down to 125 mm from the edge to the rover center. The planner can choose an edge instead if no suitable corner leaves a viable approach, a clear view or room to turn. Uncertain visibility lowers the rank of a stop. The controller still needs actual measurements to park.

**How the last few centimeters work.** Normally the planner keeps another 30 mm beyond the chosen aircraft gap. A last attempt can reduce that allowance to 20 mm. Check the filtered pose and the latest multi-tag measurement after at least 0.85 s at rest. If both estimates leave at most 12 mm of that allowance, the controller may make one straight reverse correction of 12–33 mm at up to 25 mm/s. Both estimates must put the target behind the rover, the move must bring it closer to the target, and the path must have room to brake. If the longest step fails those checks, the controller tries 3 mm less at a time before giving up. Losing the guiding tag or pair for over 0.25 s, turning more than 0.10 rad or failing to finish in 1.7 s stops the adjustment. The controller discards the old fixes and brakes for another stationary check. Saving requires both positions within 75 mm of the target and at least 6 mm beyond the chosen gap. At long range the rover may make one checked pivot to bring both position estimates inside tolerance. It must then collect a full set of new measurements at rest. A rover that has declared itself parked cannot adjust again.

If a close spar fills the frame and there is no room to turn for a pair, the same single adjustment may use tag 21 within 0.55 m of the aircraft origin. The rover must be stationary for 0.85 s after trying or ruling out both views. At least four observations must span 0.40 s, stay within 10 mm of the latest reading and agree with the direction of correction from the filtered pose. The stop must still be confirmed with a fresh pair for a full stationary window. An isolated tag cannot authorize release or save a coordinate.

**Check the handoff twice.** The search normally tries 350 mm between centers and budgets another 45 mm for the predicted parking error. A short stop within 1.10 m uses a 20 mm forecast. The planner also tests narrower lanes and wider turns. A aims within 8 mm before turning to verify a close, short stop. The pivot can move the base several centimeters. B must replan from A’s actual saved position. If a fresh fix closes the lane, it can try another route. The normal minimum center separation is 270 mm. The experimental `compact_delivery` profile can try a last pass at 206 mm. It is enabled in simulation and defaults off in the ROS bridge. The model uses a 100 mm radius and a 42.5 mm axle offset. Measure both with the payload loaded. An inaccurate saved position can block capture.

**How the rover steers past B.** For a close pass, A aims for another 50 mm beyond the live separation limit. It can use 40 mm while rounding a tight intermediate point. When its current command would spend that allowance, it compares small speed changes at each wheel over the next 0.3 s. It can adjust the current drive direction. If A requests a scan while coasting backward and B’s center is beyond the rear of A within 320 mm, both tracks brake before the pivot. Once alongside B, A can continue the turn with the normal clearance check. A stationary scan never starts a new drive past B. The controller still checks the chosen wheel command before sending it.

**How B handles uncertainty.** Seeing one distant fin can give B a bearing before it has reliable range. If that measurement comes late, the controller allows up to 20 mm more room by an edge. The extra margin builds over the first 0.10 m after losing a fix and resets with new observations. A first range correction larger than 15 mm can make the controller leave up to 5 mm extra after going over 5 s and 0.10 m without another fix. Neither estimate can detect every survey error. Measure position, heading and wheel slip before using these settings on hardware.

**What a pause means.** At the first stationary lock, two separate multi-tag observations can correct the surveyed pad bearing by at most 2° using the saved axle position as a reference. Close to a boundary the correction can also shift the pad by up to 25 mm. This corrects the local capture plan only. The original survey and parked record are unchanged. A disagreement with the surveyed edge during the first pivot brakes the wheels. An apparent incursion of up to 25 mm on the first pair can keep the brakes applied for a second measurement. Only the normal clearances in the corrected frame permit motion. Losing the spar during the final drive stops translation after 0.26 s and ends the attempt after 0.55 s. Inside the dock, a stationary rover may wait up to 1.25 s to see the spar again. A gap over 0.26 s restarts verification. A terminal hold never restarts itself.

**What one tag can tell us.** At long range a [single fin](payload/capture.py) primarily corrects heading. If the first capture scan cannot find a pair, the pilot can use five fresh stationary views of the same distant wing print for an initial bearing. This needs a consistent parked position at least 1.65 m from the aircraft and cannot correct range. The wing alone cannot extend travel beyond the first short leg. A nearby rover can use tag 21 alone when the wing prints are outside the frame. To start a return between 0.55 and 0.65 m from aircraft center, that single print must agree with the estimate to 40 mm and 0.10 rad. The controller still needs three distinct stationary fixes. On the last two scans beyond 1.8 m it tries a wider angle, where a small print may cover more pixels. A fresh sighting at the scan deadline allows one more second to brake and confirm it, with no additional search motion.

On a near head-on approach, Camera Module 2 can lose both wing prints about 0.35 m before docking. The camera still uses tag 21 beyond 0.57 m lens-to-tag distance when its shortest projected side spans at least 40 px and the fitted pose agrees with odometry to 40 mm and 0.10 rad. Beyond 0.65 m from aircraft center, a lone spar can only continue an existing lock. A large fin print can also use the close fit even when the saved position puts it farther away. The pilot uses only the bearing for a distant fin and still allows the first multi-tag position correction before driving. When the normal horizontal crop misses every print, the detector also checks a half-resolution image for a large, clean fin tag clipped by that crop. For two tags beyond 1.4 m, the position fit gives more weight to odometry on both legs because pixel rounding can shift the inferred range. During delivery, that weight increases with distance squared.

Sometimes the near fin hides a wing tag and the spar looks too thin to decode. When a single clean fin print is visible, [the detector](payload/tag_image.py) looks inward in a patch of up to 200 × 144 pixels from that same image. It doubles the horizontal scale and looks for tag 21 with no corrected bits. It maps the corners back to the original image and still requires a 10 px minimum side in that image. Both prints must pass the normal pose checks. Test this view with the actual camera, printed tags, wrap and lighting.

**Use the edge when necessary.** The 120 mm reserve beyond the rover rim is a preference for the standard-lens planner. Either vehicle may cross it and A can park in it. The mapped footprint must fit on the pad. A short turn can leave millimeters of modeled clearance. The pilot checks the rear swing about the axle, limits the next wheel command and can approach a turn earlier or choose the longer way around a fin. It repeats the route search after a stationary camera fix. A tight route can still fail due to error in the position, tracking or camera model. The planner cannot authorize lowering.

The controller assumes a level pad, a stationary parked rover and no unmodeled obstacles. It checks the mapped airframe, rover footprints and DLZ boundaries. There is no sensor here for people, loose tether or debris.

### Compute split

The [electrical plan](https://github.com/pennaerial/advanced-class-2026-2027/blob/main/payload/electrical-architecture.md) assigns camera processing and planning to a Pi and the IMU, encoders, timing and PWM to the ESP32. The fallback evaluated here is a Pi 4B. The [Pi 4B benchmark](../../common/tools/benchmark/vision_results.md#test-6-camera_ros-camera_node--uav-camera_node--payload_apriltag_node-vision-node-no-rqt) used a different pipeline. Measure end-to-end latency on the selected board.

* **Companion.** The [ROS bridge](payload/parking_node.py) performs tag fitting, flight checks, coordinate conversion, record validation and storage. During automatic operation the initial route search runs on a worker while the main thread receives live feedback. Permission stays off until the executor rechecks the result against the latest aircraft, camera and rover state. It calls the native route planner and capture pilot through [a small native interface](parking_api.cpp). Standard-lens delivery runs on the companion. The older wide-lens delivery mode uses the native pilot throughout. A rover without a companion still needs a source for those inputs and services.
* **Portable pilot.** The [C++ API](../../../../payload_controller/components/payload/parking.hpp) takes four corners in aircraft coordinates, calibrated geometry and a timed sequence of signed wheel counts, mean yaw rate, flight validity and optional camera poses. A* searches a [fixed set of up to 82 points](../../../../payload_controller/components/payload/routes.cpp) and returns at most 14 waypoints. See the [current processor checks](../../../../records/payload-autonomy.md#camera-rate-and-compute) and the [earlier microcontroller study](../../../../records/payload-behavior-map.md#compute-and-hardware). Recheck stack use and timing on the target board. Rebuild the native bridge and Python package together (`colcon build --packages-up-to payload` from `ros_ws`, native ABI 4).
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

* `received_hz` counts new timestamped results, including frames without tags. `usable_hz` counts distinct results still within 150 ms at a drive tick. `camera_gate_percent_after_2s` reports how often both timing windows passed after startup. Look for sustained coverage. Recheck transport and load if an apparently fast stream repeatedly misses ticks. A camera hold at release or the capture handoff names the first failed window. `detector` counts received results and `drive ticks` counts results usable at the control rate. The gap is the time since the last sample. Image span uses the camera stamps and sample span uses local arrival or tick times. A full window can still fail if it took too long to collect.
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
| `vision_range_m`, `capture_range_m` | Optional maximum center-to-goal distance for delivery and center-to-start distance for capture. Both default to 0, which skips the distance estimate. Live tag requirements still apply. Supply positive limits if camera trials establish a reliable range. |
| `parked_record` | Own previous parking JSON, required only for capture. |
| `peer_record` | Other stationary rover's JSON. Omit only if the pad is otherwise empty or the capture node is waiting for a live exchange. |
| `exchange_id`, `peer_id` | For a live exchange use the same new nonempty exchange ID on both nodes and the opposite rover's numerical ID. Leave the exchange ID empty for standalone maneuvers. |
| `standard_lens` | Defaults true. Use false only to reproduce the earlier wide-lens study. |
| `fallback_gap_m` | Requested clearance from the rover rim to the aircraft envelope for perimeter parking. The experimental default is 0.12 m. The preferred gap is 0.80 m. The planner tries down to 0.65 m, then seeks the most open perimeter spot down to 0.35 m. Only after trying all applicable turn points can it go closer. The [stopping allowance](#parking-controller) adds room beyond this minimum. At the default, the opt-in compact profile can also search for a shorter clearing stop beside the aircraft. Set a higher floor up to 0.80 m to exclude tight stops. Measure the loaded rover and tether clearances before hardware use. |
| `mission_file`, `contact_pins` | Path to the preflight JSON and three distinct BCM numbers for support, attached and line clear in that order. No assigned pins are assumed. |
| `simulation_only`, `enable_drive` | Both default to false. Set simulation mode for synthetic data. A simulated ROS clock also forces simulation mode. Drive disabled creates no wheel publisher. |

The bridge needs fresh paired `/motor_state` counts, timestamped forward-left-up `/imu` gyro readings in rad/s, `/cv/result` frames including empty detections and `/payload_0/camera/camera_info`. Remap for the camera on each rover. Synchronize image timestamps to the ROS clock. The pilot accepts poses at most 150 ms old. Wheel targets are capped at 7 rad/s and ramped at 12 rad/s² except on stops.

### Capture handoff

1. Keep the two ESP32 endpoints in separate ROS domains or use isolated bridges. Each wheel topic needs one publisher and one receiver. Keep the two cameras, motors, IMUs and contact inputs separate. Each control input needs a single matching sensor publisher. A second encoder, IMU, tag, calibration or flight data publisher stops an active drive. The detector also drops ambiguous camera streams. One publisher alone cannot prove its physical identity. The [ROS integration test](../../../../ci/test_payload_ros.py) shows isolated remappings and synthetic sources.
2. For an exchange give delivery the waiting rover's `peer_record` and give capture that identical file as its `parked_record`. Use the same fresh `attempt_id` and `exchange_id`, opposite rover roles and distinct numerical IDs. Newly delivered A must finish parking within Delivery and remain still throughout Capture. Only B, the eligible rover delivered on an earlier attempt, drives during Capture.
3. Relay delivery's `~/parked` to capture's `~/handoff` over the verified onboard link. The [checks](payload/interlock.py) match rover and exchange IDs, prior record, observation history, survey, antenna calibration and current landing. A sends a zero wheel command, saves its pose and ends its drive before sending the handoff. B needs new motionless feedback after receipt. Allow only one rover to drive. With no verified handoff the waiting rover holds and times out.
4. Monitor `~/status` on each rover. Normal phase changes go to this topic and the debug log. A hold also prints a warning after the controller inhibits motion. Leave debug logging off during timing tests because console writes can delay the sensor callbacks. The sole live drive service is `~/abort` for a safety stop. Stop **both** controllers and use independent shutdown on a fault. A hold is terminal for that attempt. Verify positions before any fresh setup and invalidate a saved record if its rover moved.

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
  "lowering_margin_m": null,
  "calibration_verified": false,
  "delivery_motion_approved": false
}
```

For delivery, set `lowering_margin_m` to the measured total uncertainty in where the loaded rover will touch down. Include the surveyed edge, aircraft position and attitude, antenna offset, release scatter and any footprint error. The check uses the larger of this value and the latest GPS horizontal accuracy (`eph`). The reported accuracy alone cannot bound those errors. A missing key uses only `eph` for compatibility. A null or invalid value blocks setup. For a capture-only mission omit this key.

The aircraft can fit while the rover would hang over an edge. Before lowering and until detachment, compare the clearance of the rover at the dock against that allowance on every permission check. If the allowance no longer fits, revoke lowering and stop. This check does not reserve any part of the pad during either drive.

For capture set `role` to `capture` and use the parked rover's ID. A standalone operation uses an empty exchange ID. For any capture and for delivery with a waiting peer, the JSON also needs a `prior` object. Copy `attempt_id`, `saved_utc` and `payload_id` exactly from the waiting record. Set `eligible` and `still_supported` true only when independently confirmed. Keep a one-to-one pairing between robot IDs and the physical competition numbers. This software cannot judge a previous mission or see an uninstrumented skid.

Keep `delivery_motion_approved` false until SAE confirms parking after separation is part of Delivery. The [mission timing and eligibility notes](../../../../records/payload-autonomy.md#mission-time-and-eligibility) explain the open question. Do not use Capture to finish moving A.

* Start the read-only streams before arming. The gate requires the sequence disarmed → armed → sustained airborne → landed and disarmed on the surveyed pad. It compares local elapsed time and PX4 time against a 240 s engineering cutoff from observed arming, less the required `reserve_s`. Include remaining work and uncertainty in that reserve. It cannot see the judge's clock.
* A quiet aircraft IMU, stationary pose, healthy RTK and no movement flags must agree. The rover then checks the plan, its own feedback and the rate of usable camera results. A view of the aircraft never grants drive permission.
* During automatic preparation the native route search runs in a background thread. The ROS callbacks keep checking sensor updates with both mechanism permissions off. The node rechecks the aircraft, camera, feedback and motor topic ownership before accepting the result. It waits for a new control tick to sample the mechanism. An abort discards the pending result even if the native search finishes later.
* `~/ready_to_lower` is a **live Boolean permission**, issued with the line attached and the rover still. The separate lowering mechanism must verify its own conditions and stop on lost permission. The gate next needs measured detachment, a clear line, positive ground support, a stationary rover and fresh spar views. A servo request cannot substitute for these measurements.
* Capture with an exchange waits for the new verified fix. After docking, `~/ready_to_winch` is a live Boolean indication requiring the stopped rover and aircraft and renewed near-spar views. Require fresh true messages at the mechanism and independent clearance checks. Both outputs drop on a fault. No servo code is included.

**Bench and simulation only.** With drive disabled, `~/prepare` previews a plan. The simulated service sequence is `~/prepare` on both nodes, `/capture_approach/start` first for an exchange, then `/delivery_parking/released`. Synthetic contact injection is restricted to tests. An enabled simulation requires isolated wheel remapping. A field drive cannot use those start services or simulated records.

### Before powering a drivetrain

The [ESP32 entry point](../../../../payload_controller/main/payload_controller.cpp) still runs an IMU test and [hardware encoders](../../../../payload_controller/components/drivers/encoder/encoder_hw.cpp) are unfinished. Use a separate electrical inhibit and prove a safe braking distance including watchdog delay under load. The reference contact reader uses pull-ups with switches to ground for true. Verify all three switches and open-circuit, short-circuit and contradictory cases on a disconnected mechanism. Wire breaks and stuck switches require independent protection. Verify motor and IMU signs, camera calibration, clock continuity and independent shutdown. The rover gyro stamp is elapsed time since ESP boot. The bridge checks source and arrival progress. The encoder message has no source timestamp, so delayed counts need a transport test. The motor simulation assumes 6 V. The hardware driver currently allows full duty and needs a verified limit for the switched 8.4 V supply. Confirm the actual telemetry link, onboard compute budget and rover isolation before a powered trial.
