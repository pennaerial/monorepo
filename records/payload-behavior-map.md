# Payload behavior and verification

The [standard-lens rover](payload-autonomy.md) reached the configured pre-winch position in Gazebo. See its [camera and compute results](payload-autonomy.md#camera-rate-and-compute), [landing error cases](payload-autonomy.md#landing-uncertainty) and [mission limits](payload-autonomy.md#mission-time-and-eligibility). Physical parking and capture accuracy remain unverified.

| Rover view | Decoded IDs from left to right | Evidence |
|---|---|---|
| Front, looking along +X | 20 left, 21 rear spar, 22 right | [Front camera](assets/wrapped-front.png) |
| Back, looking along −X | 23 on −Y, 24 rear spar, 25 on +Y | [Back camera](assets/wrapped-back.png) |
| Left fin, looking along −Y | 26 | [Left camera](assets/wrapped-left.png) |
| Right fin, looking along +Y | 27 | [Right camera](assets/wrapped-right.png) |

| Front | Back |
|---|---|
| ![Front wing and rear spar](assets/wrapped-front.png) | ![Opposite wing face and rear spar](assets/wrapped-back.png) |
| **Left fin** | **Right fin** |
| ![Tag 26 on the left fin](assets/wrapped-finleft.png) | ![Tag 27 on the right fin](assets/wrapped-finright.png) |

Compare the [oblique approach](assets/wrapped-angle.png) with the [wing close-up](assets/wrapped-close.png) and [rear spar close-up](assets/wrapped-center.png) to see how the wrap affects the tag shape.

These are [payload_pwm](../gz-models/models/payload_pwm/model.urdf) camera frames from headless Gazebo Sim 8.16.0 with software rendering and the optional optical flow plugin omitted. The rover started at the origin, then moved via the Gazebo pose service to (1.70, 0), (0.802, 1.10) and (0.802, −1.10) m. The [model and units](payload-modifications.md) describe the test configuration.

For a static orientation check, the frame mesh was replaced with the supplied `ADV 26-27 V3.2 (1).stl` at the same scale and pose, keeping the covering and tags. A camera raised 90 mm shows the [payload](assets/dock-mounted.png) and [landing gear](assets/dock-gear.png) on opposite sides. The moving replay uses the empty airframe and a separate rover.

A standalone AprilTag 3.3.0 detector using tag36h11 decoded all eight IDs with zero corrected bits. The [ROS vision plugin](../ros_ws/src/common/pennair_vision/src/plugins/april_tag_plugin.cpp), ROS bridge, DDS, firmware and physical hardware were outside this camera test.

## Delivery coordinates

The [delivery tests](../ci/test_payload_delivery.py) compare horizontal position with the commanded Gazebo poses for the front and oblique views. The oblique rover pose is (0.40, −0.65) m with yaw about 55°. Both views passed the 25 mm per-axis tolerance using OpenCV corners. The center close-up shows only 21 and cannot authorize a save. A separate test uses synthetic aircraft telemetry to check rotation, reverse motion, file storage and rejection of stale or inconsistent fixes.

The [corner replay](../analysis/delivery-replay/README.md) tests the estimator on a scripted Gazebo drive with the aircraft centered in the simulated DLZ. The rover parks 1.35 m from tag 21. Conservative envelopes leave 0.87 m to the airframe and 0.16 m to the closest boundary. The [recorded samples](../analysis/delivery-replay/samples.csv) show the first fix at 2.4 s, three missed frames during the turn and one rejected geometry fit at 9.7 s. At the stop, 21 and 26 pass the filters and give a 14.4 mm horizontal error with synthetic aircraft telemetry. The simulated camera clips anything nearer than 0.10 m. A distant front view also produced a plausible horizontal solution with an incorrect height, so the recorder checks height against the ground.

## Closed-loop parking

The earlier wide-lens [landing simulation](../analysis/delivery-replay/README.md#closed-loop-delivery) uses force-driven wheels, passive rear wheels, a cropped camera image and gyro readings. The pilot gets measured shaft rotation as quantized encoder ticks. Only scoring uses the Gazebo poses. The aircraft, calibration, survey and fixed RTK readings are synthetic.

The [two-landing example](../analysis/delivery-replay/README.md#two-landing-exchange) starts at (0.05, −0.04) m, yaw 0°. Rover 0 backs out, then travels to the northwest corner. It covered 1.19 m, reached 0.0934 m/s peak speed over 100 ms samples and stopped with 0.842 m airframe clearance. Its saved position differed from the simulated position by 9.53 mm.

The delivery-only geometry check (`autopark.py --sweep 1000`) found a corridor and a perimeter goal at 459 of 1,000 sampled landings with random yaw and 892 with the dock pointed toward the center. The other random landings lacked a clear initial reverse (477) or a reachable goal (64). The corresponding inward counts were 36 and 72. This comparison makes no change to aircraft yaw. It tests the planner without a waiting rover, wheel motion or camera images.

## Two-rover exchange

In the earlier wide-lens exchange, on the second simulated landing the aircraft center moved to (−0.20, 0.09) m, yaw 155°. Both rovers were in one world. Rover 0 started 15 mm east, 15 mm south and 5° away from the estimate in its file. Rover 1 backed from the spar, then parked along the south edge near the southeast corner. Rover 0 drove around a fin and stopped facing tag 21. The [exchange script](../analysis/delivery-replay/exchange.py) checks the entire path against the DLZ, the other rover and the airframe, and compares the final pose with the configured station. The values below describe a single run.

| Measurement | Result |
|---|---:|
| New delivery and return duration | 16.7 s and 59.9 s |
| New rover distance from selected parking goal | 23.3 mm |
| Difference between saved and simulated parking coordinates | 7.49 mm |
| Minimum gap between rover disks | 0.692 m |
| Minimum rover edge clearance during delivery and return | 0.226 m and 0.224 m |
| Final distance and absolute heading error at handoff | 8.98 mm and 2.20° |

**The small coordinate errors exclude real survey, RTK, heading, terrain and mounting errors.** Models use a 0.10 m rover disk and an axis-aligned rectangle in the landed aircraft frame. This is a pre-winch stop. Neither physical tether engagement nor winching was tested.

### Steering and fault checks

In [separate Gazebo runs](../analysis/delivery-replay/README.md#repeat-a-difficult-landing), both inward-facing edge landings, a reversed heading, an oblique landing and a 0.5 s delivery vision gap completed. The range of final position errors across those runs was 8.68–9.54 mm. A 20° rotated survey with a (−5 mm, −25 mm, +3°) release error and a (+15 mm east, +10 mm north, −3°) waiting pose error completed with 9.44 mm error at the spar. In three negative cases the pilot held as intended.

| Condition | Response |
|---|---|
| Dock pointing off the west edge | Refused the initial reverse before motion |
| No delivery observations for the first 5 s | Stopped at the initial reverse limit |
| No capture observations for the first 15 s | Ended the search without driving toward the aircraft |

The [seeded runs](../analysis/delivery-replay/README.md#check-more-placements) exercise the native pilot with a simplified field of view. They do not render images. Each column uses the same 1,000 landing draws. The first two use a fixed northwest fixture. The last starts the waiting rover at its previous physical stop, swaps IDs and gives the controller the last saved JSON. It includes wheel-scale error, gyro bias, noisy tag observations and lost frames. Counts follow the first failed check.

| Outcome | Fixed, ideal | Fixed, perturbed | Repeated swaps, perturbed |
|---|---:|---:|---:|
| Waiting rover conflicts with landing | 80 | 80 | 100 |
| Waiting rover beyond capture range | 80 | 80 | 38 |
| No clear initial reverse | 186 | 186 | 213 |
| No suitable perimeter spot and route | 132 | 132 | 130 |
| Held during capture after visual correction | 1 | 1 | 1 |
| Aligned at the spar | 521 | 521 | 518 |

The first four rows are holds before release. At seed 926 in the fixed trials and seed 240 in the repeated swaps, the corrected pose did not leave a verified route. No scored case tripped a clearance or false-success assertion. The sampling mixes uniform yaw and an inward-facing dock with heading error. These stress cases do not predict the chance of success at competition.

Extending the repeated swaps to 5,000 placements (`--sweep 5000 --perturbed --chain`) included the first 1,000. The planner held 2,470 before release. Of the 2,530 allowed to proceed, 2,519 reached the station. Seven lost a clear route after camera correction. Four lost the spar or reached the final approach deadline. None violated the simulated clearance or final alignment assertions. A hold during capture can leave both rovers on the ground and requires intervention.

**Why two parking distances?** A pivot about the front axle swings the back of the rover toward an edge when it turns to face a new landing. A 290 mm inset alone led to 34 holds during capture in the repeated swaps. A larger inset alone left too little wing clearance for a centered landing. Trying 315 mm first and 290 mm second at each corner preserved the centered case and reduced the capture holds to one. Both keep the same clearance limits. Changing the inset also changes the starting points of later trials.

The [controller tests](../ci/test_payload_parking.py), [capture tests](../ci/test_payload_capture.py) and [interlock tests](../ci/test_payload_interlock.py) check edge poses, bad surveys, mismatched records, telemetry loss, jams, duplicate frames, tag ambiguity and missed final alignment. The [ROS 2 test](../ci/test_payload_ros.py) ran on Jazzy using the matching generated message types, synthetic sensor publishers, an ideal differential drive and a private remapping for each rover. The exchange used 1 Hz land detection, 2 Hz status plus changes, 5 Hz GPS, 40 Hz attitude, 10 Hz rover wheel and gyro feedback, and 5 Hz detections. Tests exercised the verified handoff, arming during reverse, manual abort, missing camera frames before release, missing encoders during preparation and during motion, a turn while waiting and a short wheel displacement as the handoff arrived. The [vision tests](../ci/test_payload_vision.py) and [permission tests](../ci/test_payload_permission.py) cover camera delay, inconsistent observations, short outages, flight sequencing and mechanism faults. The [image-based ROS exchange](payload-autonomy.md#what-worked-in-simulation) also runs through the companion detector. Run the ROS suite with `uv run --active --no-project python ci/test_payload_ros.py` in a sourced ROS environment with g++ and OpenCV. It skips when rclpy is absent. This test does not use an actual PX4, serial radio or microcontroller.

## Compute and hardware

With Xtensa GCC 15.2.0 for ESP32-S3 and `-std=c++17 -Os -fno-rtti -fno-exceptions -fstack-usage`, the three pilot objects totaled 11,007 bytes of text. The pilot instance was 400 bytes and the separate wheel loop instance was 152 bytes. The largest reported individual frame was 496 bytes for setup. The main step used 96 bytes before its callees. These measurements exclude link effects, task stacks, camera processing and the rest of the firmware. The [integration guide](../ros_ws/src/sae/payload/README.md#before-powering-a-drivetrain) lists hardware blockers. Measure task deadlines, memory high-water marks and stopping distance with real hardware before enabling physical motion.

Changing camera pose, tag geometry, chassis dimensions, wheel gearing, survey convention, parking margin or the winch acceptance envelope requires rerunning the applicable tests and the exchange. A different PX4 revision requires checking its topic names, rates and message layouts.

## Checks for changes

Run `uv run --no-project --with opencv-python-headless ci/test_payload_detection.py` to check the IDs and their left-to-right order in the saved frames. This regression uses OpenCV independently of the standalone AprilTag detector. Recapture the images in Gazebo after any change to the simulated geometry or camera.

Run the [documentation check](../ci/check_pennair_docs.py) from the checkout root with `uv run --no-project ci/check_pennair_docs.py`. The [review tests](../ci/test_pennair_docs.py) cover changed files, missing records and exceptions. The [scene tests](../ci/test_payload_scene.py) compare the maps with Gazebo, check tag orientation and size, and verify the curved body meshes and flat fin meshes when present. The [launch instructions](../ros_ws/src/sae/payload/README.md) include the local mesh setup.
