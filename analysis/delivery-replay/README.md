# Payload delivery and capture in Gazebo

Start with [closed-loop delivery](#closed-loop-delivery) to set up Gazebo. For the current forward camera, playback and mission clock, use the [standard lens camera trials](#standard-lens-camera-trials). The [two-landing exchange](#two-landing-exchange) retains the earlier wide-camera comparison.

## Closed-loop delivery

[autopark.py](autopark.py) draws a new aircraft position and yaw on each run. The four surveyed edges appear in Gazebo. The pilot chooses an inset corner or edge on the dock side, checks the reverse corridor and sends wheel commands until it parks or stops on a fault. An edge landing can put the release area outside the pad. The pilot reports HOLD before starting the motor loop in that case. It never redraws the landing to get a pass.

Use Linux, Gazebo Harmonic, its matching Python bindings (`python3-gz-transport13` and `python3-gz-msgs10`), g++ and the [generated meshes](../../ros_ws/src/sae/payload/README.md#local-aircraft-mesh). From the repository root with the Python version used by the system bindings, run

```bash
uv venv --system-site-packages --python /usr/bin/python3 analysis/delivery-replay/dist/venv
source analysis/delivery-replay/dist/venv/bin/activate
uv pip install numpy opencv-python-headless pyyaml pupil-apriltags geographiclib 'protobuf<6' mcap mcap-protobuf-support foxglove-schemas-protobuf
run_parking() { uv run --active --no-project python analysis/delivery-replay/autopark.py "$@"; }
run_parking --pose 0.23 -0.22 18 --drop 6 6.5 --vision-stride 2 --export analysis/delivery-replay/dist/oblique
run_parking --pose 1.2192 0.4 0 --vision-stride 2
run_parking --pose -1.2192 0.4 0
```

The last case intentionally exits with status 2. It has no clear dock-side departure. Open the new export folder's `delivery.html` or use the [Foxglove panels](#foxglove). The blue trace comes from Gazebo and orange is the fused estimate, including predictions between camera updates. The error chart compares individual accepted tag fixes with truth. `samples.csv` includes wheel targets, measured speeds, PWM, ticks and gyro. Only a verified stop produces an export. Use a new folder for each run.

| Option | Meaning |
|---|---|
| `--survey pad.json` | Four WGS84 [latitude, longitude] pairs in perimeter order, either direction. Defaults to a synthetic 8 ft square. |
| `--pose E N YAW` | Aircraft center in metres east and north of the corner mean. Yaw in degrees counterclockwise from east is the direction from dock toward gear. |
| `--seed 7` | Repeat a random placement. The center can reach the boundary, so a wing may overhang. |
| `--inward` | For sampled positions only, aim the dock toward the pad center for comparison. |
| `--sweep 1000` | Count feasible targets and reverse corridors for the same centers with random and inward-facing headings. This skips physics. |
| `--edge 0` through `--edge 3` | Place the aircraft center on an edge between successive survey points with random yaw. |
| `--vision-stride 2` | Detect tags at 5 Hz while driving at 10 Hz. The level-camera fixture crops the middle third vertically without shrinking the tags. |
| `--drop 6 6.5` | Withhold camera fixes for that interval in seconds, while continuing to measure the wheels and gyro. |

The [server](gazebo.py) runs the original force-driven front wheels and passive rear wheels. Each step consumes measured wheel rotation quantized to encoder ticks and the mean gyro rate. The [C++ pilot](../../payload_controller/components/payload/parking.cpp) sends shaft speeds to the same PWM and motor torque code as firmware SITL. Ground truth scores the commanded run. The world advances in paused steps, so a successful run says nothing about wall-clock deadlines on a Pi. See the [flight hardware boundary](../../ros_ws/src/sae/payload/README.md#parking-controller) and [test evidence](../../records/payload-behavior-map.md#closed-loop-parking).

## Standard lens camera trials

Use [the autonomy results](../../records/payload-autonomy.md) to interpret these runs. Start with the [Linux setup](#closed-loop-delivery) above. The earlier `autopark.py` and `exchange.py` examples use the wide camera. Pass `--tracked` to [camera_rate.py](camera_rate.py) for the standard forward camera used by the companion. This setting changes the steering and tag observations during delivery. It does not change the Gazebo wheel model into a tracked vehicle.

The standard camera trial applies the automatic controller's pad support check before starting Gazebo. An unsupported pose produces a zero-duration plan hold. To study visibility on a fixed level fixture at the edge, explicitly add `--unsupported-camera-test`. Such a run measures the rover alone and cannot supply the previous parking file for a new trial. In the [camera table](data/gazebo.csv), filter out `camera_stress_only` for scenarios with full modeled support.

### Watch two consecutive landings

Open `dist/mission.html` locally to see the time budget, add measured durations and compare winds. **Play baseline exchange** opens the first camera recording. Below the clock, **Next landing** shows that delivery's parked rover returning after another landing. **Dock rotated 33°** is a separate camera stress test using the horizontal pose of a rejected touchdown. Each recording has a [Foxglove file](#two-landing-exchange) alongside it. Use **Park**, **Return** and **Final stop** in a replay to inspect the camera and pose at each step.

To rebuild the worksheet from the compact [data](data), run `uv run --no-project --with numpy analysis/delivery-replay/study.py` from the checkout root. It includes playback links for recordings present when built. The HTML and MCAP files, individual images and traces are local outputs. To recreate the recordings, use new output directories and the activated environment from above.

```bash
cd analysis/delivery-replay
run_trial() { uv run --active --no-project python "$@"; }
run_trial camera_rate.py --pose -0.05037 -0.01533 -86.667 --camera v2 --width 1280 \
  --phase-ms 25 --delay-ms 50 --tracked --fps 10 --record --out dist/cpu/v2-replay
run_trial proof.py dist/cpu/v2-replay --out dist/apollo
run_trial camera_rate.py --pose -0.0493443 -0.0159214 -87.0198225 --camera v2 --width 800 \
  --workload data/v2-mid-cost.csv --mips 750 --phase-ms 75 --delay-ms 15 --tracked --fps 15 \
  --previous dist/cpu/v2-replay --record --out dist/next/v2-7
run_trial proof.py dist/next/v2-7 --out dist/return

run_trial camera_rate.py --pose -0.05037 -0.01533 -86.667 --camera v3 --width 800 \
  --phase-ms 25 --delay-ms 50 --tracked --fps 10 --record --out dist/cpu/v3-mid
run_trial camera_rate.py --pose -0.0363001 0.0483136 -53.7703955 --camera v3 --width 800 \
  --workload data/v3-mid-cost.csv --mips 750 --phase-ms 25 --delay-ms 15 --tracked --fps 15 \
  --previous dist/cpu/v3-mid --record --out dist/next/v3-22
run_trial proof.py dist/next/v3-22 --out dist/angled
run_trial study.py
```

`--pose` takes east and north in metres from the surveyed center and counterclockwise yaw from east in degrees. The dock faces aircraft −X. `--previous` imports the earlier rover's own saved record and exchanges their roles. Only the simulator knows its true parked position. A trial starts after lowering, with a level stationary aircraft and synthetic fixed RTK. [The exporter](proof.py) checks the MCAP topics against the run. Lossless images correspond to consumed detector inputs. The trace separately records all shutter times, including images skipped by the worker.

### Test camera latency and compute

* Use `--camera v2` or `v3` with `--width 800` for 800 × 600 or 800 × 450. The [lens models](camera_rate.py) use nominal horizontal angles of 62.2° and 66°. Fit the actual crop, distortion, focus, height and orientation before using field measurements. The real detector uses [the same crop](../../ros_ws/src/sae/payload/payload/tag_image.py).
* Vary `--fps`, `--phase-ms` and `--delay-ms` independently. Exposure rate, control offset in a 100 ms cycle and transport time have different effects. The [worker](worker.py) models one busy detector and one waiting frame, replacing older pending frames. With no workload, delay is the total modeled latency. With a workload, add its phase-dependent processing time. Use `--drop 6 6.5 --drop-leg delivery` to suppress tag fixes while the camera keeps reporting.
* Inspect `result.json` and `trace.csv` for age at the control tick, dropped frames, tag IDs, position fixes and stop reasons. A successful Gazebo drive does not test the preflight gate. [ROS tests](../../ci/test_payload_ros.py) separately exercise the live gate and handoff. The Gazebo pilot receives wheel counts, gyro, camera detections and aircraft telemetry. [Scoring](exchange.py) sees the pose after each command.
* On a Pi with Linux, copy the checkout and the recorded run folder including its saved records and `camera.zip`. Use g++ and the Python packages above. Gazebo is unnecessary for [one-core replay](compute.py). Run `run_trial compute.py dist/next/v2-7 --out dist/board-timing`. Review the command and phase differences, peak RSS and latency percentiles, then test the actual camera, transports and other tasks on the board. Recorded replay excludes capture, ROS transport and motor electronics.

`run_trial schedule.py` rebuilds [the clock sweep](data/schedule.csv) from the compact instruction traces. It charges detector and pilot costs together on one worker. The Gazebo workload option charges detector cost only. Both extrapolate a specified sustained instruction rate. [QEMU](https://www.qemu.org/docs/master/devel/tcg-icount.html) counts instructions without modeling Pi cycles, caches or throttling.

In the worksheet, select the assumed worker speed under **Camera rate and Pi 4B workload**. The [schedule](schedule.py) counts a vision pass and a pilot tick per incoming image. Mean spare is the fraction of this worker's instruction budget left at the requested input rate, before any frames are skipped. Spare at P95 subtracts the nearest-rank 95th percentile processing time from one frame period. Both exclude other processes and the external 15 ms delay. The usable frame test includes that delay and checks 20 different offsets.

To refresh instruction traces, build [the counter](arm_counter.c) with `cc -std=c11 -shared -fPIC -O2 -I "$QEMU_SOURCE/include/qemu" arm_counter.c -o counter.so` against a plugin-enabled QEMU 8.2.2. Use a Linux AArch64 Python 3.12 guest with the same dependencies and the [native library](../../ros_ws/src/sae/payload/README.md#companion-integration) built for Cortex-A72. These trials used `-O2 -mcpu=cortex-a72` for the pilot and an optimized AprilTag build from pupil-apriltags 1.0.4.post11. Set guest library and Python paths for that sysroot.

```bash
name=v2-mid
counts="$PWD/dist/cpu/$name-counts.csv"
run_trial compute.py "dist/cpu/$name" --out "dist/cpu/$name-host"
qemu-aarch64 -cpu cortex-a72 -L "$SYSROOT" -plugin "$PWD/counter.so,out=$counts" \
  -E OPENBLAS_NUM_THREADS=1 -E OMP_NUM_THREADS=1 "$ARM_PYTHON" -B compute.py \
  "dist/cpu/$name" --library "$ARM_LIBRARY" --counts "$counts" --out "dist/cpu/$name-arm"
```

Use the corresponding inputs in [the camera runs](data/gazebo.csv) for each CPU trial. After repeating the pairs, `run_trial schedule.py --collect` imports the raw costs.

### Check the camera mount from photos

[Mount fitting](mount.py) is offline. It estimates the camera position and yaw, pitch and roll from independently measured, stationary rover poses. It never writes ROS parameters or marks a calibration verified.

1. With drive power isolated, measure the loaded base height and the rover base pose relative to the landed aircraft. Keep the airframe supported as in the tag map. Use [the map axes and angle signs](../../ros_ws/src/sae/payload/README.md#calibration). Photograph the actual tags from several distances and both sides with fixed focus, calibrated intrinsics and the same image size and crop used for driving.
2. Create a JSON file with `image_size` [width, height], the row-major nine-value `k`, OpenCV distortion vector `d`, `base_height_m` and a `samples` array. A sample looks like `{"image":"dock.png","pose":[-0.28,0.0,0.0],"use":"dock"}`. Poses use [x m, y m, yaw rad] and image paths are relative to the JSON. Give at least three distinct poses `"use":"fit"` with more than one tag ID overall. Include separate unused photos for `dock` and `park`.
3. Run `run_trial mount.py --measurements measurements.json`. The solver expresses all tag corners in the rover base frame and solves a single camera transform. A corner discrepancy over 3 px or missing required observations in the operating crop rejects the fit. Check residuals, scale, agreement with mechanical measurements and held-out fits. Remeasure after any geometry, focus or camera mode change.
4. Put verified parameters through the [read-only camera check](../../ros_ws/src/sae/payload/README.md#camera-check-on-the-pi). A low fit error alone cannot establish the physical stop tolerance or resolve a systematic error in the printed map.


To check both simulated lenses, first make the [two landing recordings](#watch-two-consecutive-landings) above. Add the matching 800 px views and fit each lens separately.

```bash
run_trial camera_rate.py --pose -0.05037 -0.01533 -86.667 --camera v2 --width 800 \
  --phase-ms 25 --delay-ms 50 --tracked --fps 10 --record --out dist/cpu/v2-mid
run_trial camera_rate.py --pose -0.049344299941225245 -0.015921434658721978 -87.019822461237 --camera v3 --width 800 \
  --workload data/v3-mid-cost.csv --mips 750 --phase-ms 75 --delay-ms 15 --tracked --fps 15 \
  --previous dist/cpu/v3-mid --record --out dist/next/v3-7
run_trial mount.py --recordings dist/cpu/v2-mid dist/next/v2-7
run_trial mount.py --recordings dist/cpu/v3-mid dist/next/v3-7
```

This mode uses simulator truth only as a substitute for the tape measure. It fits the first landing's initial dock, parked and initial capture views. It reserves the last docking view and all four views on the next landing for validation.

### Measure the drivetrain

The photo shows tracks. Floor grip changes how far they travel and turn for a given motor rotation. Use [odometry.py](odometry.py) to check whether a single radius, effective track width and pivot position describe both directions on the intended surface. The tool reads measurements offline and never sends a command or enables a drive.

1. Use an instrumented test fixture, the loaded rover and a surface matching the pad. Keep clear of the aircraft. Follow [the hardware checks](../../ros_ws/src/sae/payload/README.md#before-powering-a-drivetrain) before any powered test. Measure encoder counts per output revolution. Use wheel counts after the gearbox and include the decoder multiplier. Confirm both sides report positive motion going forward.
2. Copy the columns in [the synthetic example](data/synthetic-tracks.csv). Each row covers one motion between two stationary poses. Supply signed left and right count differences, externally measured base displacement in the initial forward and left axes [m], external heading change [rad] positive left, duration [s] and the integral of the gyro yaw rate [rad] over that same interval. Use the same base origin as the camera fit. An endpoint inferred from encoders cannot validate the encoders.
3. Mark straight runs in both directions and pivots both ways as `fit`. Use turns of 0.6 rad to less than π, keep straight runs below 0.10 rad and hold the curvature steady. Reserve separate straight, pivot and mixed-arc runs for `check`. Repeat over expected load and traction. Measure again if the pivot shifts with direction or speed.
4. Replace the filename and ticks per turn below with measurements. The example is synthetic. The tool estimates travel along the mid-heading, turn per count difference and the axle offset perpendicular to that travel. It checks all rows against 20 mm, 0.10 rad and 0.008 rad/s mean gyro discrepancy. These are screening values from the docking model and bias sweep. Check each reported value against physical measurements before using the corresponding ROS parameter. A failed fit calls for checking the signs, clock, slip and constant-curvature assumption.

```bash
run_trial odometry.py data/synthetic-tracks.csv --ticks-per-turn 617
```

To reproduce the sensitivity test with the flight file from [the placement sweep](#test-many-landing-poses), hold the simulated plant fixed and vary only the controller's geometry. The synthetic input is a 15.5 mm effective radius, 170 mm effective track, 8 mm forward pivot and 617 ticks per turn. The last command uses the fitted values rounded to the synthetic inputs.

```bash
flight=../../../advanced-sitl/testing/simulations/2026-12-28-apollo-dlz/data/flight-metrics.json
opts=(--flight-metrics "$flight" --camera v3 --width 960 --noise --position-bias 0.02
      --heading-error 2 --fallback-gap 0.65 --plant-geometry 0.0155 0.17 0.008 617)
run_trial projected.py "${opts[@]}" --out dist/projected/unmeasured-tracks
run_trial projected.py "${opts[@]}" --pilot-geometry 0.0155 0.17 0.008 617 \
  --out dist/projected/measured-tracks
```

Choose either **Track model** option in `dist/mission.html` to compare the same landing and waiting corner. This test models average turning response with wheel scale errors. It omits changing slip, track deformation and the loaded braking distance.

### Test many landing poses

The faster [projection test](projected.py) projects mapped tag corners and applies the same estimator, planner and drive law with a simplified drivetrain. It omits pixel detection, lighting, contact physics and the live permission checks. The support and route checks may reject a case before either rover moves. With `--chain`, a previous simulated delivery produces the waiting rover's record. Otherwise the waiting rover starts near a specified corner.

```bash
flight=../../../advanced-sitl/testing/simulations/2026-12-28-apollo-dlz/data/flight-metrics.json
run_trial projected.py --flight-metrics "$flight" --camera v3 --width 960 --noise \
  --position-bias 0.02 --heading-error 2 --fallback-gap 0.65 --out dist/projected/rtk-flight
run_trial projected.py --count 256 --extent 1.2192 --camera v3 --width 960 --noise \
  --position-bias 0.02 --heading-error 2 --fallback-gap 0.65 --out dist/projected/rtk-wide
run_trial heading.py --cycle-corners > dist/headings.json
```

The [orientation comparison](data/headings.json) tests planner feasibility and estimated support only. The [projection table](data/projections.csv) identifies each trial by settings and seed. `--noise` adds 0.30 px corner noise, 3.5% independent tag omission, encoder scale errors up to 2.5% per side, gyro bias up to 0.008 rad/s and a random frame phase. It also perturbs release by up to 8 mm longitudinally, 20 mm laterally and 0.05 rad in yaw, and disturbs the waiting rover by up to 25 mm per axis and 0.08 rad. Position bias and heading error are separate inputs. These are sensitivity tests pending calibration.

After reproducing **all** local study series, `run_trial study.py --collect "$flight"` refreshes the CSVs and worksheet. Use plain `run_trial study.py` to keep the supplied measurements when running just a subset.

## Two-landing exchange

Use the [same Linux environment](#closed-loop-delivery) for these commands. Run from the checkout root. Pick fresh output directories each time.

```bash
demo=analysis/delivery-replay
uv run --active --no-project python "$demo/autopark.py" \
  --pose 0.05 -0.04 0 --vision-stride 2 --export "$demo/dist/two-landings/first-landing"
uv run --active --no-project python "$demo/exchange.py" \
  --pose -0.2 0.09 155 --new-id 1 --parked "$demo/dist/two-landings/first-landing/parked.json" \
  --offset 0.015 -0.015 5 --export "$demo/dist/two-landings/return-to-spar"
```

1. The first landing parks rover 0 and records its position and heading.
2. The aircraft lands again at a different location and yaw. Rover 1 is on the ground close to tag 21. The simulation shifts rover 0 by +15 mm east, −15 mm north and +5° relative to its saved pose. The pilot gets the file, never that perturbation.
3. Rover 1 backs away and parks with a clear return route. Only after it stops and saves does rover 0 drive. It reacquires the aircraft, routes around the wing as needed and aligns with the same release pose. Both bodies stay in the same Gazebo world throughout the exchange.

Open **`dist/two-landings/return-to-spar/exchange.html`** locally. Use **Park**, **Return** and **Final stop** to jump between stages. The blue line is the path measured in Gazebo. Orange dots show the estimator. The gray disk is the stationary rover. The view switches cameras at the handoff. Space toggles playback and the arrow keys step through frames.

In **Foxglove**, open `exchange.mcap` as a local file. Use separate Image panels for `/dlz/overview` and `/rover/camera`, then enable `/rover/tags` as annotations on the camera. Add a Raw Messages or Plot panel for `/exchange` and inspect `leg`, `phase`, `used_tags`, `target_distance_m`, `fused_error_mm` and wheel speeds. The exporter reads the MCAP back, validates CRCs and compares every message with its input.

`samples.csv` contains the active rover's telemetry. `summary.json` contains the initial route, clearances and final errors. The route can change on visual reacquisition. `parked.json` is the newly delivered rover's simulated record. Use it with a different `--new-id` for a further landing. The replay includes no winch operation.

### Repeat a difficult landing

```bash
run_exchange() { uv run --active --no-project python analysis/delivery-replay/exchange.py "$@"; }
run_exchange --pose 0 0 180 --offset 0.015 -0.015 5
run_exchange --pose 1.2192 0 0
run_exchange --pose -1.2192 0 180
run_exchange --pose 0.96 0.05 63.6 --offset 0.02 -0.01 4.6
run_exchange --pose 0 0 0 --drop-leg delivery --drop 6 6.5
```

If you omit `--parked`, the waiting rover starts from a labeled test fixture near the northwest corner. Override it with `--waiting EAST NORTH HEADING_DEG`. Coordinate and angle conventions match the delivery flags. The exchange defaults to a centered landing for repeatability. Use `--seed N` for a random placement or `--pose` for a specific landing. The exchange uses a 10 Hz wheel loop and 5 Hz camera detections by default. `--drop` times are relative to the start of the selected leg. `--range-m` and `--capture-range-m` set the two preflight range gates.

For a custom `--survey`, the default waiting position is three quarters of the way from the center to the most northwesterly corner, facing the center. `--offset E N YAW_DEG` moves that rover relative to its saved pose. `--release-offset X Y YAW_DEG` moves the newly released rover in aircraft axes, in metres and degrees. It defaults to `0 0.018 0`. The pilot receives neither offset.

These negative cases should exit with status 2, with no successful exchange export.

```bash
run_exchange --pose -1.2192 0 0
run_exchange --pose 0 0 0 --drop-leg delivery --drop 0 5
run_exchange --pose 0 0 0 --drop-leg capture --drop 0 15
```

### Check more placements

```bash
uv run --active --no-project python ci/test_payload_capture.py --sweep 1000
uv run --active --no-project python ci/test_payload_capture.py --sweep 1000 --perturbed
uv run --active --no-project python ci/test_payload_capture.py --sweep 1000 --perturbed --chain
```

The sweep uses the native pilot, synthetic observations and a simple differential-drive model. The same seeds give the same launch errors. Even seeds use a random yaw. Odd seeds aim the dock inward with up to 0.25 rad of error. The perturbed run adds up to 1.5% wheel-scale error per wheel, 0.008 rad/s gyro bias, 5 mm per-axis and 0.01 rad tag noise, and 3% random frame loss. Each trial either verifies clearance and final tolerances, reports the phase and reason for a hold, or fails the run on a violated assertion. This checks steering logic. Use Gazebo to check actual image visibility and wheel dynamics.

The first two commands start each trial with a northwest fixture. The third swaps the rover IDs after each completed exchange. On the next landing, the controller receives the previous parking JSON. The test plant starts the waiting rover at its actual previous stop and checks the gap between the two physical positions. A blocked plan preserves the stored position. A hold after release resets the fixture because recovery requires intervention.

See the [evidence and limitations](../../records/payload-behavior-map.md#two-rover-exchange) and [companion guide](../../ros_ws/src/sae/payload/README.md#capture-handoff) for the ROS exchange.

## Scripted camera baseline

The rover backs away from the dock, turns and stops near a corner. The test checks whether the camera and aircraft telemetry can locate the parked rover. The drive follows a script.

![Rover camera, decoded tags and overhead view at the final stop](../../records/assets/delivery-corner.png)

### Review without Gazebo

Open [the recorded samples](samples.csv) and compare the final row with the screenshot. The rover sees 21, 22 and 26. Only 21 and 26 pass the filters for the saved fix. A blank estimate means the recorder rejected that frame. To see why, check the `rejection` column.

To play the full recording, [generate the local files](#reproduce) first. The HTML and MCAP are generated together and stay out of git.

Select **View docked STL** to compare the payload mount and landing gear. The drive begins after release. **Seen** lists decoded IDs. **Used** lists the tags that contributed to an accepted position, also recorded as `used_tags` in the MCAP and CSV. The [mounting layout](../../records/payload-modifications.md#aircraft-scene) defines left and right from the payload side.

Open `dist/delivery.html` in a browser and press **Play**. The overhead diagram shows the simulated rover path in blue and the tag estimates in orange. The gray circle marks the previous straight stop. Select **Lost fix** to inspect the turn. The two charts show horizontal distance to tag 21 and horizontal position error. Gray shading marks the wait for the first fix.

## Foxglove

Open `dist/delivery.mcap` as a local file. Add an Image panel for **`/dlz/overview`** and a second one for `/rover/camera` with `/rover/tags` enabled as annotations. Plot `/delivery.plane_gap_m` and `/delivery.edge_gap_m` for clearances. Plot `/delivery.error_mm` separately. MCAP timestamps use the Gazebo clock and the browser starts at the first camera frame.

See [samples.csv](samples.csv) for all frames, including rejected ones. Missing estimates stay blank. The final frame marks an explicit park request. The resulting `dist/parked.json` contains simulated coordinates and must stay out of the flight system.

## What the scripted test measures

The rover starts on the ground, 18 mm off the centerline. A temporary copy of the prototype uses Gazebo's DiffDrive plugin on all four wheels and records the camera at 10 Hz. [The script](capture.sh) reverses straight, arcs toward the northwest and continues diagonally before stopping. Gazebo computes the motion and renders the wrapped aircraft.

The overhead diagram assumes an 8 ft square centered on the aircraft, with east along +X and north along +Y. The DLZ is a scoring overlay. The rover cannot detect that boundary. [Parking checks](parking.py) use a 100 mm disk around the base and a 290 by 850 mm rectangle enclosing the projected frame and wrap. The checks exclude propeller wash, tether sweep and landing uncertainty. Recheck the envelopes if the geometry changes.

The example target lies 0.95 m west and 0.95 m north of center. Each recorded physics pose must keep the rover disk clear of the aircraft and 120 mm inside the pad. The final estimated and simulated positions must both be within 90 mm of the goal and leave 0.80 m to the aircraft envelope. These are simulation acceptance criteria. Field use needs a measured DLZ frame, landing pose and a controller that handles gaps in the visual fix.

[The replay script](replay.py) detects tag36h11 corners in the raw RGB frames with pupil-apriltags. It runs [the delivery estimator](../../ros_ws/src/sae/payload/payload/delivery.py) offline using Gazebo camera intrinsics. It supplies a synthetic RTK fixed position, nose-up attitude and antenna offset. Only the scoring step reads rover ground truth. It interpolates the simulator poses at camera timestamps, uses the SDF spar position and projects the expected location with GeographicLib. The error is the WGS84 distance between that point and the estimate.

This tests the visual position calculation and parking save under ideal conditions. It excludes the physical handoff, autonomous control, firmware, live ROS transport, real RTK uncertainty and calibration error. See the [behavior record](../../records/payload-behavior-map.md#delivery-coordinates) for the measured outcome.

## Reproduce

Generate the [local aircraft meshes](../../ros_ws/src/sae/payload/README.md) first. From the repository root on Linux with Gazebo Harmonic and uv, run

```bash
run="$(mktemp -d)/capture"
bash analysis/delivery-replay/capture.sh "$run"
uv run --no-project analysis/delivery-replay/replay.py "$run"
```

Allow about 800 MB for temporary camera and pose data. Each capture needs a new directory. The exporter rewrites the sample table and local `dist/` outputs. It reopens the MCAP, checks the message contents against every input frame and verifies the final parked coordinates. The replay files are generated locally and excluded from git.
