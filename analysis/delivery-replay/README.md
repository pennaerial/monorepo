# Payload delivery and capture in Gazebo

Start with [closed-loop delivery](#closed-loop-delivery) to set up Gazebo. For the current forward camera, playback and mission clock, use the [standard lens camera trials](#standard-lens-camera-trials). The [two-landing exchange](#two-landing-exchange) retains the earlier wide-camera comparison.

## Offline landing planner

Open `dist/landing-lab.html` in a browser. Share that file alone. The map runs the rover's C++ planner offline as WebAssembly. It needs no videos, server or network connection.

1. Start with **North · direct pickup**. Choose **Play plan** to see A reverse away while B waits. Once A parks, only B drives. Both paths stay visible throughout the preview and Gazebo replay, even where they overlap. Use **1 · Deliver A** or **2 · Capture B** to jump to the start of either stage. Each moving rover must clear the other rover’s stationary footprint.
2. Compare **North · keep A at the old stop**. This is a capture-only test with A already parked. B bends around it. For any exchange, **Test B with A parked here** lets you change A’s stop without moving the plane or B. **Crossing paths · A first** shows both rovers using the same ground at different times.
3. Drag the aircraft or enter east, north and dock bearing. The bearing points out from tag 21, clockwise from north. Try **South · 150°** or **North rim · pass A**. In **South rim · 14 mm final approach**, B starts its last straight with less than 5 mm to the edge. The shaded strip includes the rover radius and an extra 0.12 m that either drive may use. A can also park there. The physical boundary still applies to the full rover.
4. **Test pickup from this target** puts the planned stop into a new capture scenario. To keep a stop across landings, play or scrub through A’s finish, then choose **Use for pickup** or **Next exchange**. The latter makes that stop the waiting position for B. It remains fixed while you change the aircraft position. **Plan** stores the target. **Gazebo** uses the rover’s saved estimate when the recording has one. Both use east and north from the center of this pad. The page keeps one stop in local browser storage or in this tab if storage is blocked. Resetting the view leaves the stop alone. **Clear** removes the saved stop. No hardware record is created.
5. **Play plan** follows geometry at an illustrative speed. For a matching Gazebo run, select the camera and use **Play** under the map. Scrub in 100 ms increments to compare the measured trajectory with the estimate. **Plan only** clears the replay. Changing the aircraft pose, waiting position or A’s stop clears any recording that no longer matches.
6. **A only** means A has a route while B is blocked. B stays where it started. **Hold** means the active rover has no checked route. **Check support** flags a possible aircraft overhang while still showing the rover routes. The map starts after lowering and assumes a stationary, level aircraft. **Drive stopped** means every matching simulation stopped early. Check the reason before using a route. Only a completed exchange contributes a measured exchange time to the clock.

When you drag the aircraft, the path updates first. Green arcs mark headings with complete plans. Blue marks delivery without capture. The dial checks every whole degree. **Random landing** samples the entire pad and a full turn once per click, including releases outside the pad. A suggestion tries to leave a little margin for yaw error. It prefers a heading where the route also works 1° and 2° either way. If only a narrower opening exists, the button still offers it. The sweep holds the aircraft center and waiting rover fixed.

Blue follows the sampled reverse path. White dots mark turns and orange joins capture waypoints. A green result verifies geometry only. Amber marks a close stop or a tight route. These need particular care with the actual footprint, axle offset, camera mount and control lag. The real controller steers from wheel, gyro and camera feedback and checks the measured stop before capture. A close stop still needs measured tether, airframe and takeoff clearance.

Build the file from the repository root after changing the [planner](../../payload_controller/components/payload/routes.cpp) or [page](landing-lab.template.html). Only the builder needs Python, uv and the pinned Zig package.

```bash
uv run --no-project analysis/delivery-replay/landing_lab.py
```

For an optional check of the built page, use Node with Playwright and Chromium. The [page test](landing_page.cjs) opens the file offline at two viewport sizes, checks every recorded endpoint and the replay controls, tests the handoff and checks the closest approach along every segment of each displayed route. It draws corners and arbitrary waiting positions along the perimeter. For each exchange it checks B's path again with A fixed at its planned stop and at displacements of 15, 45 and 80 mm. A target shift can block the approach. An exact handoff must always keep a route for a complete exchange. The full-pad and edge checks count the other outcomes separately, including independent deliveries, initial overlap with B and releases that put A’s rim outside the pad. The optional final argument sets the number of placements. Omit it for a faster check. These tools are only for testing.

```bash
cd analysis/delivery-replay
npm install --prefix dist/browser --no-save playwright
dist/browser/node_modules/.bin/playwright install chromium
NODE_PATH="$PWD/dist/browser/node_modules" node landing_page.cjs dist/landing-lab.html 12000
```

Set `CHROME_BIN` to a local browser executable to use that instead of downloading Chromium. To compare against the earlier offline page, add its path after the placement count. The check replays the same 3,000 landings on each page and reports any previously valid route lost. For blocked exchanges and edge stops it counts alternatives at the same center that also work for all integer offsets up to 0°, 2° and 5°. Run the next section from the repository root.

### Repeat the sequential exchange examples

Run from the repository root using the [simulation environment](#closed-loop-delivery). The southern example uses the supplied coordinates. The other two are estimates from the map images. For each lens, the command tests all combinations of 0 and ±0.05 ft along each axis and 0 and ±2° in heading. It runs the detector on projected tag images, including noise. The separate Gazebo runs below use the moving camera and wheel physics.

```bash
for lens in v2 v3; do
    uv run --no-project analysis/delivery-replay/projected.py \
        --near 0.96 -1.93 150 --near 0.96 1.50 356 --near 2.20 2.50 357 --corner nw \
        --width 800 --fps 10 --noise --render-tags --camera "$lens" \
        --out "analysis/delivery-replay/dist/near-$lens"
done
```

To repeat the two tight exchanges that use the final capture pass, run that loop once for each row. Replace the `--near` and `--corner` arguments with the row and give each run a new output directory. Keep the full input precision for reproducibility.

| Placement in the sweep | Arguments |
|---|---|
| 548 | `--near -2.375085717761733 -2.21025499187332 253.9046241156757 --corner ne` |
| 2270 | `--near -2.505797900826476 -0.564845209721379 259.7449919208884 --corner sw` |

For this test, `--near` takes the page's east and north in feet followed by the dock bearing in degrees. The Gazebo runner uses metres and aircraft yaw in degrees. Convert the bearing with `yaw = -90 - bearing`, wrapped to ±180°. A fixed A is a simulated obstacle only. A stopped elsewhere requires a different capture test.

```bash
for lens in v2 v3; do
    run_camera() {
        uv run --no-project analysis/delivery-replay/camera_rate.py \
            --camera "$lens" --width 800 --phase-ms 25 --delay-ms 50 \
            --tracked --fps 10 --fallback-gap 0.12 "$@"
    }
    out="analysis/delivery-replay/dist"
    run_camera --pose 0.292608 -0.588264 120 --corner nw --out "$out/south-$lens"
    run_camera --pose 0.292608 0.4572 -86 --corner nw --out "$out/north-$lens"
    run_camera --pose 0.292608 0.4572 -86 --corner nw --leg capture \
        --parked-a -0.4973 0.9042 --out "$out/fixed-$lens"
    run_camera --pose 0.67056 0.762 -87 --corner nw --out "$out/rim-$lens"
    run_camera --pose 0.65532 0.77724 -89 --corner nw --out "$out/offset-$lens"
    run_camera --pose 0.158 -0.076 56 --corner sw --out "$out/cross-$lens"
    # Post-release fixtures use the exact dock, with the plane supported independently.
    run_camera --pose 1.124712 -0.01524 -86.7 --post-release --corner nw --out "$out/east-rim-$lens"
    run_camera --pose 1.018032 -0.566928 -19 --post-release --corner nw --out "$out/east-in-$lens"
    run_camera --pose 0.448056 -0.42672 96 --post-release --corner nw --out "$out/south-corner-$lens"
    run_camera --pose -0.50292 0.661416 106 --post-release --corner nw --out "$out/west-corner-$lens"
    run_camera --pose -0.50292 0.661416 45 --post-release --corner nw --out "$out/blocked-b-$lens"
    run_camera --pose -0.798576 0.082296 -28.6 --post-release --corner nw --out "$out/round-fin-$lens"
    run_camera --pose -0.16444604230255352 -0.8542405625635197 117.70332975313067 \
        --corner ne --out "$out/staging-$lens"
done
```

### Check the routes without Gazebo

Use Linux and g++ from the repository root. The first command reproduces the southeast delivery. The next three force delivery detours around a parked rover. The loop exercises early turns and close stops. The final command checks geometry and drives the short single-rover maneuvers.

```bash
check_landing() { uv run --no-project analysis/delivery-replay/landing_check.py "$@"; }
check_landing --runs 16
check_landing --east 0.696778 --north -0.068749 --dock 163.14227 --waiting SE --runs 6
check_landing --east 0.12298 --north -0.71277 --dock 106.9781 --waiting SE --runs 6
check_landing --east 0 --north 0.48 --dock 318.66221 --waiting NW --runs 6
# Measure the effect of a waiting rover roughly 85 to 89 mm from its recorded position.
check_landing --east 0.02608 --north 0.58924 --dock 153.947 \
  --waiting-enu 0.92949 -0.41619 --waiting-actual 0.882538 -0.487046 --runs 32
check_landing --east -0.255099 --north 0.418231 --dock 141.647129 \
  --waiting-enu 0.896673 -0.441694 --waiting-actual 0.833153 -0.503442 --runs 32
for north in 0.53 0.50 0.44 0.39; do
    check_landing --east 0 --north "$north" --dock 0 --runs 6
done
check_landing --sweep 3000 --short-motion --audit-holds
# Check a very short final straight and a long fin approach with two lenses.
check_landing --sweep 1 --sweep-start 794 --all-motion
check_landing --sweep 1 --sweep-start 847 --all-motion
# Repeat just the long solo approach at placement 1021.
check_landing --sweep 1 --sweep-start 1021 --all-motion
```

For the same unrestricted draws as the offline page test, use the loop below. The `full` sample puts the aircraft center anywhere on the square. The `edge` sample cycles through the four edges. Both keep B northwest and include every pose, even if A would start outside. `--start` and `--count` can reproduce individual rows from the zero-based seed column. Add `--render-tags` to run the detector on synthetic prints. Without it, the pilot sees projected corners.

```bash
for region in full edge; do
    for lens in v2 v3; do
        uv run --no-project analysis/delivery-replay/projected.py \
            --random-pad "$region" --post-release --count 600 \
            --camera "$lens" --width 800 --fps 10 --delay-ms 50 \
            --out "analysis/delivery-replay/dist/random-$region-$lens"
    done
done
```

In `cases.csv`, a saved position has both `saved_east_m` and `saved_north_m`. Count it even if the next stage fails. `stage=capture` with `result=ready` means both drives finished. Check `record_mm` for the error in the saved location and `pad_target_mm` for the distance to the planned stop. A small error in one does not guarantee a small error in the other.

<a id="repeating-the-short-stops"></a>
<details>
<summary>Repeating the short stops</summary>

The [short-stop test](../../records/payload-autonomy.md#ground-motion-checks) selects every `ParkChoice::CLEAR_DOCK` from the 12,000 full-pad and 6,000 edge trials with B northwest. For one draw, set `--random-pad full --start 8341 --count 1` in the loop above, add `--render-tags`, and use a fresh output directory for each camera. These are the zero-based seeds for repeating the comparison after a planner change.

* `full` — 39, 83, 241, 376, 691, 1065, 1281, 1349, 1462, 1719, 1742, 1890, 2080, 2182, 2336, 2382, 2555, 3373, 3878, 4243, 4517, 4690, 4771, 4788, 5041, 5157, 5170, 5331, 5566, 6149, 6196, 6222, 6365, 6515, 6852, 7034, 7037, 7437, 7507, 7650, 8199, 8341, 8459, 8584, 8763, 8797, 9113, 9181, 9389, 9455, 9491, 9558, 9623, 9666, 9812, 9992, 10210, 10359, 10389, 10574, 10636, 10814, 11006, 11217, 11258, 11295, 11380, 11850
* `edge` — 770, 1007, 1327, 2175, 2711, 3386, 4851, 4923

</details>

[These tests](landing_check.py) use metres from the DLZ center and dock degrees clockwise from north. Each single landing uses both standard lenses, an 800 px wide image, 10 frames/s and 50 ms delay. The test projects the print textures onto a neutral image and runs the AprilTag detector. Run zero uses ideal motion. Subsequent runs vary the starting pose, track response, gyro, image corners and visibility. The output separates distance from the parking goal and error in the saved coordinate. With `--waiting` or `--waiting-enu`, it reserves a return route but drives delivery only. The planner sees the recorded coordinates. Only the clearance scorer sees `--waiting-actual`.

The sweep samples positions up to the rotated aircraft support limits. It separates delivery failures at the first turn into footprint overhang at the dock and insufficient reversing room. It cycles the waiting rover through the four corners and assumes an exact stop for the two-rover geometry check. The counts for delivery and capture detours show which plans use intermediate waypoints. One exchange can have both. Omit the motion flags for geometry alone. Use `--all-motion` to drive every planned solo delivery and capture. The same case always uses the same seed, even when split across multiple runs with `--sweep-start`. With `--short-motion`, early turns, close stops and final approaches shorter than 0.15 m run through the [wheel model](projected.py) using noisy projected corners. The [results](../../records/payload-autonomy.md#route-search) separate plans from completed drives.

For each exchange blocked at the initial check of B’s approach, `--audit-holds` runs a separate grid search. It tries the same footprint, edge and wing margins without steering, a camera, or the new rover. A connected grid is a reason to inspect the A* result. Raster rounding and the finite choice of final straights prevent this from proving that a route exists or is impossible.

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

To reproduce the map's starting assumption, use `--post-release`. This places A at the nominal dock on level ground, removes the standard 18 mm lateral placement error and reports the support margin separately. It is useful for testing a wing that hangs beyond the pad. It says nothing about whether the aircraft can land or the winch can lower A there. The [six examples](#repeat-the-sequential-exchange-examples) cover both east-rim cases, two corner choices, a blocked B and a trip around the upper fin. The center for **West · 164°** is estimated from the cropped map. In the blocked case Gazebo checks for passive drift and zero drive commands to B. A successful delivery still writes `parked.json` before B tries to plan. Read the two leg results separately.

For camera checks around the same poses use `projected.py --post-release --render-tags --width 800 --fps 10 --delay-ms 50 --corner nw` with `--camera`, `--out` and one or more `--near` triplets in page coordinates. For example, `--near -2.62 0.27 298.6` covers the west-rim detour and its neighbors. This renders prints and simulates feedback. It cannot test aircraft support, loose lines or real wheel slip.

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

For a planner-only comparison, run the following from the repository root with the same plugin, an AArch64 cross-compiler and a matching guest sysroot. The probe stops on the first discrepancy with the native plan or hold outcome. Each input produces three rows in delivery, capture, exchange order. The counter measures route preparation separately from image processing.

```bash
ac=analysis/delivery-replay
pc=payload_controller/components/payload
mkdir -p "$ac/dist"
uv run --no-project "$ac/landing_check.py" --sweep 3000 --probe-input "$ac/dist/poses.txt"
aarch64-linux-gnu-g++ -std=c++17 -O2 -mcpu=cortex-a72 -DLANDING_PROBE \
  -I"$pc" -Ipayload_controller/components/util "$pc"/{parking,routes,capture}.cpp \
  "$ac/landing_lab.cpp" -o "$ac/dist/landing-probe"
qemu-aarch64 -cpu cortex-a72 -L "$SYSROOT" \
  -plugin "$PWD/$ac/counter.so,out=$PWD/$ac/dist/routes.csv" \
  "$ac/dist/landing-probe" < "$ac/dist/poses.txt" > "$ac/dist/decisions.csv"
wc -l "$ac/dist/"{routes,decisions}.csv
```

To repeat the size check, install the ESP32-S3 Xtensa toolchain and run this in the same shell from the repository root. Read `.su` as the stack used by each function. The complete path also includes callers, library routines and the task runtime. The object files exclude the camera and Linux integration.

```bash
for part in parking capture routes; do
    xtensa-esp32s3-elf-g++ -std=c++17 -Os -fno-exceptions -fno-rtti \
      -ffunction-sections -fdata-sections -fstack-usage \
      -I"$pc" -Ipayload_controller/components/util -c "$pc/$part.cpp" -o "$ac/dist/$part.o"
done
xtensa-esp32s3-elf-size "$ac/dist/"{parking,capture,routes}.o
printf '%s\n' '#include "parking.hpp"' 'unsigned char state[sizeof(parking::Pilot)];' | \
  xtensa-esp32s3-elf-g++ -std=c++17 -Os -fno-exceptions -fno-rtti -I"$pc" \
    -Ipayload_controller/components/util -c -x c++ - -o "$ac/dist/state.o"
xtensa-esp32s3-elf-nm -S --radix=d "$ac/dist/state.o" | grep state
sort -t $'\t' -k2,2nr "$ac/dist/"{parking,capture,routes}.su | head
```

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

The faster [projection test](projected.py) projects mapped tag corners and applies the same estimator, planner and drive law with a simplified drivetrain. The default omits pixel detection. Adding `--render-tags` sends rendered prints through the detector. Both omit realistic lighting, contact physics and the live permission checks. The support and route checks may reject a case before either rover moves. With `--chain`, a previous simulated delivery produces the waiting rover's record. Otherwise the waiting rover starts near a specified corner.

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

To exercise each browser placement with drive and camera errors, use `--lab-sweep`. The waiting rover starts at the matching corner and the returning rover has to navigate around the measured stop. The geometry count assumes a perfect stop. Use `--flight-metrics data/aircraft.csv` for the saved Apollo XI approach poses. Each runs with all four waiting corners, including poses from hard touchdowns. This tests geometry and driving after the landing, with the aircraft assumed stationary. The [flight record](../../records/payload-autonomy.md) distinguishes the accepted landings.

```bash
for lens in v2 v3; do
    run_trial projected.py --lab-sweep --noise --width 800 --camera "$lens" \
      --count 3000 --fps 10 --delay-ms 50 --fallback-gap 0.12 --out "dist/routes/lab-$lens"
    for hz in 10 15; do
        run_trial projected.py --flight-metrics data/aircraft.csv --noise --render-tags \
          --width 800 --camera "$lens" --fps "$hz" --delay-ms 50 \
          --position-bias 0.02 --heading-error 2 --out "dist/routes/site-$lens-$hz"
    done
done
```

### Reproduce the landing stress tests

Run these from `analysis/delivery-replay` using `run_trial` in the activated environment above. Use a fresh output directory each time. Each row of `cases.csv` describes one scheduled exchange, including holds before the second landing's delivery. The camera models share the same seeds. To reproduce a single case, use its CSV seed as the start index with a count of one, the same trial parameters and a new label.

```bash
check_exchange() {
    local label=$1 start=$2 count=$3 rate=$4 bias=$5 degrees=$6 lens
    shift 6
    for lens in v2 v3; do
        run_trial projected.py --supported --noise --width 800 --camera "$lens" \
          --start "$start" --count "$count" --fps "$rate" --delay-ms 50 \
          --position-bias "$bias" --heading-error "$degrees" "$@" \
          --out "dist/routes/$label-$lens"
    done
}
# Repeat the reported two-landing check with independent position and heading errors.
check_exchange handoff 320000 512 15 0.020 2 --chain --prior-supported --fallback-gap 0.12 --lowering-margin 0.052
# New poses with the image detector. Protect both releases against the injected errors.
check_exchange image-handoff 360000 256 15 0.020 2 --chain --prior-supported --render-tags --fallback-gap 0.12 --lowering-margin 0.052
check_exchange near 0 640 10 0.015 1
check_exchange offset 800 480 10 0.020 2
check_exchange chain 1280 360 10 0.015 1 --chain
check_exchange fast 3000 1000 15 0.020 2
check_exchange repeat 5000 1040 15 0.020 2
check_exchange wider 7000 800 10 0.025 2.5
check_exchange drivetrain 8800 360 10 0.015 1 --plant-geometry 0.0164 0.124 0.040 617
run_trial landing_check.py --summarize dist/routes/{near,offset,chain,fast,repeat,wider,drivetrain}-{v2,v3}

check_exchange prior-light 10000 360 10 0.015 1 --chain --prior-supported
check_exchange prior-motion 11000 560 15 0.020 2 --chain --prior-supported
check_exchange prior-wide 12000 360 10 0.025 2.5 --chain --prior-supported
check_exchange prior-stress 13000 1600 10 0.025 2.5 --chain --prior-supported
run_trial landing_check.py --summarize dist/routes/prior-{light,motion,wide,stress}-{v2,v3}

check_exchange validation 20000 1000 15 0.020 2 --chain --prior-supported
run_trial landing_check.py --summarize dist/routes/validation-{v2,v3}

# Pair the first 128 seeds on each lens with a full detector run.
check_exchange corners 20000 128 15 0.020 2 --chain --prior-supported
check_exchange prints 20000 128 15 0.020 2 --chain --prior-supported --render-tags
run_trial landing_check.py --summarize dist/routes/corners-{v2,v3}
run_trial landing_check.py --summarize dist/routes/prints-{v2,v3}

# New pairs with the same error bounds. Compare both methods on identical seeds.
check_exchange fresh 24000 512 15 0.020 2 --chain --prior-supported
check_exchange frames 24000 512 15 0.020 2 --chain --prior-supported --render-tags
run_trial landing_check.py --summarize dist/routes/fresh-{v2,v3}
run_trial landing_check.py --summarize dist/routes/frames-{v2,v3}

# Separate check after developing the stopping adjustment. Keep both camera models.
check_exchange unseen 146000 1024 15 0.020 2 --chain --prior-supported
check_exchange unseen-prints 146000 1024 15 0.020 2 --chain --prior-supported --render-tags
check_exchange last-pixels 242500 1024 15 0.020 2 --chain --prior-supported --render-tags
run_trial landing_check.py --summarize dist/routes/unseen-{v2,v3}
run_trial landing_check.py --summarize dist/routes/unseen-prints-{v2,v3}
run_trial landing_check.py --summarize dist/routes/last-pixels-{v2,v3}
```

For a shorter regression run, use the same `check_exchange` function from the same shell. Each command creates new output folders under `dist/routes/`. They cover a turn after losing sight of the aircraft, a late first range measurement, an oblique final view and a pass beside a parked rover. The score uses the simulated positions. The controller only receives the measurements. A protective stop is a failed mission even when the rover stayed clear.

```bash
check_exchange blind-turn 915 1 10 0.020 2
check_exchange stage-turn 7506 1 10 0.025 2.5
check_exchange corner-turn 146971 1 15 0.020 2 --chain --prior-supported
check_exchange pixel-turn 146971 1 15 0.020 2 --chain --prior-supported --render-tags
check_exchange final-view 12037 1 10 0.025 2.5 --chain --prior-supported
check_exchange late-range 12183 1 10 0.025 2.5 --chain --prior-supported
check_exchange peer-pass 14072 1 10 0.025 2.5 --chain --prior-supported
run_trial landing_check.py --audit-holds --summarize dist/routes/{blind-turn,stage-turn,corner-turn,pixel-turn,final-view,late-range,peer-pass}-{v2,v3}
```

With `--summarize`, `--audit-holds` checks stops at handoff or during return. It uses the true simulated landing pose and removes A. It starts B at the actual prior stop for chains or the nominal corner for fixtures. A noisy fixture can start up to 25 mm away on each aircraft axis. The preferred grid leaves a 145 mm edge margin, a 65 mm wing gap and a 40.5 mm final straight. The tight grid uses the full pad with the rover footprint inside, a 35 mm wing gap and a 14 mm straight. These grids omit pivots, localization error and tag visibility. They cannot authorize motion.

`--supported` draws the true center uniformly within the support rectangle at each random yaw, then shifts the reported center by the specified distance in a random direction and perturbs yaw up to the given limit. A hold at `plan` means the new delivery never started. A `handoff` failure means that the measured park blocked the return. With `--chain` the waiting rover has driven and saved its actual position on a prior landing near the center. Adding `--prior-supported` lets that first aircraft land anywhere the supports fit, independently of the second. A `prior` result means the first delivery failed or could never start. Count it separately from the second landing. The scorer samples ground truth at 100 ms, with extra 25 ms samples near a boundary, and fails the command on a detected clearance violation or false arrival.

**How to reproduce the release overhang.** The nominal drive tests leave `--lowering-margin` at zero to isolate the route. In `handoff` and `image-handoff`, 52 mm covers the modeled error at the dock. Add the 20 mm aircraft position bias, the shift from a 2° heading error at 280 mm radius (9.77 mm) and the diagonal of the ±8 mm by ±20 mm release offsets (21.5 mm). Round up. The allowance applies to A before lowering and to B's earlier delivery. It has no effect on the rest of either path. It assumes exact corners, camera mount, antenna offset and rover dimensions. Set the real [lowering allowance](../../ros_ws/src/sae/payload/README.md#automatic-release-and-capture-checks) from measurements.

To see the failure, repeat `image-handoff` under a new label with start 360101, count 1 and `--lowering-margin 0`. Expect a nonzero exit because the footprint already overhangs the edge in the first sample. At 0.052 m the simulated gate should reject the second release during planning. To repeat the corresponding projected-corner failure, use `handoff` with start 320474, count 1 and `--lowering-margin 0`. Use a separate output label for each run.

Use `validation` and `fresh` as regression tests. They exposed a narrow capture passage and two borderline parking stops during development. The smaller `prints` check repeats a subset of `validation`. To replay the parking stops with both cameras, run `check_exchange stop 24033 1 15 0.020 2 --chain --prior-supported --render-tags` and repeat with a fresh label and seed `24113`. The `unseen` cases use a different seed range selected after those fixes. By default the estimator sees noisy projected corners. With `--render-tags`, the simulator draws the print textures onto an image at the shutter time and runs the same AprilTag detector used by the camera node. Each rover still drives on its own estimate. Match rows by seed and camera. The two drives can diverge once their observations differ. These synthetic images omit glare, vibration, terrain, prop wash and exposure effects. Processing time on the host does not change the simulated delay.

The summary counts an A* detour when the initial plan for a drive contains more than one waypoint. The straight reverse out of the dock and the final alignment to tag 21 are separate from that count. A detour means the chosen path includes intermediate turns. A different parking spot or approach distance might still have allowed a straight route.

Compare three measurements on completed exchanges.

* `park_mm` measures final tracking error relative to the commanded point in the aircraft frame.
* `pad_target_mm` measures where the rover really stopped relative to the intended surveyed point. It includes aircraft reporting error. For corners the summary also gives both center-to-edge distances in mm.
* `record_mm` measures error in the saved position relative to the true stop. A good record can describe a missed target accurately.

For the actual simulator with a moving camera, use [camera_rate.py](camera_rate.py). It reads center offsets in metres and aircraft yaw in degrees, equal to −90° minus the displayed dock bearing, wrapped to ±180°. The screenshot estimate uses the northwest waiting corner. The exchange trials run delivery and capture in sequence.

```bash
check_gazebo() {
    local name=$1
    shift
    run_trial camera_rate.py --width 800 --phase-ms 25 --delay-ms 50 --tracked --fps 10 \
      --out "dist/routes/$name" "$@"
}
for lens in v2 v3; do
    check_gazebo "southeast-$lens" --pose 0.692 -0.965 -86.667 --corner nw --camera "$lens" --record
done
check_gazebo detour-s --pose 0.12298 -0.71277 163.0219 --corner se --camera v3
check_gazebo detour-e --pose 0.696778 -0.068749 106.85773 --corner se --camera v2
check_gazebo detour-n --pose 0 0.48 -48.66221 --corner nw --camera v3
check_gazebo rear-strip --pose -0.62956 0.57153 90.519 --corner nw --camera v3
check_gazebo side --pose -0.3929 -0.5673 107.831 --corner se --camera v2
check_gazebo short --pose -0.03070284 0.52546947 -73.23657 --corner sw --camera v3
check_gazebo tight-straight --pose -0.280723 0.380442 -66.76182 --corner nw --camera v2
check_gazebo tight-turns --pose 0.109858 0.497521 -111.16287 --corner nw --camera v3
for heading in 9 7 11 12 13 15 17; do
    check_gazebo "heading-$heading" --pose 0.109858 0.497521 "$((-90-heading))" --corner nw --camera v3
done
for lens in v2 v3; do
    check_gazebo "early-$lens" --pose -0.3929 -0.5673 107.831 --corner se \
      --camera "$lens" --drop-leg delivery --drop 6.0 6.6
done
```

Run the additional examples below in the same shell to refresh the [moving-camera measurements](data/landing-trials.json) used in the offline page. The first two `return` cases carry the measured southeast stop to the next landing. The `far` cases start the waiting rover about 2.39 m from the aircraft. Use a fresh folder for each result. The `short-` set includes incomplete returns. A drive that enters a hold should still produce a trace and `result.json`. A missing output indicates an incomplete test.

```bash
for lens in v2 v3; do
    check_gazebo "return-$lens" --pose -0.776 -0.776 -135 --camera "$lens" \
      --previous "dist/routes/southeast-$lens"
    check_gazebo "far-$lens" --pose 0.776 0.776 45 --corner sw --camera "$lens"
    check_gazebo "solo-$lens" --pose 0.692 -0.965 -86.667 --leg delivery --solo --camera "$lens"
done
check_gazebo apollo --pose -0.05037 -0.01533 -86.667 --corner nw --camera v2
check_gazebo center --pose 0 0 -90 --corner nw --camera v2
check_gazebo angled --pose -0.0363001 0.0483136 -53.7703955 --corner ne --camera v3
check_gazebo fin --pose -0.15 -0.444 122.3 --corner nw --camera v2
check_gazebo tight --pose 0.208 0.176 -114.13 --corner ne --camera v3
check_gazebo close --pose 0 0.53 -90 --leg delivery --solo --camera v2
check_gazebo early-turn --pose 0.682 0.6165 136.1 --leg delivery --solo --camera v3
check_gazebo short-final --pose 0 0.52 -90 --leg capture --solo --corner nw --camera v2

# Sweep indices include short exits, narrow gaps and edge targets.
# Waiting coordinates are absolute ENU metres. Wait error is a separate
# simulated offset in metres east, metres north and degrees of heading.
for lens in v2 v3; do
    check_gazebo "front-stop-$lens" --pose -0.32827869 0.6852252 -61.7084785733 --leg delivery --solo --camera "$lens"
    check_gazebo "lane-176-$lens" --pose -0.6038800896 0.5585150486 -86.812898833 --corner ne --camera "$lens"
    check_gazebo "lane-7535-$lens" --pose -0.2544358443 -0.6228752577 107.462151228 --corner se --camera "$lens"
    check_gazebo "lane-7174-$lens" --pose 0.3118062437 -0.6163110272 74.315314405 --corner sw --camera "$lens"
    check_gazebo "lane-9427-$lens" --pose 0.5911710070 -0.3981670025 61.072360938 --corner se --camera "$lens"
    check_gazebo "lane-1340-$lens" --pose 0.7439480066 0.3565812323 -137.268779185 --corner ne --camera "$lens" --leg delivery --solo
    check_gazebo "turn-west-$lens" --pose -0.6277190821 -0.6040282996 -16 --corner ne --camera "$lens"
    check_gazebo "lane-88-$lens" --pose -0.6277190821 -0.6040282996 -0.562800709 --corner ne --camera "$lens"
    check_gazebo "lane-5141-$lens" --pose -0.4724492782 0.6496651425 -81.749850875 --corner nw --camera "$lens" --leg capture --solo
    check_gazebo "gap-240-$lens" --pose -0.5592431 0.5285514 -86.0366836 --corner ne --camera "$lens"
    check_gazebo "gap-620-$lens" --pose -0.1511732 0.4926457 -91.0978622 --corner ne --camera "$lens"
    check_gazebo "gap-1122-$lens" --pose 0.1582517 0.5813845 -99.4644018 --leg delivery --solo --camera "$lens"
    check_gazebo "gap-1148-$lens" --pose 0.584614 -0.4973055 88.8705642 --corner ne --camera "$lens"
    check_gazebo "gap-2742-$lens" --pose 0.5557312 -0.5613936 84.9661022 --leg delivery --solo --camera "$lens"
    check_gazebo "gap-2772-$lens" --pose -0.5213122 0.4160633 -3.5091647 --corner ne --camera "$lens"
    check_gazebo "pass-$lens" --pose -0.255099 0.418231 128.352871 --waiting-enu 0.896673 -0.441694 --camera "$lens"
    check_gazebo "offset-$lens" --pose -0.255099 0.418231 128.352871 --waiting-enu 0.896673 -0.441694 --camera "$lens" --wait-error -0.063520 -0.061748 0
    check_gazebo "around-$lens" --pose 0.02608 0.58924 116.053 --waiting-enu 0.92949 -0.41619 --camera "$lens"
    check_gazebo "around-offset-$lens" --pose 0.02608 0.58924 116.053 --waiting-enu 0.92949 -0.41619 --camera "$lens" --wait-error -0.046952 -0.070856 0
    check_gazebo "shortest-$lens" --pose 0 0.5 -90 --leg delivery --solo --camera "$lens"
    check_gazebo "diag-$lens" --pose 0.2200957 0.6862133 -62.22373221 --leg delivery --solo --camera "$lens"
    check_gazebo "other-diag-$lens" --pose 0.5463212 -0.7438805 135.76308294 --leg delivery --solo --camera "$lens"
    check_gazebo "angled-staging-$lens" --pose -0.0325022 0.7140133 -134.90302746 --leg capture --solo --corner ne --camera "$lens"
    check_gazebo "gap-3313-$lens" --pose -0.4560471399152 0.4786749003921 -11.4482986461 --corner nw --camera "$lens"
    check_gazebo "gap-8328-$lens" --pose 0.5357294236199 0.1141284324966 177.85316577181 --corner ne --camera "$lens"
done

check_gazebo_set() {
    local name east north yaw corner leg lens
    local -a options
    while IFS=, read -r name east north yaw corner leg; do
        if [[ $1 == short && $name != short-* || $1 == other && $name == short-* ]]; then continue; fi
        options=()
        if [[ $leg != exchange ]]; then options=(--leg "$leg" --solo); fi
        for lens in v2 v3; do
            check_gazebo "$name-$lens" --pose "$east" "$north" "$yaw" \
              --corner "$corner" --camera "$lens" "${options[@]}" </dev/null || \
              printf 'Check %s\n' "$name-$lens" >&2
        done
    done < <(tr -d '\r' < data/route-stress.csv | tail -n +2)
}
check_gazebo_set short

# Include the outputs of "Repeat the sequential exchange examples" above.
uv run --no-project landing_lab.py --collect \
  dist/routes/short-{247,583,847,979,1527,1618,2212,2262}-{v2,v3} \
  dist/{south,north,rim,offset,cross,fixed,staging}-{v2,v3} \
  dist/{east-rim,east-in,south-corner,west-corner,blocked-b,round-fin}-{v2,v3} \
  dist/routes/{southeast,solo,far,front-stop,turn-west}-{v2,v3} \
  dist/routes/lane-{176,7174,7535,9427,1340,88,5141}-{v2,v3} \
  dist/routes/gap-{240,620,1122,1148,2742,2772,3313,8328}-{v2,v3} \
  dist/routes/{pass,around,shortest,diag,other-diag,angled-staging}-{v2,v3} \
  dist/routes/{apollo,center,angled,fin,tight,close,early-turn,short-final} \
  dist/routes/{detour-s,detour-e,detour-n,rear-strip,side,short,tight-straight,tight-turns,heading-9,heading-7,heading-11,heading-12,heading-13,heading-15,heading-17}
```

`--collect` replaces the example data with the supplied results. It checks the camera, timing, wheel setup, trial type, sequence of 100 ms ticks and the final position of each drive against its score. Omit the option to use the existing data. The page checks the aircraft coordinates, bearing, operation, waiting position, selected parking target and any fixed obstacle before displaying a measurement. Runs with a previous landing, an offset waiting rover, a processor limit or dropped frames have different test conditions and stay separate.

The [builder](landing_lab.py) packs each row of `trace.csv` into `samples` in the order `[east_mm, north_mm, yaw_deg, estimated_east_mm, estimated_north_mm, phase, detected_ids, fix_used]`. Both centers are in the surveyed frame. Yaw is counterclockwise from east. The first `10 × delivery_s` samples are delivery and the remaining ones are capture. This time series lets the page replay the measured path without an image stream. Scores come from the original full-precision simulator positions.

For a Pi workload estimate, use the [AArch64 setup](#test-camera-latency-and-compute) above and the recorded southeast drives. Each second run uses the processing costs measured on its own lens. The assumed throughput is in millions of guest instructions per second. Use a new destination for each replay.

```bash
for lens in v2 v3; do
    name="dist/routes/southeast-$lens"
    counts="$PWD/$name-counts.csv"
    qemu-aarch64 -cpu cortex-a72 -L "$SYSROOT" -plugin "$PWD/counter.so,out=$counts" \
      -E OPENBLAS_NUM_THREADS=1 -E OMP_NUM_THREADS=1 "$ARM_PYTHON" -B compute.py \
      "$name" --library "$ARM_LIBRARY" --counts "$counts" --out "$name-arm"
    check_gazebo "compute-$lens" --pose 0.692 -0.965 -86.667 --corner nw --camera "$lens" \
      --workload "$name-arm/ticks.csv" --mips 750 --fps 15 --delay-ms 15
done
```

### Repeat the harder routes

The [stress cases](data/route-stress.csv) sample tight edges, narrow approaches and oblique views that came up during development. Use the same Bash session. Each row supplies aircraft east and north in metres and Gazebo yaw in degrees. `corner` gives B’s position where applicable. Single-leg cases use one rover. The `short-` rows run above. Each repeats a landing where a short approach stopped in the single-rover test. `check_gazebo_set other` runs the remaining rows, including the `exact-` cases and `lane-1643`. These repeat the nine landings where at least one camera stopped during the two-rover sweep with exact aircraft coordinates. Gazebo runs its own camera and drive physics. Each camera run writes its own result and trace. These runs can take several hours. Inspect the reason for any stop in `result.json` and check the process status too.

```bash
check_gazebo_set other
```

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
