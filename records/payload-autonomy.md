# Payload autonomy on the DLZ

**Use the landed aircraft as a reference.** The rover uses the plane’s RTK position, attitude and AprilTags to work out where it is on the pad. The simulated exchange uses no rover GPS, tape or PX4 changes. Rover A must finish parking during Delivery. It stays still throughout Capture. Only B, the rover delivered on an earlier flight, may drive to the dock during Capture.

**Keep the real drive disabled.** Whether the rules allow parking after release still needs a ruling. The loaded rover, tether and relaunch clearance need measurements. The controller reports readiness to a separate mechanism. It cannot release a line or start a winch.

[Try the offline planner](../analysis/delivery-replay/README.md#offline-landing-planner) · [Replay two landings with a mission clock](../analysis/delivery-replay/README.md#watch-two-consecutive-landings) · [Connect the rover](../ros_ws/src/sae/payload/README.md#parking-controller)

## What worked in simulation

| Question | Finding | What the test assumes |
|---|---|---|
| Can both rovers get through? | [2,439 of 3,000 landings](#route-search) had an exchange plan. The earlier page found 1,427. | Exact aircraft pose and perfect parking |
| How often does a drive finish? | [1,406 of 2,048 camera runs](#what-the-second-landing-changes) finished both drives. Of the 1,419 that could start, 13 stopped early. | Two landings with simulated reporting error and synthetic images |
| How accurate is the stop? | Median error was 36 mm at the intended pad position, 29 mm in the saved record and 10 mm at the dock. | Completed drives in that same batch |
| How much time is left? | [About 67 s at the median](#mission-time-and-eligibility) for all steps missing from the simulation. | 240 s limit and 122.04 s from separate aircraft runs |

The drives start on the ground. Measure the loaded rover’s footprint and pivot first. Then compare the last camera observation with a surveyed stop. Check both the [compute estimate](#camera-rate-and-compute) and the [earlier wide-lens results](payload-behavior-map.md) before comparing camera setups.

## What the rover uses

1. **Locate the dock.** Four surveyed corners define a local east–north map. Aircraft RTK, full attitude and the measured antenna offset locate the prints and the dock inside that map. A single RTK position cannot supply the stationary heading.
2. **Plan both drives.** Before lowering, the [controller](../ros_ws/src/sae/payload/payload/parking_node.py) tests the exit and the available parking positions. If another rover is waiting, each candidate must leave a route back to the spar. It tries a corner about a foot from each neighboring edge first. When the aircraft lands in a different pose, both rovers use the new measurement.
3. **Wait for permission.** The [motion checks](../ros_ws/src/sae/payload/README.md#automatic-release-and-capture-checks) require a flight, landing, disarm, steady aircraft IMU, fixed RTK, stable pose and healthy rover feedback. The mechanism must prove line status and ground support. A camera sighting cannot establish those conditions.
4. **Reverse and park.** The [standard camera pilot](../ros_ws/src/sae/payload/payload/tracked.py) starts facing tag 21 opposite the landing gear. It backs up to keep the prints in view. The usual straight reverse is about 0.11 m. The example turn points range from 14 to 115 mm behind the station. The shortest one requires the rover to start turning after just 6 mm. Check under load whether the drives can do this. The encoders and gyro bridge a loss of the tags for at most 1.25 s or 0.10 m of travel, whichever comes first. A single tag can help steering. Saving the parked position needs multiple consistent pairs while stopped.
5. **Recover B.** A stops its wheels, writes the record and ends its drive. B checks the [handoff](../ros_ws/src/sae/payload/README.md#capture-handoff), transforms its saved WGS84 position into the new aircraft frame and plans again using the measured parking spot. It stops to look back at the plane on long detours. A blocked approach ends the attempt with A still parked. Only repeated sightings of tag 21 can confirm docking. The example station is 0.28 m along −X from the aircraft origin with a stop tolerance of ±20 mm per axis and ±0.10 rad. Check both values with the real tether.

A hold stops the drive for the attempt. `ready_to_lower` and `ready_to_winch` are live indications. Keep monitoring motion, signal age and independent shutdown while using either indication.

## Route search

In the [southeast example](../analysis/delivery-replay/README.md#offline-landing-planner) the estimated aircraft position is 0.692 m east and 0.965 m south of pad center with a dock bearing of 356.667°. The northeast target is 1.84 m from the aircraft. The previous 1.42 m vision cutoff forced a stop partway along the east side. With no calibrated distance limit the rover aims 0.355 m (14 in) from both northeast edges. The extra 40 mm over the usual 315 mm inset leaves room to turn after the next landing. The [range test](../ci/test_payload_capture.py) checks both configurations. Actual images still govern motion and the final position save.

The [planner](../payload_controller/components/payload/routes.cpp) tries a direct path first. If a fin or the other rover blocks it, A* searches for a chain of visible waypoints around them. The [team’s ROS planner](../ros_ws/src/common/pennair_planner/src/planners/astar_planner.cpp) takes an occupancy grid. Here the four pad edges, aircraft rectangle and one stationary rover are known. A small visibility graph fits in fixed memory and lets the Pi and standalone browser use the same C++. The search checks clearance along the whole segment, samples the curved part of a reverse and tests the actual first pivot after a new camera lock. A blocked turn can rule out one path while leaving another available.

A can shorten its initial reverse, try another inset or pass the waiting rover on either side. B can change its approach length or go around the opposite fin. A poor predicted view lowers a stop’s rank, so a better view can win. The last pass can still try a weak view. A never saves its stop on the strength of that prediction. The planner tries regular corners before walking each edge in roughly 22 mm steps. If no stop works it checks the spaces in between at about 4 mm spacing. A close stop by the airframe is a fallback. The search still samples a finite set of turns and targets. **A hold means no checked route worked.** A physical path could exist outside this model.

### How often a route exists

The [geometry sweep](../analysis/delivery-replay/README.md#check-the-routes-without-gazebo) samples a supported aircraft center at each heading. It cycles the waiting rover through four corners. Each row uses the same 3,000 placements. Exchange assumes an exact first stop and checks the second rover's return. A corner target is equally inset from both adjacent edges. The [browser comparison](../analysis/delivery-replay/landing_page.cjs) uses the previous offline page (SHA-256 beginning `8b29d9225724e6a5`) and the current WebAssembly build.

| Mode | Earlier plans | Current plans | Earlier corner targets | Current corner targets |
|---|---:|---:|---:|---:|
| Delivery alone | 1,752 | 2,691 | 503 | 2,610 |
| Capture alone | 1,900 | 2,502 | — | — |
| Delivery, then Capture | 1,427 | 2,439 | 345 | 2,050 |

The new planner retained every previously feasible placement in all three modes. For an exchange, the share of landings with a plan rose from 47.6% to 81.3%. Of the 2,439 planned exchanges, 389 use an edge or close stop. A different heading at the same center gave 388 of those 389 a corner target and opened a route for 489 of the 561 holds. Requiring success at every integer heading within ±2° of the alternative leaves 384 and 482 respectively. These are heading options to try in the simulator. The rover cannot turn the landed aircraft.

The [browser test](../analysis/delivery-replay/landing_page.cjs) also tried 1,000,000 separate placements, mixing solo delivery, capture and exchange. It drew 805,595 routes and reported 194,405 holds. An independent calculation checked the returned routes against the pad, airframe, second rover and parking gap. No tested path violated those geometric limits. A line on the map leaves out localization error, the actual turn and the time needed to see the next print.

**What A* adds.** A direct-only control solved 1,373 exchanges. The current search kept every one and added 1,066, reaching 2,439. Corner targets rose from 1,035 to 2,050. The main gain came on B’s drive. Of the accepted exchanges, 1,246 plans sent B through at least one intermediate waypoint and 46 did so for A. A detour can also improve the parking spot when an easier target already worked. Allowing the finer perimeter search recovered one additional exchange in these 3,000 cases. Placement 2988 needed a target between two of the original edge samples.

<details>
<summary>What blocked the remaining routes and how to repeat the direct-path comparison</summary>

Of 309 solo Delivery holds, 91 put part of the rover off the pad at the dock, 204 lacked the required dock margin, four had no room for the initial reverse and ten lacked a checked perimeter spot. In the 561 Exchange holds, the controller first reported 283 blocked exits, 123 conflicts at the waiting position, 108 blocked approaches and 47 failures to find a parking spot that also left B a route. Counts follow the order of the checks. A pose can fail more than one.

A separate [grid search](../analysis/delivery-replay/landing_check.py) checked the 108 approach holds without adding A as an obstacle or requiring a camera lock. It found no connected path under the tested margins. With the 40.5 mm final straight, the aircraft blocked 75, the approach start lay outside the inset in 29 and four lacked clearance at the waiting rover. A grid can miss a narrow continuous passage. The test does not decide the other kinds of hold.

The model allows a 100 mm rover radius. Edge gaps measure from that rim. The aircraft support check leaves 35 mm to the surveyed boundary. The example dock needs 155 mm from the rover rim to the boundary. Steering checks a 145 mm edge gap at the fused position. A 120 mm reserve applies to the parked measurement. The live check between rover centers is 270 mm. These numbers are controller settings. They need validation with the assembled rover.

Smaller numbers can make the geometric result worse on the ground. At one tight approach, relaxing the narrowest planned pass to 313 mm or cutting the staging gap to 70 mm let the projected drive miss its live limit by up to 3 mm. The planner retains a 317.5 mm pass and 75 mm staging gap in that case. A wheel, cable or spool protruding beyond the model invalidates these tests.

To reproduce the control, use a temporary copy of [`Pilot::path`](../payload_controller/components/payload/routes.cpp). Keep the existing `connected(start, goal)` check. If it fails, test each remaining direct final approach in `stages` in order, then return failure before building the graph. Keep the same parking candidates, margins, camera and turn checks. Repeat the sweep. For the refinement comparison alone, use the unmodified path search and keep just the first two zero entries in `offsets`. Neither switch exists on the rover.

</details>

## Simulation results

Read each test according to what it checks. The geometry sweep asks whether the planner can draw a route. The projected tests drive it using simulated feedback. Some pass noisy tag corners through pose fitting. Others draw each print and run the image detector. Gazebo also renders the curved airframe, camera view and occlusions, and applies wheel forces. The rover gets sensor measurements in all drive tests. The scorer uses the true simulated pose to check the result. Tests share placements, so adding up their success counts would double count some landings.

### Ground motion checks

<details>
<summary>Camera checks on short exits, close stops and tight approaches</summary>

The [short-motion test](../analysis/delivery-replay/README.md#check-the-routes-without-gazebo) drove the single-rover boundary cases with noisy projected tag corners, gyro and encoders. The two camera models together finished 462/462 early turns and 314/314 close stops. The close category takes precedence when a drive fits both. Of 454 captures with a planned final straight under 0.15 m, 444 finished and 10 stopped before the next wheel command would have consumed too much clearance. A feasible drawing does not guarantee a successful turn.

The [projected print test](../analysis/delivery-replay/README.md#check-the-routes-without-gazebo) draws tag textures on a plain image for the actual detector. All 244 deliveries finished. These included 128 passes with B about 85–89 mm away from its reported position, 32 trials at the southeast landing and 84 on shorter or tighter routes. The largest parking miss was 56.9 mm and the largest error in the saved position was 32.2 mm. In the southeast the parking miss had a 17.0 mm median for both cameras.

</details>

### What the replays show

The [offline examples](../analysis/delivery-replay/README.md#offline-landing-planner) have 59 presets. Two show blocked starts using geometry alone. The rest include 91 simulated camera drives. The page plots positions, detected tag IDs, the accepted observation flag and the drive phase at 100 ms intervals. Editing a landing hides measurements that no longer apply.

* The 75 main recordings completed. They include 52 exchanges, 18 single deliveries and five single captures. The southeast example below reproduces the missed corner. A different example shows how changing the dock bearing by a few degrees shortened B’s drive.
* The other 16 recordings deliberately revisit the eight single-rover landings where the projected short approach stopped on at least one lens. Gazebo completed six. Nine stopped for clearance and one timed out in transit. In **Stopped in Gazebo** choose **Capture · SW landing · 193.8°**. Both cameras stopped roughly half a meter short of the dock as the rover tried to turn. The narrowest space on the south side of the aircraft is 423 mm. The model uses 410 mm to drive between a fin and the edge before allowing for the swing of a pivot.
* For these 91 runs, an independent check reconstructed the final errors from 43,593 logged control ticks. All reported end positions agreed to the rounding of the scores. The last wheel targets were zero even in stopped runs. Capture always followed the last delivery tick in the two-rover traces.

In the **Southeast** replay A aims 0.8642 m east and 0.8642 m north of center. Both cameras let A park and B return.

| Standard camera | A driving | Miss at park | Error in saved coordinates | B driving | Dock miss | Dock yaw error | Left to 240 s |
|---|---:|---:|---:|---:|---:|---:|---:|
| Module 2 | 20.7 s | 19.7 mm | 16.6 mm | 35.2 s | 9.23 mm | 1.91° | 62.1 s |
| Module 3 | 20.1 s | 16.5 mm | 4.68 mm | 33.2 s | 9.02 mm | 0.373° | 64.7 s |

The parking miss compares the simulated stop with the intended point. The record error compares the saved WGS84 position with the simulated stop. The last column uses 122.04 s of separate aircraft timing. It must cover the remaining mission steps, including settling and both mechanisms. The under-one-minute unloading requirement can bind first.

### The landing heading can save more time than the drive speed

In **Around both fins**, the aircraft center stays 0.110 m east and 0.498 m north of pad center. B starts in the northwest corner. The rover never changes the landing heading. In the offline planner each suggestion is a new test at the same center.

| Dock bearing | Module 3 Delivery | Module 3 Capture | Left to 240 s |
|---|---:|---:|---:|
| 21.16° | 13.5 s | 87.6 s | 16.9 s |
| 13° | 12.8 s | 40.3 s | 64.9 s |
| 15° | 13.3 s | 42.4 s | 62.3 s |
| 17° | 12.4 s | 43.4 s | 62.2 s |

The page recommends a nearby whole-degree heading if the return path shortens by at least a third and still works within two degrees on each side. It compares path lengths and checks room for the parking maneuver. The fastest camera run may have a different heading. At 7° capture took 33.8 s. Neither the automatic suggestion nor the stopwatch predicts a real landing error.

### Where the simulated drives stopped

The [additional runs](../analysis/delivery-replay/README.md#repeat-the-harder-routes) deliberately include narrow turns, poor tag views, short approaches and previously observed failures. The counts below include the 91 offline replays. Each row counts a completed operation or a complete pair of operations, depending on what was requested. The simulation ends before the winch takes over.

| Requested drive | Attempts | Finished | Stopped during Delivery | Stopped during Capture |
|---|---:|---:|---:|---:|
| Delivery only | 26 | 24 | 2 | — |
| Capture only | 41 | 26 | — | 15 |
| Exchange | 172 | 149 | 6 | 17 |
| Total | 239 | 199 | 8 | 32 |

Of the 40 stops, 30 were for clearance. Two lost the tags beyond the limit for driving on wheel and gyro readings. Four reached the delivery deadline and four the return or transit limit. Every tick in the 145,527-row replay check stayed within the simulated scoring limits. The smallest observed rim gaps to the plane, pad edge and other rover were about 25, 137 and 85 mm. Two Gazebo launches failed to connect to the simulated wheels or IMU before any drive. The table uses their completed reruns.

* **A route can take too long.** In `lane-5615` with Module 3, the two drives took 17.9 and 104.9 s. Adding 122.04 s of aircraft time already exceeds four minutes by 4.84 s. Of the 149 completed exchanges, only 106 left at least 30 s for the other steps. A `ready` state by itself does not establish a scoring mission.
* **The last view matters.** At `exact-2988`, the finer search found parking space. Module 3 stopped 34.5 mm from the target but saw only tag 27 in the last nine seconds of settling. It could not save a two-tag fix. Module 2 was still maneuvering near B when its deadline expired. Neither handed off to B.
* **The hard cases repeat.** For the nine landing positions where at least one camera failed after a successful plan in the exact-pose sweep, Gazebo completed five of 18 attempts. Eleven stopped during Capture for clearance and the other two were the `exact-2988` tests. These cases overlap the table. Their outcome is a reason to test tight turns with the real rover before relying on a corner route.

## Camera rate and compute

For the Pi 4B, start bench tests at 15 frames/s and 800 pixels wide. Measure end-to-end latency with the detector running alongside control and telemetry.

The same 9,000 plan or hold decisions matched on the host and under Cortex-A72 emulation. The host sweep also finished under AddressSanitizer and UndefinedBehaviorSanitizer. Successful exchanges used 0.125 million ARM instructions at the median and 8.60 million at the 95th percentile. The most expensive successful search used 226 million, and the slowest refusal used 321 million. At 750 million instructions/s these translate to about 0.17, 11.5, 302 and 428 ms respectively. The [ROS node](../ros_ws/src/sae/payload/payload/parking_node.py) runs initial planning while stationary on a worker so the executor can service sensor callbacks. It checks permission again on the executor before accepting the result.

<details>
<summary>What the emulated Pi 4B and cross-compiled ESP32-S3 can tell us</summary>

Replaying the southeast sensor history on the host reproduced the wheel commands exactly. The [emulated Pi 4B](../analysis/delivery-replay/README.md#test-camera-latency-and-compute) matched all 559 control phases for Camera Module 2 and all 533 for Module 3. Both replays reached the parked and docked states. The greatest wheel-rate differences between ARM and host were 0.293 and 0.185 rad/s respectively, equivalent to 0.47 and 0.30 mm of nominal wheel travel in one control tick. These fixed histories cannot tell us how a real vehicle would respond to the different commands.

At 10 frames/s, detector and pilot together averaged 351 and 333 million ARM instructions/s. At an assumed throughput of 750 million instructions/s, those averages leave 53% and 56% of a worker before image acquisition, transport, other processes and thermal effects. The 95th percentile image ticks cost 48.1 and 45.7 million instructions, or about 64 and 61 ms under that assumption. This is a workload estimate. Measure the actual interval from exposure to drive command on the Pi with the intended camera.

For a possible ESP32-S3 port, GCC 15.2.0 at `-Os` reported 42,289 bytes of text across the three planner objects, 264 bytes of zero-initialized static storage and 504 bytes per pilot. The largest single stack frame was 1,840 bytes in `path`. The frames reported for `prepare → search_parking → plan → approach_with_pass → path` alone sum to 3,952 bytes, before callers, nested helpers and libraries. That leaves little room in a 4 KiB task. Check the stack high-water mark under load before choosing task sizes. A cross-compile does not test a linked firmware image. Leave high-level planning, image processing, steering corrections and the record handoff on the Pi for now.

</details>

In separate Gazebo trials with a 15 frames/s camera, 15 ms of transport delay and a worker budget of 750 million instructions/s, both southeast exchanges completed. The two drives took 55.2 s on Module 2 and 53.0 s on Module 3. The oldest image presented to either controller was 125 ms old. The 10 Hz drive loop uses the newest available result, so a 15 Hz stream can overwrite extra frames.

A second set of trials reused A’s southeast parking record on a later flight, switching which rover was responsible for delivery. Both returns succeeded. A separate 0.6 s camera outage starting 6 s into a different delivery also left both exchanges able to finish. These exercise the handoff and short gaps in vision. The controller still stops when the observation or odometry limit expires.

### ROS 2 and the handoff

The [ROS 2 tests](../ci/test_payload_ros.py) separately exercise automatic permission, handoff, a one-shot abort, interrupted sensors, rearming, wheel motion during the wait, and loss of line clearance or IMU rest. A closed-loop Jazzy test projects the eight print textures into 800 × 600 mono images at nominal 15 Hz and runs a real detector for each isolated rover. It uses synthetic aircraft data, ideal differential drive and simulated contacts. It checks that A’s wheel commands stay at zero and that its simulated position and yaw stay constant from handoff until B finishes. It revokes permission when the aircraft moves after alignment. The controller also stopped for a second encoder publisher or a change of camera calibration during motion. A deliberately slow disk write left the feedback loop running with the motors commanded to stop. A full disk blocked the handoff. No radio, microcontroller or servo took part.

The ROS tests use wall time. Running them alongside several Gazebo jobs caused missed feedback deadlines. An isolated run also stopped during an exchange. Console logging on the sensor thread was one source of delay. Across three runs per setting on the same WSL host (two image exchanges and one with synthetic detections), the longest `control` callback per run fell from 16.2–21.3 ms to 1.46–2.44 ms when routine phase logs moved to debug. These timings measure entry to return with a monotonic clock. They exclude time waiting for the executor. The controller still publishes every phase change on `~/status` and warns on a hold after inhibiting motion. Sensor deadlines are unchanged. Repeat under load on the actual Pi before trusting the schedule.

One isolated run passed all 23 integration tests. A repeat stopped twice at camera readiness during release, once in the image exchange and once before a planned slowdown. Both inhibited motion. The original warning did not identify which clock failed. In focused checks, 17 of 17 image starts reached wheel motion and 17 of 17 deliberate camera slowdowns revoked lowering permission. These tests stop at the first movement or hold. They did not reproduce the intermittent fault.

The [timing diagnostic](../ros_ws/src/sae/payload/payload/permission.py) now names the first failing window (incoming detector results or results usable on drive ticks). It gives sample count, most recent gap and the intervals spanned by the image and sample clocks when data are available. All 157 core tests passed. Both final isolated runs passed all 23 ROS 2 tests. Deliberately slowing the detector produced 315 and 324 ms gaps at the hold in these runs. The cause of the earlier missed timing is still open. Check the actual camera driver, clocks and link under load.

## Landing uncertainty

<details>
<summary>All 31,568 projected tests, including exact poses and both camera models</summary>

The [landing tests](../analysis/delivery-replay/README.md#reproduce-the-landing-stress-tests) include both standard lenses at 800 pixels wide. They model image latency of 50 ms, different motion on each track, rounded encoder counts and a constant gyro bias per drive. Each row counts **camera runs**. The same landing can appear with two cameras or in two imaging tests. These rows compare methods. They cannot predict the distribution of actual landings.

* **Prior stop missing** means an earlier Delivery could not provide a record for B.
* **No exchange plan** means A stayed at the dock after the second landing.
* **Started** counts drives that passed those checks. Both A and B must finish for a completion. The corner column counts the chosen targets among completions.

| Simulated conditions | Cases | Prior stop missing | No exchange plan | Started | Both finished | Corner |
|---|---:|---:|---:|---:|---:|---:|
| Exact pose, matched geometry | 6,000 | 0 | 1,122 | 4,878 | 4,862 | 4,087 |
| Waiting at a corner, or a first park near center | 9,360 | 0 | 1,900 | 7,460 | 7,413 | 6,326 |
| Both landings varied, up to 25 mm bias | 5,760 | 702 | 1,104 | 3,954 | 3,940 | 3,298 |
| First batch at 15 Hz | 2,000 | 220 | 395 | 1,385 | 1,382 | 1,182 |
| Rendered subset of the first batch | 256 | 27 | 40 | 189 | 187 | 175 |
| Additional poses, projected corners | 1,024 | 124 | 205 | 695 | 691 | 609 |
| Same poses, rendered prints | 1,024 | 125 | 202 | 697 | 694 | 610 |
| More varied poses, projected corners | 2,048 | 248 | 358 | 1,442 | 1,434 | 1,210 |
| Same poses, rendered prints | 2,048 | 248 | 357 | 1,443 | 1,436 | 1,211 |
| Separate rendered batch | 2,048 | 218 | 411 | 1,419 | 1,406 | 1,173 |

With the exact aircraft pose, 4,862 of 4,878 planned exchanges completed. Module 2 finished 2,431 and Module 3 finished 2,431. 1,122 other tests stopped in planning. Sixteen failed after starting. Projecting the print corners tests the pose fit and the controller without testing the detector.

In the exact-pose sweep, 15 stops occurred during Capture. Twelve preceded a command with insufficient predicted clearance. Three followed a visual correction that left no checked route. The sixteenth stop was a parking timeout. The 15 returns all had a connected grid with A removed at both moving and parked margins. A route for a disk on a grid does not account for a chassis that swings about its drive axle while looking back for the aircraft.

</details>

### What the second landing changes

An error in the plane's heading can put the final rover several centimeters from its intended spot on the pad even if it follows the planned path closely relative to the aircraft. Then a second aircraft landing can put the saved point on the wrong side of a narrow opening. Reacquisition matters even with aircraft RTK.

In the separate rendered batch, seeds 242500–243523 use both lenses at 15 frames/s, 20 mm of position error and up to 2° of yaw error. The detector sees synthetic images of prints on a plain background. Both landings use the supported area at their own heading. On the prior landing, 218 trials stopped before B could drive. Another 411 had a record but no exchange plan at the next landing. Of 1,419 that started, **1,406 completed (99.1%)**. The share of *all* runs that completed was **68.7%**. Accuracy below includes only those completions.

| Error or duration | Median | 95th percentile | Largest |
|---|---:|---:|---:|
| A relative to its aircraft-frame target | 19.4 mm | 38.8 mm | 56.8 mm |
| A relative to the intended point on the pad | 36.2 mm | 69.1 mm | 103 mm |
| Saved coordinates relative to the actual stop | 28.6 mm | 69.6 mm | 117 mm |
| B relative to the dock | 10.1 mm | 12.1 mm | 13.8 mm |
| Absolute dock heading error | 2.24° | 3.29° | 3.89° |
| A driving | 17.2 s | 23.5 s | 35.9 s |
| B driving | 34.4 s | 64.4 s | 87.9 s |
| Both drives | 51 s | 79.5 s | 101 s |

For the 1,173 completed corner targets, A’s center ended a median 361 mm from its two adjacent edges, taking each distance separately. The middle 90% ran from 300 to 423 mm.

Of the 629 runs without a start, the planner found no reverse corridor for 190 initial deliveries and 184 second landings. The new landing occupied B’s space or its margin in 102, blocked B’s approach in 76 and lacked a joint parking target in 37. The first landing lacked a parking target in six. The remaining 34 could not verify support against the surveyed pad. These are the first reasons the controller reported. It does not assume wheel control can fix an overhang.

All 13 stops after starting occurred during Capture. Eight reached a predicted clearance limit, three approached the airframe too closely for the next maneuver and two lost the route after a visual correction. The camera models each completed 703 of 1,024 tests. The landing pairs repeat between lenses.

Combining those 1,406 drive times with the separate 122.04 s aircraft estimate leaves a median 67.0 s before the 240 s limit. Of those completed drives, 1,385 would leave at least 30 s and 921 would leave at least 60 s. The slowest would leave just 16.6 s. None includes actual winching, release, pilot response, relaunch or rollout. The unloading limit still applies separately.

The scorer reported no clearance violation or false completion over 31,568 projected tests, including stopped drives. The smallest spare margin was 0.3 mm in an earlier parking maneuver and 0.5 mm during an exchange. These numbers measure the slack after accounting for the specified clearances. They do not establish a real-world tolerance.

### Why the rover stops beside a fin

A rover can see a good path on its map while the true space is too small for the turn. On one version of the controller, nine of 23,520 [projected runs](../analysis/delivery-replay/README.md#reproduce-the-landing-stress-tests) used up the edge or rover separation reserve by as much as 1.4 mm. The rovers remained on the pad and did not collide. The small miss matters because the simulated margins already stand in for unmeasured hardware.

<details>
<summary>What changed in the controller and which routes it still misses</summary>

* When passing B, A compares the normal command with up to nine combinations of braking, coasting and accelerating each track. It aims to leave an extra 50 mm between the rovers while preserving the requested direction.
* On a very short exit, A gives less weight to targets more than 0.90 m along the span if the view is within about 14° of looking along the wing. In the two `lane-88` Gazebo trials, using only projected print width for the short exit left a single visible fin when A needed two prints. A stronger preference for facing the wing also changed a useful stop at seed 7506, where B missed the edge reserve by 0.11 mm. The 1:4 slope preference kept that route available and let A save its position with both cameras in `lane-88`.
* When B picks up a range late or has to correct a large starting offset, it leaves up to 20 mm more room for drift as it loses sight of the aircraft. Looking back swings the chassis about the drive axle even if B commands no forward motion.

The [focused replays](../analysis/delivery-replay/README.md#reproduce-the-landing-stress-tests) use both lenses on each of the seven combinations of landing pose and image source that produced the misses. Six exchanges completed within the limits. Eight stopped as B tried to turn the camera back toward the aircraft. Those eight cover **three distinct landings**. They count as failures.

An independent flood fill used the true aircraft pose and removed A entirely. It found no route on any of the eight at the moving allowance. The closest fin corners were 407 mm (seed 915), 401 mm (12183) and 402 mm (146971) from the pad edge. The modeled rover needs 200 mm for its body, 65 mm to the aircraft and 145 mm for the moving edge gap, or **410 mm**. Using the parked 120 mm gap instead opened a path in every case. The remaining 16–22 mm would have to cover the steering error and uncertainty in where the plane landed. This is smaller than the 25 mm allowance the drive uses. These grid tests ignore camera visibility, swing and any second rover.

**Cost of the extra margin.** The final controller fixed the nine clearance violations in a matched replay of the 23,520 tests. Three finished, and six stopped before the unsafe command. Two other stops became completions, while 17 former completions now stopped. Without A, an independent grid connected all 17 to a staging point. This leaves room to improve tracking in narrow channels. Do not assume a clearance hold proves that a physical path is impossible. The [controller tests](../ci/test_payload_capture.py) exercise these limits with simulated observations.

</details>

### What the Apollo XI landings tell us

All 256 [site trials](../analysis/delivery-replay/README.md#standard-lens-camera-trials) completed both drives. They combine 16 horizontal positions and headings from the [aircraft runs](../analysis/delivery-replay/data/aircraft.csv) with four waiting corners, two cameras and 10 or 15 frames/s. The estimator saw a 20 mm aircraft position bias, up to 2° of yaw error, 50 ms of delay, wheel noise and the detector’s observations of rendered prints. The simulated plane stood level. Wind of 0–14 kn affected the original aircraft poses only. Even a rejected touchdown can supply a pose for this check. No test here grants permission to drive after one.

| Simulated exchange | Median | 95th percentile | Largest |
|---|---:|---:|---:|
| Parking miss in the aircraft frame | 19.7 mm | 38.4 mm | 47.4 mm |
| Miss relative to planned pad point | 33.8 mm | 61.2 mm | 74.1 mm |
| Error in saved coordinates | 27.9 mm | 57.8 mm | 69.0 mm |
| Dock miss | 10.2 mm | 12.1 mm | 13.2 mm |
| Absolute heading error at dock | 2.48° | 3.32° | 3.83° |

The two drives together took 25.6–71.7 s with a median of 49.1 s. The sample reuses the same landings. It cannot estimate a competition success rate.

## Mission time and eligibility

[2027 SAE rules](https://github.com/pennaerial/reference/blob/main/rules/2027_SAE_AeroDesign_Rules_Set.pdf) §§8.4–8.6, 8.10–8.11 govern the exchange. The simulation starts with A stationary on the DLZ near the spar, with lowering and separation assumed complete. All of A’s movement belongs to Delivery. B stays parked until it receives A’s measured stop. Only B drives during Capture. These are controller assumptions.

**Keep `delivery_motion_approved` false pending written SAE clarification.** The [segment guide linked by 2027 §8.4](https://www.saeaerodesign.com/cdsweb/gen/DownloadDocument.aspx?DocumentID=5f05ade8-28d3-4bc3-9ad7-3e31ac2b73bb) is the 2025 guide. It uses both the aircraft’s location and the state of its payload. Delivery ends once the payload has separated and is at rest on the DLZ. Capture starts with the aircraft inside the lines without a payload attached. The unresolved point for §8.5(7) is whether A’s brief stop immediately after separation already ends Delivery. Ask if autonomous parking can count as part of Delivery, what observable event defines rest and whether a continuous departure would change the ruling. A settled aircraft alone cannot answer that question.

* Keep the entire rover supported by the 2.4384 m square (8 ft × 8 ft) staked 4 mm coroplast. The rover needs no electronics or tape on the pad. Measure maximum dimension including protrusions against the 304.8 mm limit and use the required team and unique numbers at least 25.4 mm high. The disk of radius 100 mm is a simulation assumption.
* Capture uses a different payload from a successful prior attempt. It must remain eligible, then attach and stay aboard as the aircraft crosses the boundary in horizontal flight. The saved parking coordinates cannot prove eligibility. See the rulings on [prior mission success](https://github.com/pennaerial/reference/blob/main/rules/2026-2027-rule-clarifications/advanced/payload-capture-after-crashed-landing-on-delivery.pdf), [leaving the DLZ](https://github.com/pennaerial/reference/blob/main/rules/2026-2027-rule-clarifications/advanced/payload-falling-off-dlz-after-mission-finished-retroactive-points-removal.pdf) and [overnight impoundment without battery changes](https://github.com/pennaerial/reference/blob/main/rules/2026-2027-rule-clarifications/advanced/payloads-left-on-dlz-overnight-and-recharging-battery.pdf). Reconfirm the pose if officials have moved the rover. Plan for power and transfer of the preflight record without handling a delivered rover.
* A human cannot manually drive the payload. Operator activation of the mechanism counts as manual execution. Verify the [communications ruling](https://github.com/pennaerial/reference/blob/main/rules/2026-2027-rule-clarifications/advanced/plane-to-ground-to-payload-communication.pdf), frequency separation and pilot backup. Conventional takeoff and return remain required for a flight score.
* Unloading must take under 60 s to count the affected payload weight. The worksheet conservatively counts contact through parking. The 17.8 s baseline drive leaves less than 42.2 s for the other unloading steps. The four-minute mission has time bonus boundaries at 120 and 180 s when a payload segment is attempted. The §3.6 takeoff clock is separate.

[Aircraft timing inputs](../analysis/delivery-replay/data/aircraft.csv) use separate Apollo XI simulations split at waypoint index 7. The matched runs used the existing [trim PR](https://github.com/pennaerial/PX4-Autopilot/pull/14) to preserve the log's settings. The rover uses read-only flight-branch messages. In the earlier baseline, the 87.56 s inbound, 17.8 s park, 26.4 s capture and 34.48 s extended-final return sum to **166.24 s**. This leaves **at most 73.76 s** to 240 s and 13.76 s to 180 s. Enter clock offset, settling, lowering, disconnect, handoff, attachment, winch, relaunch and rollout in the worksheet. The return ended at first contact about 50 m long. This is incomplete timing evidence.

The [SITL report](../../advanced-sitl/testing/simulations/2026-12-28-apollo-dlz/post-simulation.md) retains the baseline, wind cases, rejected runs and configuration comparison. No flight log met the real disarm and fixed-RTK gate. Changing the airframe, tag wrap, camera mount, wheel geometry, calibration, clearance model or handoff tolerance requires repeating the affected tests. Resolve the [hardware blockers](../ros_ws/src/sae/payload/README.md#before-powering-a-drivetrain) before powered testing.

<details>
<summary>Earlier baseline tests, including the frame rate sweep, contact model and mount fit</summary>

## Gazebo measurements before the route changes

[Gazebo measurements](../analysis/delivery-replay/data/gazebo.csv) include low-rate cases, outages and CPU stress. Each leg uses a moving camera and force-driven wheels with passive rear contacts. The control inputs are quantized wheel rotation, gyro, detected pixels and simulated aircraft telemetry. Only scoring and fixture setup see world poses. The physical rover in the reference photo has tracks. Traction, braking, pivot offset and overhang are unverified.

| Camera case | Delivery [s] | Capture [s] | Error in saved position [mm] | Final dock error [mm] | Absolute heading error [°] |
|---|---:|---:|---:|---:|---:|
| V2, still-air pose 03, NW waiting fixture | 17.8 | 26.4 | 4.34 | 7.79 | 0.55 |
| V2, pose 07 using the saved file from 03 | 17.3 | 31.1 | 2.88 | 8.49 | 1.20 |
| V3, pose 22 using an earlier V3 delivery | 13.4 | 41.7 | 1.47 | 7.89 | 0.95 |

The V2 baseline stopped 22.3 mm from its parking target. The 4.34 mm error measures how accurately it **recorded where it stopped**. The nearest rover-to-rover gap was 0.804 m. The follow-up runs use 800 px imagery and modeled compute delay. Pose 22 rotates the dock by about 33° and uses a level aircraft in place of the rejected flight contact.

Of 58 selected camera cases, 40 reached both stops, 15 stopped in delivery and three in capture. This mix deliberately includes fault injection. Four of the 40 completions used fixed level camera fixtures with aircraft supports projecting beyond the pad. Excluding those leaves 36 completions in 54 cases. Neither count establishes flight clearance. A combined case with a calibrated 75 mm camera offset above the base, +4° pitch, −2° roll, unequal encoder scales, gyro bias and a 0.5 s tag outage completed. A 2.1 s delivery outage stopped the rover. Losing the spar on final approach prevented capture.

## Camera rate and compute before the route changes

Start the **Pi 4B bench test at 15 frames/s**, 800 × 600 for Camera Module 2 or 800 × 450 for the standard Module 3. Check [the sensor specifications](https://www.raspberrypi.com/documentation/accessories/camera.html) and calibrate the selected crop. Aim for fresh results at most drive ticks and sustained availability on the [read-only camera check](../ros_ws/src/sae/payload/README.md#camera-check-on-the-pi).

* In the 960 px sweep, 5 frames/s was the lowest tested rate that completed on both cameras at 50 ms delay and a 25 ms offset. Rates of 2, 3 and 4 failed to verify parking by the 45 s deadline. At 6 frames/s and 70 ms delay the control loop missed enough usable frames to fail. Even 10 frames/s could fail at 100 ms delay with unfavorable clock alignment. The 150 ms age check applies when a result can actually be used.
* [AArch64 replay](../analysis/delivery-replay/data/processor.csv) on an emulated Cortex-A72 used about 49.7 million and 46.0 million instructions per processed image at the 95th percentile for the two 800 px inputs. The corresponding pilot ticks cost about 1.23 million. Both ARM replays reached the same phases as the host, with maximum wheel command differences of 0.030 and 0.131 rad/s. The 960 px V3 replay differed by one phase tick and up to 1.06 rad/s.
* The [clock sweep](../analysis/delivery-replay/data/schedule.csv) assumes one worker at 750 million instructions/s with 15 ms of pipeline delay. At 10 frames/s only 13 of 20 clock offsets kept the camera gate continuously ready on each 800 px input. At 15 frames/s both passed all 20 offsets. Worst usable rates were 9.71 and 9.96 Hz. The live camera check tests timing even before lowering. A timely empty result does not count as a tag fix.
* At that 15 Hz input the model leaves 29.4% (V2) and 32.4% (V3) of a single worker free on average. At the 95th percentile it leaves only 0.15 ms and 5.42 ms of a 66.7 ms period. At 500 million instructions/s, neither lens stayed ready for a whole run at any tested offset. Use the worksheet's speed selector for the sensitivity test.
* This estimate cannot establish spare CPU on the actual Pi. [Instruction counting](https://www.qemu.org/docs/master/devel/tcg-icount.html) omits real memory timing, camera capture, ROS traffic and thermal effects. The team's [earlier Pi 4B benchmark](../ros_ws/src/common/tools/benchmark/vision_results.md) used a different pipeline. The [ESP32-S3 figures](payload-behavior-map.md#compute-and-hardware) cover native control objects only. The camera, coordinate recording and standard-lens delivery currently require a companion computer.

The [static camera fit](../analysis/delivery-replay/README.md#check-the-camera-mount-from-photos) used three known poses per simulated lens at 800 px width. The estimated camera centers were within 0.55 mm (V2) and 0.31 mm (V3) of the configured mounts. Across five held-out views per lens, the largest position and yaw errors were 4.31 mm and 0.146° for V2, 5.30 mm and 0.259° for V3. A 10 mm lateral error or a 0.04 rad yaw error injected separately into a dock reference failed the 3 px corner check for each lens. These images share the simulated geometry. Measure the real mount independently and check print scale and curvature before using a fitted transform.

## Landing uncertainty before the route changes

[Changing only yaw](../analysis/delivery-replay/data/headings.json) affected delivery feasibility at 661 of the 676 placements with at least two supported headings, and capture at 521. The initial reverse has fewer choices than a rover that can route around the aircraft. Both routes matter. Of 1,000 placements with rotating corner fixtures, 268 had a joint plan and supported aircraft at random yaw, 509 facing the center and 678 facing inward along the nearest pad axis. These are geometry comparisons. The rover plans against measured heading and never sends a flight command.

The [projection trials](../analysis/delivery-replay/data/projections.csv) add corner noise, missed tags, wheel and gyro errors and uncertain release. Each contact study uses the horizontal coordinates and orientation of 16 simulated aircraft contacts against four waiting positions. These include rejected contacts projected level. The counts describe ground geometry and sensing after an assumed safe landing.

| V3 at 960 px | Aircraft error | Both stopped | Plan held | Capture held |
|---|---|---:|---:|---:|
| Preferred 0.80 m parking gap | None | 33/64 | 31 | 0 |
| Preferred gap | 20 mm and up to 2° | 25/64 | 36 | 3 |
| Allow 0.65 m if needed | None | 55/64 | 9 | 0 |
| Allow 0.65 m if needed | 20 mm and up to 2° | 50/64 | 9 | 5 |

The preferred gap is the modeled disk-to-airframe distance at the parking goal. These trials used a separately enabled fallback. Current experimental settings are described in the [parking controller](../ros_ws/src/sae/payload/README.md#parking-controller). On the six still-air contacts alone, the biased cases completed 16/24 and 22/24 respectively. With the fallback, the nearest-rank 95th percentile of saved position error rose from 5.2 to 51.7 mm with the added aircraft error. Visual correction still kept final dock error within 10.3 mm in completed biased cases. This is why the saved coordinates guide reacquisition and the camera finishes the approach.

With the fallback and aircraft bias, using an actual simulated earlier delivery instead of a waiting fixture completed 52/64 V3 and 53/64 V2 trials. Drawing landings all the way to the pad edge completed 63/256. The remainder included unusable release corridors, unsupported aircraft and inaccessible peers. No projection reported a false completion or crossed a scored hard margin. The [test model](../analysis/delivery-replay/README.md#test-many-landing-poses) simplifies traction, visibility, flatness and sensing. None of these fractions predicts competition success.

A [drivetrain sensitivity test](../analysis/delivery-replay/README.md#measure-the-drivetrain) repeated the 64 biased aircraft cases with the 0.65 m fallback and a different synthetic turning response. Keeping the Gazebo wheel defaults completed 38 exchanges. Matching the effective radius, track width and pivot offset completed 49. Among completed cases the largest docking errors were 13.7 mm and 9.75 mm respectively. The nine cases without a clear parking plan stayed blocked. The [synthetic measurements](../analysis/delivery-replay/data/synthetic-tracks.csv) exercise the offline fit and its held-out checks. Real traction and turn response are unmeasured.

</details>
