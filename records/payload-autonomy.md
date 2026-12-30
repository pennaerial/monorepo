# Payload autonomy on the DLZ

**Use the landed aircraft as a reference.** The rover uses the plane’s RTK position, attitude and AprilTags to work out where it is on the pad. The simulated exchange uses no rover GPS, tape or PX4 changes. Rover A must finish parking during Delivery. It stays still throughout Capture. Only B, the rover delivered on an earlier flight, may drive to the dock during Capture.

**Keep the real drive disabled.** Whether the rules allow parking after release still needs a ruling. The loaded rover, tether and relaunch clearance need measurements. The controller reports readiness to a separate mechanism. It cannot release a line or start a winch.

[Try the offline planner](../analysis/delivery-replay/README.md#offline-landing-planner) · [Replay two landings with a mission clock](../analysis/delivery-replay/README.md#watch-two-consecutive-landings) · [Connect the rover](../ros_ws/src/sae/payload/README.md#parking-controller)

## What worked in simulation

| Question | Finding | What the test assumes |
|---|---|---|
| Can both rovers get through? | [2,804 of 3,000 supported landings](#route-search) had an exchange plan. Another 96 allowed A to deliver. | Exact aircraft pose and an exact parking stop |
| In the earlier two-landing test, how many exchanges finished? | [415 of 512 camera cases](#ground-motion-checks) completed both drives. Of the 416 that could start the second delivery, one stopped early. | Detection on synthetic images, 20 mm position error, up to 2° heading error and 52 mm allowed for lowering uncertainty |
| How accurate was that earlier batch? | Median error was 32 mm at the intended pad position, 27 mm in the saved coordinates and 10 mm at the dock. | Completed exchanges in that same batch |
| How much time is left? | [About 66 s at the median](#mission-time-and-eligibility) for steps missing from the simulation. | 240 s limit and 122.04 s from separate aircraft runs |

The drives start on the ground. Measure the loaded rover’s footprint and pivot first. Then compare the last camera observation with a surveyed stop. Check both the [compute estimate](#camera-rate-and-compute) and the [earlier wide-lens results](payload-behavior-map.md) before comparing camera setups.

## What the rover uses

1. **Locate the dock.** Four surveyed corners define a local east–north map. Aircraft RTK, full attitude and the measured antenna offset locate the prints and the dock inside that map. A single RTK position cannot supply the stationary heading.
2. **Plan both drives.** Before lowering, the [controller](../ros_ws/src/sae/payload/payload/parking_node.py) looks for an exit and a parking spot, preferably about a foot in from each edge of a corner. A must clear the waiting B. A complete exchange requires B to clear A at rest. If that fails, A still looks for a stop with B stationary. The drives can use the same ground. A’s earlier path never becomes an obstacle. A new landing starts with a new aircraft measurement.
3. **Wait for permission.** The [motion checks](../ros_ws/src/sae/payload/README.md#automatic-release-and-capture-checks) require a flight, landing, disarm, steady aircraft IMU, fixed RTK, stable pose and healthy rover feedback. Before lowering, A’s footprint must also fit with its [placement allowance](../ros_ws/src/sae/payload/README.md#automatic-release-and-capture-checks). The mechanism must prove line status and ground support. A camera sighting cannot establish those conditions.
4. **Reverse and park.** The [standard camera pilot](../ros_ws/src/sae/payload/payload/tracked.py) starts facing tag 21 opposite the landing gear. It backs up to keep the prints in view. The usual straight reverse is about 0.11 m. The example turn points range from 14 to 115 mm behind the station. For the shortest exit the pilot starts steering after 6 mm of reverse, or after just 2 mm when the footprint has less than 25 mm of clearance at the dock. Check under load whether the drives can do this. During the initial reverse, the encoders and gyro bridge a loss of the tags for at most 1.25 s or 0.10 m, whichever comes first. After turning onto a detour, the rover stops translating to search for prints after 4.5 s or 0.36 m without a fix. The detour ends in a hold at 8 s or 0.60 m without a fix. A single tag can help steering. Saving the parked position needs multiple consistent pairs while stopped.
5. **Recover B.** A stops its wheels, writes the record and ends its drive. B checks the [handoff](../ros_ws/src/sae/payload/README.md#capture-handoff), transforms its saved WGS84 position into the new aircraft frame and plans again using the measured parking spot. It stops to look back at the plane on long detours. A blocked approach ends the attempt with A still parked. Only repeated sightings of tag 21 can confirm docking. The example station is 0.28 m along −X from the aircraft origin with a stop tolerance of ±20 mm per axis and ±0.10 rad. Check both values with the real tether.

A hold stops the drive for the attempt. `ready_to_lower` and `ready_to_winch` are live indications. Keep monitoring motion, signal age and independent shutdown while using either indication.

## Route search

**Try the north-side examples.** In [North · direct pickup](../analysis/delivery-replay/README.md#repeat-the-sequential-exchange-examples), the plane is 0.293 m east and 0.457 m north of center. The dock points 356° and B waits in the northwest. Parking A in the northeast gives B a 1.35 m route across the north side. **North · keep A at the old stop** puts A at (−0.497, 0.904) m relative to pad center. B can still pass it on a 1.71 m path. The previous plan sent B 3.69 m around the aircraft. The fixed-stop test checks B’s route only.

**Crossing paths · A first** shows why the routes may cross. Scrub to the changeover to see A parked and B still at its starting point. **South · 150°** tests a short exit. **North rim · pass A** uses a narrow passage with the rear of the rover close to the boundary. For **North rim · shifted 2°**, move the aircraft 15 mm west and 15 mm north and rotate the dock from 357° to 359°. The rover must complete the turn without backing up for the same camera view over and over.

In the [southeast example](../analysis/delivery-replay/README.md#offline-landing-planner) the estimated aircraft position is 0.692 m east and 0.965 m south of pad center with a dock bearing of 356.667°. The northeast target is 1.84 m from the aircraft. The previous 1.42 m vision cutoff forced a stop partway along the east side. With no calibrated distance limit the rover aims 0.355 m (14 in) from both northeast edges. The extra 40 mm over the usual 315 mm inset leaves room to turn after the next landing. The [range test](../ci/test_payload_capture.py) checks both configurations. Actual images still govern motion and the final position save.

The [planner](../payload_controller/components/payload/routes.cpp) tries a direct path first. If a fin or the other rover blocks it, A* searches for a chain of visible waypoints around them. The [team’s ROS planner](../ros_ws/src/common/pennair_planner/src/planners/astar_planner.cpp) takes an occupancy grid. Here the four pad edges, aircraft rectangle and one stationary rover are known. A small visibility graph fits in fixed memory and lets the Pi and standalone browser use the same C++. The search checks clearance along the whole segment, samples the curved part of a reverse and tests the actual first pivot after a new camera lock. A blocked turn can rule out one path while leaving another available.

A can shorten the initial reverse, change parking spots or pass a waiting rover on either side. When B would have to take a long detour the planner tries a shorter bend around A and also checks whether parking A elsewhere would help. It compares travel and the cost of turns, favors corners, leaves more clearance if possible and prefers stops with a good tag view. Small savings seldom justify moving the stop. An initially poor forecast can still be worth trying. Only the camera can confirm the parked position.

The first search prefers the unshaded part of the pad. If necessary the standard-lens planner can use the 0.12 m strip for travel or parking. For B it tries multiple allowances for the edge, wing and other rover, with straight final approaches from 0.25 m down to 0.014 m in the fallback. During a narrow turn, it can roll forward while turning to keep the rear inside the pad. A first lock and a final stationary tag check are still required. **A hold means no checked route worked.** The search uses a finite set of points and approaches. It cannot rule out every other physical path.

### How often a route exists

The [offline planner](../analysis/delivery-replay/README.md#offline-landing-planner) answers a ground question. Given the station and an already lowered rover, where can it drive? A wing over the boundary triggers a separate warning. The flight and mechanism checks still decide whether the aircraft has support and release is possible. Nothing in the browser authorizes those actions.

The [geometry test](../analysis/delivery-replay/landing_page.cjs) used the same sequence of full-pad positions and headings as the random button, with B northwest. It retained every draw. The exact-edge test put the aircraft center directly on a boundary, cycling through all four sides. Each rover has a 100 mm radius. In the compact simulation the minimum initial distance between centers is 206 mm. The usual spacing is 270 mm. The smaller allowance requires explicit opt-in outside simulation.

| Placement | Tested | Both routes | Only A | A would overhang at release | A too close to B at release |
|---|---:|---:|---:|---:|---:|
| Whole square | 12,000 | 8,535 | 478 | 2,785 | 202 |
| Center exactly on an edge | 6,000 | 1,784 | 86 | 3,982 | 148 |

On the full square the earlier page (SHA-256 beginning `887083e409762927`) held 7,164 times. The current planner held 2,987 times. Of the 9,013 plans for A, 8,939 reached a corner, six used other perimeter stops and 68 used a short clearing stop. In 370 of the 478 delivery-only cases the aircraft already overlapped B. The remaining 108 include ten with less than 6 mm between the wing and B and 98 without a checked approach past A. A nominal route can leave less than a millimeter to the edge. Check measured dimensions, pose errors and stopping distance before trusting one.

In the separate [supported-aircraft sweep](../analysis/delivery-replay/README.md#check-the-routes-without-gazebo) B cycles through all four corners. Of 3,000 placements, 2,804 had both routes, including 2,793 corner stops. A took an intermediate turn in 363 exchanges and B in 1,459. Another 96 allowed only A to park and 100 had no checked release. With no second rover, delivery planned in 2,909 cases and capture in 2,811. This sweep assumes the exact target at handoff. After an actual drive, B uses the measured stop instead.

<details>
<summary>Earlier comparison of A*, direct paths and clearance allowances</summary>

These tests explain why the planner uses a visibility graph. The numbers below describe the earlier planner with a stricter release check.

The [geometry sweep](../analysis/delivery-replay/README.md#check-the-routes-without-gazebo) samples a supported aircraft center at each heading. It cycles the waiting rover through four corners. Each row uses the same 3,000 placements. Exchange assumes an exact first stop and checks the second rover's return. A corner target is equally inset from both adjacent edges. The [browser comparison](../analysis/delivery-replay/landing_page.cjs) uses the previous offline page (SHA-256 beginning `7c4de9698530544d`) and the earlier 2,730-exchange build.

| Mode | Earlier plans | Plans with A* | Earlier corner targets | Corners with A* |
|---|---:|---:|---:|---:|
| Delivery alone | 2,691 | 2,883 | 2,610 | 2,736 |
| Capture alone | 2,502 | 2,774 | — | — |
| Delivery, then Capture | 2,439 | 2,730 | 2,050 | 2,254 |

For Exchange, the planner kept all 2,439 prior routes feasible and added 291, raising coverage from 81.3% to 91.0%. Of those 291, 181 parked at a corner and 72 parked in the edge strip. A corner can also lie in the strip. Among the original placements, B’s planned path shortened by at least 0.35 m in 162 cases. The largest saving was 2.75 m. The largest increase was 0.152 m. Distances measure the returned polylines. They exclude pivots, later camera corrections and any replanning.

An [independent browser check](../analysis/delivery-replay/landing_page.cjs) tried another 50,000 placements across the three modes. It checked 46,023 planned routes against the pad, aircraft, parked rover and parking clearance. All passed those geometric checks. The smallest planned gap to an edge was under 0.01 mm. A drawing that close to a boundary cannot tell us if the rover can make the turn under sensor error.

For the 14,820 successful exchange placements in that check, we repeated Capture with A fixed at the planned stop and then displaced by 15, 45 or 80 mm. Each placement sampled one direction of displacement, rotating by 137° per test index. B found a route in all 14,820 cases with the exact or 15 mm stop, in 14,769 at 45 mm and in 14,641 at 80 mm. Each successful route cleared the displaced obstacle. These are known changes to A’s reported location. An error in that report can still make B believe it has more room than it does.

**What A* adds.** A control that tried only direct paths solved 1,471 exchanges, including 1,072 corner targets. A* kept all those placements feasible and added 1,259 exchanges. Of the 2,730 plans, 1,483 gave B an intermediate waypoint before its approach and 45 gave A a waypoint after its initial reverse. A detour can also improve the parking spot when an easier target already worked.

<details>
<summary>What blocked the remaining routes and how to repeat the direct-path comparison</summary>

Delivery alone held on 117 landings. In 91 the rover already extended off the pad at the dock. In 16 there was no checked first reverse. In ten the search found no parking spot. Exchange held on 270 landings. Its first failed check was the waiting position in 101, the exit in 91, B’s unobstructed approach in 46 and the combination of parking and return in 32. Multiple checks can fail on the same landing.

An independent [grid search](../analysis/delivery-replay/landing_check.py) checked those 46 blocked approaches with A removed, no edge reserve, 35 mm of wing clearance and a 14 mm final straight. The aircraft cut off the approach in 32. In 14 the start of the straight lay outside the permitted area for the rover center. Grid sampling can miss narrow passages. Different approaches or a different physical dock could change the result.

That build checked the same 35 mm approach gap as B would try after parking. It runs only after all roomier combinations fail and keeps A’s full parking allowance. It recovered cases 548 and 2270. With the detector running on rendered prints, both standard lenses completed 548 at 10 and 15 frames/s. At 2270 B stopped for clearance at both rates on both lenses, still 0.32–0.43 m from the dock. To reproduce, use the [`--lab-sweep` command](../analysis/delivery-replay/README.md#reproduce-the-landing-stress-tests) with `--render-tags --start 548 --count 1`, then repeat for 2270. A test that reduced the parking allowance to 0.5 mm exposed three more possible paths, but none completed on either lens in the noisy corner test. One came within 269.1 mm of the parked rover. We kept the allowance.

**Sensitivity at these two limits.** At 10 frames/s, each lens also tried 27 combinations of ±15.24 mm translation on each axis and ±2° rotation including the original pose. Case 548 completed 24 of 54 tests. Eighteen had no route and 12 stopped during capture. Case 2270 completed 21 of 54. Twenty had no route, four stopped in delivery and nine during capture. The driver used different noise samples from the single-seed runs. These are [boundary tests](../analysis/delivery-replay/README.md#repeat-the-sequential-exchange-examples), so their low completion rates matter when choosing a landing near an edge.

The modeled rover has a radius of 0.10 m. This comparison required 35 mm to the surveyed edge. Its guard kept rover centers at least 0.27 m apart. Preferred paths leave additional space for an offset axle, tracking error and an uncertain parking record. A narrow path can use nearly all of that extra space. A projected command that would cross a hard limit stops the drive. The true rover can still cross if its estimated pose or footprint is wrong.

At the rim, even coasting for one tick can put the rear of the rover off the pad. The shortest planned exit puts the first turn 14 mm behind the nominal dock. The controller requests 12 mm/s on the tightest exits and starts steering after just 2 mm of reverse from the nominal dock. In the south-rim test a small sideways displacement at release was enough to make a 30 mm/s start cross the boundary. Both simulated lenses completed the slower exit. Measure the loaded drive, tether and rear overhang before relying on that maneuver.

To reproduce the control, use a disposable build of [`Pilot::path`](../payload_controller/components/payload/routes.cpp). Keep the direct `connected(start, goal)` test, try the other straight approaches whenever `stages` is present, then return false before the first graph node. Run the same geometry sweep with all parking choices and margins unchanged. The rover has no direct-only switch.

</details>
</details>

## Simulation results

Read each test according to what it checks. The geometry sweep asks whether the planner can draw a route. The projected tests drive it using simulated feedback. Some pass noisy tag corners through pose fitting. Others draw each print and run the image detector. Gazebo also renders the curved airframe, camera view and occlusions, and applies wheel forces. The rover gets sensor measurements in all drive tests. The scorer uses the true simulated pose to check the result. Tests share placements, so adding up their success counts would double count some landings.

### Ground motion checks

**The six difficult landings.** Each [Gazebo example](../analysis/delivery-replay/README.md#repeat-the-sequential-exchange-examples) starts after lowering on a level surface with B northwest. The [two camera models](../analysis/delivery-replay/camera_rate.py) use standard lenses. A parked and saved a position in all 12 runs. B reached the dock in ten. The two exceptions came from the same landing with the wing already overlapping B. B received no drive commands. The contact model displaced it by 9.2 mm.

| Aircraft center east, north [ft] | Dock heading | A's corner | B outcome with both cameras |
|---|---:|---|---|
| +3.69, −0.05 | 356.7° | Northeast | Docked |
| +3.34, −1.86 | 289° | Northeast | Docked |
| +1.47, −1.40 | 174° | Southeast | Docked |
| −1.65, +2.17 (inferred from the cropped view) | 164° | Southwest | Docked |
| −1.65, +2.17 | 225° | Southwest | Held at start |
| −2.62, +0.27 | 298.6° | Northeast | Docked |

The map inputs use feet (1 ft = 0.3048 m) and bearing clockwise from north. For the final row A rounded the north fin and aimed for (+0.864, +0.864) m. The saved positions were (+0.850, +0.859) m and (+0.850, +0.860) m. A took 35.8 and 35.2 s, B took 21.6 and 18.8 s. B missed the dock by 12.2 and 10.8 mm. The 174° and 164° cases show why a predicted better view or shorter drive alone should not displace a usable corner.

**Detector trials after release.** For each region, [replay the first 600 placements](../analysis/delivery-replay/README.md#check-the-routes-without-gazebo) with `--render-tags` once per camera. The detector sees rendered prints at 800 pixels wide, 10 frames/s with 50 ms of delay. The aircraft pose and initial rover positions are known exactly. These trials omit slip, camera noise and airframe occlusion. One physical placement contributes two camera trials.

| Region | Camera trials | A could start | A saved | B reached dock | Median / 95th percentile error in saved A [mm] | Median / 95th percentile dock miss [mm] |
|---|---:|---:|---:|---:|---:|---:|
| Whole square | 1,200 | 932 | 932 | 873 | 7.26 / 37.9 | 10.5 / 11.7 |
| Center exactly on edge | 1,200 | 396 | 396 | 373 | 6.15 / 44.0 | 10.3 / 11.8 |

The saved-coordinate error compares the record with A’s **actual** simulated stop. The median distance from A’s intended target was 18.8 mm and 16.0 mm respectively. Of 59 missed pickups on the whole square, 38 had no clear approach at handoff, five failed to reacquire the aircraft, eight stopped for clearance and eight hit a feedback or time limit. Of 23 missed on an edge, 12 had no clear approach at handoff, four failed to reacquire, two lost the route after a position correction, three stopped for clearance and two timed out. The smallest sampled rim clearance was just 0.34 mm. Real behavior depends on the calibration, surface and actual lowering error.

**Short stops beside the aircraft.** In a separate [stress test](../analysis/delivery-replay/README.md#repeating-the-short-stops), 76 placements in the two geometry samples left no checked perimeter route. B already lacked a route in 59 of them. Running both camera models, A saved 87 of 152 stops and B docked 20 times. A timed out 45 times and stopped for clearance or a position correction 20 times. In these confined spaces the rear can swing across the boundary during a turn, or the camera can fail to see two tags while stationary. The rover never substitutes the desired target for a missing measurement.

For example, draw 8341 left 0.323 mm between A’s initial footprint and the edge. Steering sideways increased the planned move from 11 mm to 230 mm. Both camera models saved a stop, but B still lacked an approach. In draw 39 the short stop left A within one rover diameter of the station. The page flags that the dock is still blocked.

<details>
<summary>Earlier controller comparisons with noisy poses, camera loss and release uncertainty</summary>

These trials use different inputs and an earlier planner. Use them to identify sensitivities to test on the physical rover.

**Near the three example landings.** In [162 tests](../analysis/delivery-replay/README.md#repeat-the-sequential-exchange-examples), the standard Camera Module 2 and 3 models each tried 27 variations of each landing. The detector saw rendered prints at 800 pixels wide with noise, 10 frames/s and 50 ms of delay. All 162 completed both legs. Median and maximum miss were 13.8 and 22.4 mm at park and 9.92 and 13.5 mm at dock. The smallest gap between the footprint and the aircraft was 13.4 mm. Use these numbers for small changes around the examples only. The pad and aircraft poses were known in this test.

**Across the full map.** The [`--lab-sweep` test](../analysis/delivery-replay/README.md#reproduce-the-landing-stress-tests) repeats each of the 3,000 exact aircraft poses with both lenses. It simulates noisy corner measurements at 10 frames/s, 50 ms delay, track response, gyro bias and variations in each rover’s start. Of 6,000 cases, 540 had no route. A parked in all 5,460 that started. B completed 5,440. Twelve stopped before a command would cross a limit, five could not find the plane again and three came too close to the airframe for the approach. The scorer reported no physical overlap, overhang or false arrival. The smallest margin above the 270 mm rover separation limit was only 0.904 mm.

For completed exchanges, the median parking miss was 14.9 mm and the median docking miss was 9.95 mm. The two drives took 53.3 s at the median, 78.5 s at the 95th percentile and up to 112.7 s. That last one leaves 5.26 s out of 240 s after the 122.04 s aircraft estimate. A route that finishes in simulation can still run out of mission time.

**A new landing with B already parked.** In the [two-flight check](../analysis/delivery-replay/README.md#reproduce-the-landing-stress-tests) (`handoff`, seeds 320000–320511), simulate parking B on the earlier flight, save its position and change the aircraft pose. Each aircraft report has a 20 mm position offset in a random direction and an independent heading offset of up to 2°. Both camera models use noisy projected corners at 15 frames/s and 50 ms of delay. These tests exercise the estimator and steering without running a detector on pixels. The table uses a 52 mm allowance for the errors at release, as in the detector test below.

| Stage | Outcome across both cameras |
|---|---|
| Earlier flight | 80 of 1,024 cases could not establish the prior stop, including ten held for the release footprint. |
| Second landing | Of the remaining 944, 38 had a blocked waiting position, 30 lacked an exit, 12 lacked a combined route, ten failed the aircraft support check, eight lacked an approach and eight failed the release check. |
| A drives alone | Of the 838 starts, one lost sight of the tags while braking near B. B stayed put. |
| B drives past stationary A | Three failed to lock back onto the plane and one stopped before a clearance violation. The other 833 completed the exchange, including 666 corner targets. |

At the 95th percentile, the completed exchanges missed the pad target by 60.8 mm, saved the position with 57.5 mm error and missed the dock by 11.5 mm. The largest respective errors were 92.6, 83.8 and 14.2 mm. Even a good final alignment with tag 21 can coexist with a poor absolute coordinate. The two drives took 51.8 s at the median and 75.9 s at the 95th percentile. The slowest left only 8.16 s after adding the separate aircraft estimate. Lowering, release, attachment, winching and departure preparations still need measured times.

Without the extra lowering allowance, 849 exchanges finished. In case 320474 the modeled rim started 4.39 mm over the edge on both lenses. The 52 mm check caught both overhangs and excluded 16 cases that otherwise succeeded. The allowance is a tradeoff that needs measurements from the loaded rover.

During tuning, case 320224 with Camera Module 2 exposed a problem with the wheel ramp. A requested a stationary camera turn while reversing. One track kept coasting toward B. A now brakes both tracks before that turn if B’s center lies behind A’s rear and their centers are within 0.32 m. Once alongside B, A can continue the turn with the normal clearance check. It stopped with 0.284 m between centers in this case and did not authorize B. The scoring checks use the simulated poses throughout. With the 52 mm check enabled, the smallest measured edge gap during the second exchange was 2.34 mm. That leaves too little tolerance to claim field readiness.

**Detector test with release uncertainty.** For [`image-handoff`](../analysis/delivery-replay/README.md#reproduce-the-landing-stress-tests), both standard camera models ran the detector on rendered images at 800 pixels wide and 15 frames/s. They shared 256 new landing pairs (seeds 360000–360255) with the same 20 mm and 2° reporting errors, 50 ms delay and noisy feedback. We tested the same cases with and without an allowance for placement at release.

| Allowance at release | No prior stop | No second plan | Already over the edge at release | Stopped during B’s drive | Both drives finished |
|---|---:|---:|---:|---:|---:|
| Nominal footprint only | 36 | 54 | 2 | 1 | 419 |
| 52 mm | 40 | 56 | 0 | 1 | 415 |

The two overhangs were the same landing with different lenses. In case 360101 the estimated dock left 13.8 mm of room, the true nominal dock left 0.785 mm and the simulated lowering offset put the rim **9.32 mm outside the pad before the first wheel command**. The new [lowering check](../ros_ws/src/sae/payload/README.md#automatic-release-and-capture-checks) caught both cases. It also ruled out four earlier deliveries that had worked. The 52 mm allowance covers the injected position, heading and release offsets. It applies before detachment. Measure this allowance on the loaded mechanism. The planner still uses the hatched area for travel and parking.

In the 52 mm test, the only stop after a start was case 360020 with Module 3. B would have crossed a clearance limit. The scorer recorded no overhang, loss of separation or false arrival. Of the 415 completions, 354 aimed for a corner. The median miss at the intended pad position was 32.1 mm, the median error in the saved coordinates was 26.8 mm and the median docking miss was 10.1 mm. The largest were 83.1, 99.7 and 13.4 mm respectively. Median driving time was 52.2 s for both legs.

<details>
<summary>Single-rover tests and earlier checks on tight approaches</summary>

The [single-rover test](../analysis/delivery-replay/README.md#check-the-routes-without-gazebo) (`--all-motion`) uses noisy projected corners at 10 frames/s, 50 ms of delay, a perturbed starting pose, gyro and encoders. Both standard lenses tried the same 3,000 placements. For Delivery, 234 cases had no plan. All 5,766 planned drives finished, with a median time of 16.3 s. For Capture, 452 had no plan. Of the 5,548 planned drives, 5,534 finished with a median of 36.7 s. The next command would have used too much clearance in nine cases. The other five stops came from losing sight of the aircraft. These tests use no second rover.

An earlier [projected print test](../analysis/delivery-replay/README.md#check-the-routes-without-gazebo) checked delivery alone with the previous planner. All 244 deliveries finished. These included 128 passes with B about 85–89 mm away from its reported position, 32 trials at the southeast landing and 84 on shorter or tighter routes. The largest parking miss was 56.9 mm and the largest error in the saved position was 32.2 mm. In the southeast the parking miss had a 17.0 mm median for both cameras.

</details>
</details>

### What the replays show

The [offline planner](../analysis/delivery-replay/README.md#offline-landing-planner) includes 117 selected Gazebo drives. The 74 complete exchanges took a median 57.5 s for the two drives together. Median errors were 20.3 mm at park and 8.99 mm at dock. The slowest exchange took 118.6 s, already 0.64 s over the 240 s budget when combined with the separate aircraft estimate. Two more exchanges saved A but correctly left B stopped. The other drives cover 18 deliveries and 23 pickups. These examples illustrate behavior, including reruns after tuning. They cannot estimate field success. The viewer checks the input pose and target before displaying recorded data. A custom landing gives a geometric preview.

<details>
<summary>Timing and trace audit of the earlier 105 recordings</summary>

* For the 64 exchanges, the median time for both drives was 54.6 s. The median miss was 18.2 mm at park and 9.03 mm at the dock. The slowest took 96.8 s, leaving 21.2 s for unmeasured work after the separate aircraft estimate.
* A separate check read all 51,260 control ticks and reconstructed the endpoint errors to within the recorded precision. Both wheel targets were zero at each stop. The first capture tick followed A’s last tick by at least 0.2 s. The simulated handoff omits real communication and mechanism delays.
* Across these replays the smallest sampled gap was 5.08 mm to a pad edge and 24.6 mm to the aircraft. The minimum margin above 270 mm rover spacing was 16.2 mm. These measurements use a 100 mm rover radius and a simplified aircraft outline. They do not cover real overhangs or motion between samples.

</details>

The replays include previously unsuccessful attempts repeated after steering changes. For example, B could shuttle between the wing and the edge strip until it timed out. If a transit leg lasts over 12 s and the rover is pinched between them, the [capture controller](../payload_controller/components/payload/capture.cpp) can use the same turning room it allows on a narrow approach. It retains the planned route and still checks the next wheel command. In the repeats, placement 847 took 74.8 s with Module 2 and 66.5 s with Module 3. Placement 979 took 63.8 and 57.4 s.

In the **Southeast** replay A aims 0.8642 m east and 0.8642 m north of center. Both cameras let A park and B return.

| Standard camera | A driving | Miss at park | Error in saved coordinates | B driving | Dock miss | Dock yaw error | Left to 240 s |
|---|---:|---:|---:|---:|---:|---:|---:|
| Module 2 | 21.0 s | 19.9 mm | 8.22 mm | 35.3 s | 9.18 mm | 1.54° | 61.7 s |
| Module 3 | 20.0 s | 15.6 mm | 8.62 mm | 33.1 s | 8.94 mm | 0.352° | 64.9 s |

The parking miss compares the simulated stop with the intended point. The record error compares the saved WGS84 position with the simulated stop. The last column uses 122.04 s of separate aircraft timing. It must cover the remaining mission steps, including settling and both mechanisms. The under-one-minute unloading requirement can bind first.

### Choosing a heading and a parking spot

At the north landing, A can park to the right so B takes the short route. If A is already at its former stop, B can go around it. The map shows the chosen geometry. The replay includes scans, turns and the handoff. The measurements cover B only, so both options start with a stationary A. Recorded distance sums the motion of B’s center between successive 100 ms samples, including the sweep around its offset axle.

| Stop for A | B's planned path | Module 2 distance and time | Module 3 distance and time |
|---|---:|---:|---:|
| Northeast corner | 1.35 m | 1.54 m in 33.4 s | 1.51 m in 32.6 s |
| Former position, west of center | 1.71 m | 2.03 m in 48.2 s | 2.01 m in 46.5 s |

In the earlier A* comparison, the [offline check](../analysis/delivery-replay/landing_page.cjs) tried all 360 whole-degree dock bearings at each of 270 aircraft centers where the original heading blocked an exchange. It found another bearing for 226. In 222 there was a choice that still worked at every degree within ±2°, and in 215 within ±5°. Of the 476 placements with a noncorner stop, changing only the bearing produced a corner for 473. The counts were 468 and 465 with the same ±2° and ±5° tests. These are samples of the route geometry. They say nothing about PX4's ability to achieve a heading at touchdown.

In **North · tight return**, the camera replay with Module 3 took 35.5 s for B at the original 21.16° bearing, 33.8 s at 7° and 42.3 s at 15°. The aircraft center stayed 0.110 m east and 0.498 m north of pad center. The page can suggest a bearing that cuts the planned return by at least a third while still fitting two degrees either side. A small change can also free a turn beside the wing. Check the camera replay for timing. The rover never commands the aircraft to turn.

### Stress tests with the previous reserve

These results use the earlier planner with the hard reserve. They identify what to retest on new hardware. The [additional runs](../analysis/delivery-replay/README.md#repeat-the-harder-routes) deliberately include narrow turns, poor tag views, short approaches and previously observed failures. The counts below include the 91 offline replays. Each row counts a completed operation or a complete pair of operations, depending on what was requested. The simulation ends before the winch takes over.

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

The host build and Cortex-A72 emulator agreed on all 9,000 plan or hold decisions. AddressSanitizer and UndefinedBehaviorSanitizer reported no errors in the host sweep. Exchange searches used 3.87 million ARM instructions at the median, 37.9 million at the 95th percentile and 108 million at the 99th. The most expensive successful search used 3.02 billion. At an assumed throughput of 750 million instructions/s those are about 5.16 ms, 50.6 ms, 144 ms and 4.03 s respectively. The slowest refusal took 101 million instructions and the largest standalone capture search took 7.08 million. These estimates convert instruction counts into a workload budget. Measure the time on a Pi with the camera running. The [ROS node](../ros_ws/src/sae/payload/payload/parking_node.py) runs the initial search on a worker while the rover is stationary so the executor can service sensors. It checks permission again before accepting the result.

<details>
<summary>What the emulated Pi 4B and cross-compiled ESP32-S3 can tell us</summary>

The following sensor-history replays used the planner with the earlier reserve. Replaying the southeast sensor history on the host reproduced the wheel commands exactly. The [emulated Pi 4B](../analysis/delivery-replay/README.md#test-camera-latency-and-compute) matched all 559 control phases for Camera Module 2 and all 533 for Module 3. Both replays reached the parked and docked states. The greatest wheel-rate differences between ARM and host were 0.293 and 0.185 rad/s respectively, equivalent to 0.47 and 0.30 mm of nominal wheel travel in one control tick. These fixed histories cannot tell us how a real vehicle would respond to the different commands.

At 10 frames/s, detector and pilot together averaged 351 and 333 million ARM instructions/s. At an assumed throughput of 750 million instructions/s, those averages leave 53% and 56% of a worker before image acquisition, transport, other processes and thermal effects. The 95th percentile image ticks cost 48.1 and 45.7 million instructions, or about 64 and 61 ms under that assumption. This is a workload estimate. Measure the actual interval from exposure to drive command on the Pi with the intended camera.

For a possible ESP32-S3 port, GCC 15.2.0 at `-Os` reported 53,722 bytes of text across the three planner objects, 264 bytes of zero-initialized static storage and 512 bytes per pilot. The largest single stack frame was 1,856 bytes in `path`. The reported frames for `prepare → preferred_parking → search_parking → plan → approach_with_pass → path` sum to 4,528 bytes before other callers, helpers and libraries. This estimate exceeds a 4 KiB task. Check stack high-water marks under load before choosing task sizes. These are object files, with no hardware timing or linked firmware test. Keep high-level planning, image processing, steering corrections and the record handoff on the Pi for now.

</details>

In separate Gazebo trials with a 15 frames/s camera, 15 ms of transport delay and a worker budget of 750 million instructions/s, both southeast exchanges completed. The two drives took 55.2 s on Module 2 and 53.0 s on Module 3. The oldest image presented to either controller was 125 ms old. The 10 Hz drive loop uses the newest available result, so a 15 Hz stream can overwrite extra frames.

A second set of trials reused A’s southeast parking record on a later flight, switching which rover was responsible for delivery. Both returns succeeded. A separate 0.6 s camera outage starting 6 s into a different delivery also left both exchanges able to finish. These exercise the handoff and short gaps in vision. The controller still stops when the observation or odometry limit expires.

### ROS 2 and the handoff

The [ROS 2 tests](../ci/test_payload_ros.py) separately exercise automatic permission, handoff, a one-shot abort, interrupted sensors, rearming, wheel motion during the wait, and loss of line clearance or IMU rest. A closed-loop Jazzy test projects the eight print textures into 800 × 600 mono images at nominal 15 Hz and runs a real detector for each isolated rover. It uses synthetic aircraft data, ideal differential drive and simulated contacts. It checks that A’s wheel commands stay at zero and that its simulated position and yaw stay constant from handoff until B finishes. It revokes permission when the aircraft moves after alignment. The controller also stopped for a second encoder publisher or a change of camera calibration during motion. A deliberately slow disk write left the feedback loop running with the motors commanded to stop. A full disk blocked the handoff. No radio, microcontroller or servo took part.

The ROS tests use wall time. Running them alongside several Gazebo jobs caused missed feedback deadlines. An isolated run also stopped during an exchange. Console logging on the sensor thread was one source of delay. Across three runs per setting on the same WSL host (two image exchanges and one with synthetic detections), the longest `control` callback per run fell from 16.2–21.3 ms to 1.46–2.44 ms when routine phase logs moved to debug. These timings measure entry to return with a monotonic clock. They exclude time waiting for the executor. The controller still publishes every phase change on `~/status` and warns on a hold after inhibiting motion. Sensor deadlines are unchanged. Repeat under load on the actual Pi before trusting the schedule.

During earlier tests, one isolated run passed all 23 integration tests. A repeat stopped twice at camera readiness during release, once in the image exchange and once before a planned slowdown. Both inhibited motion. The original warning did not identify which clock failed. In focused checks, 17 of 17 image starts reached wheel motion and 17 of 17 deliberate camera slowdowns revoked lowering permission. These tests stop at the first movement or hold. They did not reproduce the intermittent fault.

The [timing diagnostic](../ros_ws/src/sae/payload/payload/permission.py) now names the first failing window (incoming detector results or results usable on drive ticks). It gives sample count, most recent gap and the intervals spanned by the image and sample clocks when data are available. An earlier isolated repeat passed all 23 tests with the previous reserve, including a deliberate detector slowdown. The cause of the intermittent timing misses remains open.

The payload suite passed all 194 tests in WSL, including 24 ROS 2 integration tests on localhost. The ROS tests include revoking lowering permission when the reported dock no longer has room for the loaded rover. In the deliberate camera interruption test, permission dropped with a 301 ms gap. One earlier run under concurrent simulation load stopped at the camera deadline during the rearming test. It passed in isolation and in the complete rerun with the same deadlines. Check the actual camera driver, clocks and radio under load.

## Landing uncertainty

This section records the baseline with the previous reserve. Its two-landing tests show the effect of heading, calibration and saved-position error. See [Ground motion checks](#ground-motion-checks) for the current sequential planner.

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

**Cost of the extra margin.** The controller with the earlier reserve fixed the nine clearance violations in a matched replay of the 23,520 tests. Three finished, and six stopped before the unsafe command. Two other stops became completions, while 17 former completions now stopped. Without A, an independent grid connected all 17 to a staging point. This leaves room to improve tracking in narrow channels. Do not assume a clearance hold proves that a physical path is impossible. The [controller tests](../ci/test_payload_capture.py) exercise these limits with simulated observations.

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
