# Corner parking replay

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

## What the test measures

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
