# Payload behavior and verification

The simulated rover saw the eight V3.2 tags across four camera directions. Autonomous docking and position accuracy remain unverified.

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

The rover needs a way to move through the initial single-tag interval. Test that control step, tether clearance, camera calibration and absolute position against surveyed points before using this for retrieval.

## Checks for changes

Run `uv run --no-project --with opencv-python-headless ci/test_payload_detection.py` to check the IDs and their left-to-right order in the saved frames. This regression uses OpenCV independently of the standalone AprilTag detector. Recapture the images in Gazebo after any change to the simulated geometry or camera.

Run the [documentation check](../ci/check_pennair_docs.py) from the checkout root with `uv run --no-project ci/check_pennair_docs.py`. The [review tests](../ci/test_pennair_docs.py) cover changed files, missing records and exceptions. The [scene tests](../ci/test_payload_scene.py) compare the maps with Gazebo, check tag orientation and size, and verify the curved body meshes and flat fin meshes when present. The [launch instructions](../ros_ws/src/sae/payload/README.md) include the local mesh setup.
