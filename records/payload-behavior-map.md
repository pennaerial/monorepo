# Payload behavior and verification

The simulated rover saw the eight V3.2 tags across four camera directions. Autonomous docking and position accuracy remain unverified.

| Rover view | Decoded IDs from left to right | Evidence |
|---|---|---|
| Front, looking along +X | 24 left, 20 rear spar, 25 right | [Front camera](assets/wrapped-front.png) |
| Back, looking along −X | 27 on −Y, 21 rear spar, 26 on +Y | [Back camera](assets/wrapped-back.png) |
| Left fin, looking along −Y | 22 | [Left camera](assets/wrapped-left.png) |
| Right fin, looking along +Y | 23 | [Right camera](assets/wrapped-right.png) |

| Front | Back |
|---|---|
| ![Front wing and rear spar](assets/wrapped-front.png) | ![Opposite wing face and rear spar](assets/wrapped-back.png) |
| **Left fin** | **Right fin** |
| ![Tag 22 on the left fin](assets/wrapped-finleft.png) | ![Tag 23 on the right fin](assets/wrapped-finright.png) |

Compare the [oblique approach](assets/wrapped-angle.png) with the [wing close-up](assets/wrapped-close.png) and [rear spar close-up](assets/wrapped-center.png) to see how the wrap affects the tag shape.

These are [payload_pwm](../gz-models/models/payload_pwm/model.urdf) camera frames from headless Gazebo Sim 8.16.0 with software rendering and the optional optical flow plugin omitted. The rover started at the origin, then moved via the Gazebo pose service to (1.70, 0), (0.898, 1.10) and (0.898, −1.10) m. The [model and units](payload-modifications.md) describe the test configuration.

A standalone AprilTag 3.3.0 detector using tag36h11 decoded all eight IDs with zero corrected bits and decision margins from 99.5 to 188. The four principal views produced no pose ambiguity warnings. Check position error against simulator ground truth before using the measurements for control. The [ROS vision plugin](../ros_ws/src/common/pennair_vision/src/plugins/april_tag_plugin.cpp), ROS bridge, DDS, firmware and physical hardware were outside this camera test.

## Checks for changes

Run `uv run --no-project --with opencv-python-headless ci/test_payload_detection.py` to check the IDs and their left-to-right order in the saved frames. This regression uses OpenCV independently of the standalone AprilTag detector. Recapture the images in Gazebo after any change to the simulated geometry or camera.

Run the [documentation check](../ci/check_pennair_docs.py) from the checkout root with `uv run --no-project ci/check_pennair_docs.py`. The [review tests](../ci/test_pennair_docs.py) cover changed files, missing records and exceptions. The [scene tests](../ci/test_payload_scene.py) compare the maps with Gazebo, check tag orientation and size, and verify the curved body meshes and flat fin meshes when present. The [launch instructions](../ros_ws/src/sae/payload/README.md) include the local mesh setup.
