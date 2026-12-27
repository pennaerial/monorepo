# Payload camera simulation

The rover camera can see eight AprilTags around the nose-up V3.2 aircraft. Each view shows a different subset. The simulation lets us check which tags the rover can read as it approaches. Driving up to an aircraft that landed at an unknown position still needs an aircraft pose estimate and a tested controller.

![Oblique view of the wrapped aircraft from the rover camera](../../../../records/assets/wrapped-angle.png)

## Try it without CAD or Gazebo

From the repository root, run these checks with [uv](https://docs.astral.sh/uv/).

```bash
uv run --no-project --with opencv-python-headless ci/test_payload_detection.py
uv run --no-project --with pyyaml ci/test_payload_scene.py
```

The first check decodes the [saved camera views](../../../../records/payload-behavior-map.md). The second compares the Gazebo models with the ROS maps. It skips one mesh check until you generate the aircraft locally.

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
