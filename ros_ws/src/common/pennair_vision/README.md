# Vision presets

Like `mission`, `vision_config` first matches an installed [preset](config/vision)
by name without the extension. If there is no match, it looks for an existing
`.yaml` file. Use `view_640` for the installed preset and `./view_640.yaml` for a local file.

```bash
ros2 launch pennair_vision vision.launch.py vision_config:=view_640
ros2 launch pennair_vision vision.launch.py vision_config:=./custom.yaml
ros2 launch uav uav_hardware.launch.py vision_config:=record_1280 flight_bag:=true
```

Without a preset, standalone vision uses the camera driver's defaults and loads no
plugins. UAV hardware launch skips vision entirely. With `sim:=true`, standalone
vision uses an external image stream and the preset can omit `camera`.

## Writing a preset

Set the image width, pixel format, plugins and debug rate in YAML.

```yaml
camera:
  format: RGB888
  width: 1280

plugins:
  apriltag:
    type: pennair_vision::AprilTagPlugin
    params:
      debug_image_rate: 5.0
  republisher:
    type: pennair_vision::VisionRepublisher
    params:
      debug_image_rate: 15.0

record_topics:
  - cv/apriltag/result
```

Each camera preset requires `format` and `width`. At launch, libcamera identifies the
first camera. The [camera table](pennair_vision/vision_loader.py) selects the binned
sensor mode and output height. Unsupported widths produce an error listing the options.

| Camera | Sensor mode | Output for width 1280 | Output for width 1536 |
|---|---|---|---|
| Pi Camera 2 (IMX219) | 1640×1232 | 1280×960 | 1536×1152 |
| Pi Camera 3 (IMX708) | 2304×1296 | 1280×720 | 1536×864 |

The driver sets the capture rate.

For older presets, move `camera.parameters.format` to `camera.format`, rename
`output_width` to `width` and remove `height`, `output_height` and `orientation`. Remove the
nested `parameters`, `profile`, `camera` selector and `target_fps` fields.

## Plugins

Each key under `plugins` names an instance. Its `type` selects a class from
[plugins.xml](plugins.xml). Omit `plugins` for a camera-only preset.

Each plugin defines its own settings in [config/schemas](config/schemas).
Set `params.debug_image_rate` in Hz for each instance. All three plugins
default to `5.0`. Use `0.0` for unlimited debug output.

The instance name determines the output topics `cv/<name>/debug` and
`cv/<name>/result`. Two instances of the same class can use different rates
and publish on separate topics.

## Calibration

With a hardware vision preset, `cam_id` defaults to `1`. This command loads
`cam1.yaml` for the detected camera model.

```bash
ros2 launch pennair_vision vision.launch.py vision_config:=view_1536
```

The same arguments work with `ros2 launch uav uav_hardware.launch.py`.
IDs are integers local to each model. Pass `cam_id:=2` to use `cam2.yaml` once
you have calibrated a second unit. The driver still selects the camera port.
Keep one [reference YAML](config/camera_calibrations) per physical camera at
`<model>/cam<id>.yaml`. Use the full model name reported by libcamera.
For example, `imx708_wide/cam1.yaml` and `imx708/cam1.yaml` share the same
sensor mode but require separate calibrations. Use the same sensor mode,
crop and focus as the reference.

The launcher passes the reference directly to `camera_ros` through `camera_info_url`
at the original size. For other sizes it writes a temporary YAML with the requested
dimensions and scales the first two rows of K and P by the output-to-reference width
ratio. Distortion and rectification stay unchanged. The temporary file is removed
when the launch process exits normally.

Simulation and launches without a `vision_config` ignore `cam_id`. Without a preset,
standalone vision uses the driver's default lookup in `~/.ros/camera_info/<name>.yaml`
and UAV hardware skips vision.

ROS may warn that the driver's camera name differs from `narrow_stereo` in the saved YAML. It still
loads the calibration.

Before using AprilTag poses, check `ros2 topic echo /camera/camera_info --once`. A zero first
entry in `k` means the camera is uncalibrated. Check that the calibration
dimensions match the images on `/camera/image_raw`. For UAV launch, prefix
both topics with the vehicle namespace, such as `/uav_6`.

## Recording

List topics under `record_topics` in the preset. Omit the field or use `[]`
to record no vision topics. Relative topics inherit the vehicle namespace.

Standalone vision starts a recorder when the list is nonempty. Use `record:=false`
to skip recording for a run. UAV hardware launch always disables that recorder.
With `flight_bag:=true`, it writes one MCAP bag containing the vehicle's FMU
topics and any topics selected by the vision preset.

Both launch files save each bag in its own timestamped directory under
`~/.pennair/YYYY-MM-DD/`, using the recording machine's local date at launch.

For older presets, move `recording.topics` to `record_topics` and remove the
`recording` block. If recording was disabled, omit the list. The previous
`record_topics:=...` launch argument has been replaced by the preset list.
