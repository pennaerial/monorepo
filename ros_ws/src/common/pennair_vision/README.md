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

Set image dimensions, orientation, pixel format, plugins and debug rate in YAML.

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

Each camera preset requires a pixel `format` and a `width` in pixels. Optional `orientation`
accepts 0 (default), 90, 180 or 270 degrees. Set `height` to request a specific
output height. Otherwise the launcher preserves the rotated sensor aspect ratio
and rounds the height to the nearest even pixel count.

At hardware launch, the libcamera Python bindings identify the first camera.
The launcher selects its 2×2 binned sensor mode automatically. For the example
above, IMX219 uses `1640:1232` and requests 1280×962, while IMX708 uses
`2304:1296` and requests 1280×720. The driver sets the capture rate.

For older presets, move `camera.parameters.format` to `camera.format` and rename
`output_width` and `output_height` to `width` and `height`. Remove the nested
`parameters`, `profile`, `camera` selector and `target_fps` fields.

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

`camera_ros` looks for calibration in `~/.ros/camera_info/<name>.yaml` by default.
It generates the name from the camera and negotiated stream configuration.
Use calibration for the physical camera and actual output geometry. Before using
AprilTag poses, check `ros2 topic echo /camera/camera_info --once`. A zero first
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
