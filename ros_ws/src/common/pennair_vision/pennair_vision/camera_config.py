"""Load vision configuration YAML and resolve camera settings."""

from pathlib import Path
from typing import Any

import yaml


def load_yaml(name_or_path: str | Path, preset_directory: Path | None = None) -> dict[str, Any]:
    """Read a YAML file, checking the preset directory first when provided."""
    path = Path(name_or_path)
    if preset_directory is not None:
        name = str(name_or_path)
        preset = preset_directory / f"{name}.yaml"
        if preset.stem == name and preset.is_file():
            path = preset
        else:
            path = path.expanduser().resolve()
            if not path.is_file() or path.suffix != ".yaml":
                raise ValueError(f"Expected a preset name or an existing .yaml path: {name!r}")

    with path.open(encoding="utf-8") as file:
        return yaml.safe_load(file)


def _detect_camera(selector: int | str) -> tuple[str, str]:
    """Return the ID and sensor model without starting capture."""
    try:
        import libcamera
    except ImportError as error:
        raise RuntimeError(
            "Automatic camera profiles require the libcamera Python bindings"
        ) from error

    manager = libcamera.CameraManager.singleton()
    try:
        camera = manager.cameras[selector] if isinstance(selector, int) else manager.get(selector)
    except IndexError:
        camera = None
    if camera is None:
        raise ValueError(f"Camera {selector!r} is unavailable")

    model = str(camera.properties.get(libcamera.properties.Model, "unknown")).lower()
    return camera.id, model


def resolve_camera_parameters(camera: dict[str, Any], profiles_path: Path) -> dict[str, Any]:
    profiles = load_yaml(profiles_path)["profiles"]
    profile = camera.get("profile", "auto")
    camera_id = camera.get("camera", 0)
    if profile == "auto":
        camera_id, model = _detect_camera(camera_id)
        profile = model.split("_", 1)[0]

    sensor_mode = profiles[profile]["sensor_mode"]
    sensor_width, sensor_height = map(int, sensor_mode.split(":"))
    width = int(camera.get("output_width", 1280))
    orientation = camera.get("orientation", 0)
    if orientation in (90, 270):
        sensor_width, sensor_height = sensor_height, sensor_width

    # Round the proportional height to an even number for formats like YUV420.
    height = max(2, 2 * round(width * sensor_height / sensor_width / 2))
    frame_duration = round(1_000_000 / float(camera.get("target_fps", 30.0)))
    return {
        **camera.get("parameters", {}),
        "camera": camera_id,
        "sensor_mode": sensor_mode,
        "width": width,
        "height": height,
        "orientation": orientation,
        "FrameDurationLimits": [frame_duration, frame_duration],
    }
