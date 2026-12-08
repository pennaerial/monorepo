"""Load standalone vision runs and resolve their single camera configuration."""

from pathlib import Path
from typing import Any, Literal

import yaml
from pydantic import BaseModel, ConfigDict, Field, field_validator


class CameraProfile(BaseModel):
    model_config = ConfigDict(extra="forbid")

    sensor_mode: str = Field(pattern=r"^[1-9][0-9]*:[1-9][0-9]*$")


class CameraProfiles(BaseModel):
    model_config = ConfigDict(extra="forbid")

    profiles: dict[str, CameraProfile]


class CameraConfig(BaseModel):
    model_config = ConfigDict(extra="forbid")

    profile: str = "auto"
    camera: int | str = 0
    output_width: int = Field(default=1280, gt=0)
    target_fps: float = Field(default=30.0, gt=0, le=1_000_000, allow_inf_nan=False)
    orientation: Literal[0, 90, 180, 270] = 0
    parameters: dict[str, Any] = Field(default_factory=dict)

    @field_validator("camera")
    @classmethod
    def validate_camera(cls, value):
        if isinstance(value, int) and value < 0:
            raise ValueError("camera index must be nonnegative")
        if isinstance(value, str) and not value:
            raise ValueError("camera ID must not be empty")
        return value

    @field_validator("parameters")
    @classmethod
    def validate_parameters(cls, value):
        # These values are resolved from the preset, so they must have one source.
        reserved = {
            "camera",
            "width",
            "height",
            "sensor_mode",
            "orientation",
            "FrameDurationLimits",
        }
        conflicts = reserved.intersection(value)
        if conflicts:
            raise ValueError(
                f"parameters cannot override resolved camera settings: {sorted(conflicts)}"
            )
        return value


class CameraPreset(BaseModel):
    model_config = ConfigDict(extra="forbid")

    camera: CameraConfig


class VisionConfig(BaseModel):
    model_config = ConfigDict(extra="forbid")

    plugins: list[str] = Field(default_factory=list)
    parameters: dict[str, Any] = Field(default_factory=dict)

    @field_validator("parameters")
    @classmethod
    def validate_parameters(cls, value):
        if "plugins" in value:
            raise ValueError("select plugins with vision.plugins")
        return value


class RecordingConfig(BaseModel):
    model_config = ConfigDict(extra="forbid")

    enabled: bool = False
    topics: list[str] = Field(default_factory=list)


class RunConfig(BaseModel):
    model_config = ConfigDict(extra="forbid")

    camera_config: Path
    vision: VisionConfig = Field(default_factory=VisionConfig)
    recording: RecordingConfig = Field(default_factory=RecordingConfig)


def _load_yaml(path: Path, model: type[BaseModel]):
    try:
        with path.open() as file:
            return model.model_validate(yaml.safe_load(file))
    except (OSError, ValueError, yaml.YAMLError) as error:
        raise ValueError(f"Cannot load configuration {path}: {error}") from error


def load_run_config(name_or_path: str, config_directory: Path) -> RunConfig:
    """Accept an installed run name or a path; preset paths are relative to the run."""
    path = Path(name_or_path).expanduser()
    if not path.is_file() and path.parent == Path("."):
        filename = path.name if path.suffix else f"{path.name}.yaml"
        path = config_directory / "runs" / filename
    path = path.resolve()
    run = _load_yaml(path, RunConfig)
    preset_path = run.camera_config.expanduser()
    run.camera_config = (path.parent / preset_path).resolve()
    if run.recording.enabled and not run.recording.topics:
        raise ValueError(f"{path}: recording.enabled requires a nonempty recording.topics list")
    return run


def load_camera_config(path: Path) -> CameraConfig:
    return _load_yaml(path, CameraPreset).camera


def _detect_camera(selector: int | str) -> tuple[str, str]:
    """Return the selected camera's stable ID and model without starting capture."""
    try:
        import libcamera
    except ImportError as error:
        raise ValueError(
            "Automatic camera profiles require the libcamera Python bindings. "
            "Install the Raspberry Pi libcamera package, or select an explicit profile in the preset."
        ) from error

    manager = libcamera.CameraManager.singleton()
    cameras = manager.cameras
    if isinstance(selector, int):
        if selector >= len(cameras):
            raise ValueError(
                f"Camera index {selector} is unavailable; found {len(cameras)} camera(s)"
            )
        camera = cameras[selector]
    else:
        camera = manager.get(selector)
        if camera is None:
            raise ValueError(f"Camera ID {selector!r} is unavailable")

    model = str(camera.properties.get(libcamera.properties.Model, "unknown")).lower()
    return camera.id, model


def resolve_camera_parameters(camera: CameraConfig, profiles_path: Path) -> dict[str, Any]:
    """Translate capture intent into camera_ros parameters once, before startup."""
    profiles = _load_yaml(profiles_path, CameraProfiles).profiles
    profile_name = camera.profile
    camera_id = camera.camera
    if profile_name == "auto":
        camera_id, model = _detect_camera(camera.camera)
        # Standard, wide and NoIR variants use the same sensor mode.
        profile_name = model.split("_", 1)[0]

    if profile_name not in profiles:
        raise ValueError(
            f"No camera profile for {profile_name!r}. Available profiles: {', '.join(profiles)}. "
            f"Add the sensor to {profiles_path} or choose an explicit profile in the preset."
        )

    sensor_mode = profiles[profile_name].sensor_mode
    sensor_width, sensor_height = map(int, sensor_mode.split(":"))
    if camera.orientation in (90, 270):
        sensor_width, sensor_height = sensor_height, sensor_width

    # Round to the nearest even height for formats such as YUV420. The driver
    # validates the final dimensions and reports any hardware adjustments.
    output_height = max(2, 2 * round(camera.output_width * sensor_height / sensor_width / 2))
    frame_duration = round(1_000_000 / camera.target_fps)
    return {
        **camera.parameters,
        "camera": camera_id,
        "sensor_mode": sensor_mode,
        "width": camera.output_width,
        "height": output_height,
        "orientation": camera.orientation,
        "FrameDurationLimits": [frame_duration, frame_duration],
    }
