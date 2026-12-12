"""Load vision presets and resolve camera parameters when launching hardware."""

from pathlib import Path
from typing import Annotated, Any, Self

import yaml
from pydantic import (
    BaseModel,
    ConfigDict,
    Field,
    NonNegativeFloat,
    NonNegativeInt,
    PositiveInt,
    StringConstraints,
    field_validator,
)

Name = Annotated[str, StringConstraints(strip_whitespace=True, min_length=1)]
Topic = Annotated[str, StringConstraints(pattern=r"^\S+$")]


# 2x2 binning is sensor-resolution dependent
SENSOR_MODES: dict[str, tuple[int, int]] = {
    "imx219": (1640, 1232),  # picam 2: originally (3280, 2464)
    "imx708": (2304, 1296),  # picam 3: originally (4608, 2592)
}

class VisionConfig(BaseModel):
    model_config = ConfigDict(extra="forbid")

    camera: CameraConfig | None = None
    manager: VisionManagerConfig = Field(default_factory=VisionManagerConfig)
    recording: RecordingConfig = Field(default_factory=RecordingConfig)

    @classmethod
    def load_from_path(cls, path: Path | str, *, require_camera: bool = True) -> Self:
        """Validate the preset without probing hardware. Simulation may supply its own images."""
        try:
            with Path(path).open(encoding="utf-8") as file:
                vision = cls.model_validate(yaml.safe_load(file))
        except (OSError, yaml.YAMLError, ValueError) as error:
            raise ValueError(f"Cannot load {path}: {error}") from error

        if require_camera and vision.camera is None:
            raise ValueError(f"{path} must include a camera section for hardware launch")
        return vision

class CameraConfig(BaseModel):
    model_config = ConfigDict(extra="forbid")

    profile: Name = "auto"
    camera: NonNegativeInt | Name = 0
    output_width: PositiveInt = 1280
    output_height: PositiveInt | None = None
    target_fps: float = Field(default=30.0, gt=0, le=1_000_000)
    orientation: int = Field(default=0, ge=0, le=270, multiple_of=90)
    parameters: dict[str, Any] = Field(default_factory=dict)

    @field_validator("parameters")
    @classmethod
    def check_driver_parameters(cls, parameters: dict[str, Any]) -> dict[str, Any]:
        # Pass driver-specific controls through, but never silently overwrite one.
        derived = {"camera", "sensor_mode", "width", "height", "orientation", "FrameDurationLimits"}
        if conflicts := derived.intersection(parameters):
            raise ValueError(f"Camera parameters are already derived for {sorted(conflicts)}")
        if "format" in parameters:
            pixel_format = parameters["format"]
            if not isinstance(pixel_format, str) or not pixel_format.strip():
                raise ValueError("Camera format must be a nonempty string")
        return parameters


class VisionManagerConfig(BaseModel):
    """All active plugins share the manager's debug image rate limit."""

    model_config = ConfigDict(extra="forbid")

    plugins: list[Name] = Field(default_factory=list)
    debug_image_rate: NonNegativeFloat = 5.0

    @field_validator("plugins")
    @classmethod
    def unique_plugins(cls, plugins: list[str]) -> list[str]:
        # VisionManager keys its plugin instances by class name.
        if len(set(plugins)) != len(plugins):
            raise ValueError("Each plugin class can only be loaded once")
        return plugins


class RecordingConfig(BaseModel):
    model_config = ConfigDict(extra="forbid")

    enabled: bool = False
    topics: list[Topic] = Field(default_factory=list)

    @property
    def enabled_topics(self) -> list[str]:
        return self.topics if self.enabled else []


def get_available_vision_configs(config_directory: Path) -> dict[str, Path]:
    """Index installed presets by their launch keywords, just like mission names."""
    presets = config_directory / "vision"
    return {path.stem: path for path in presets.glob("*.yaml") if path.is_file()}


def get_vision_config_path(name_or_path: str | Path, config_directory: Path) -> Path:
    """Look up an installed preset first, then fall back to a YAML file path."""
    presets = get_available_vision_configs(config_directory)
    name = str(name_or_path)
    if name in presets:
        return presets[name].resolve()

    path = Path(name_or_path).expanduser().resolve()
    if not path.is_file() or path.suffix != ".yaml":
        raise FileNotFoundError(f"Expected an installed vision preset or a .yaml file: {name}")
    return path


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


def resolve_camera_params(camera: CameraConfig) -> dict[str, Any]:
    """Resolve a hardware preset to the flat parameter mapping expected by camera_ros."""
    profile = camera.profile
    camera_id = camera.camera
    if profile == "auto":
        camera_id, model = _detect_camera(camera_id)
        profile = model.split("_", 1)[0]

    if profile not in SENSOR_MODES:
        raise ValueError(
            f"Unknown camera profile {profile!r}. Available: {', '.join(SENSOR_MODES)}"
        )
    sensor_width, sensor_height = SENSOR_MODES[profile]
    sensor_mode = f"{sensor_width}:{sensor_height}"
    height = camera.output_height
    if height is None:
        if camera.orientation in (90, 270):
            sensor_width, sensor_height = sensor_height, sensor_width
        # Round the proportional height to an even number for formats like YUV420.
        height = max(2, 2 * round(camera.output_width * sensor_height / sensor_width / 2))

    frame_duration = round(1_000_000 / camera.target_fps)
    return {
        **camera.parameters,
        "camera": camera_id,
        "sensor_mode": sensor_mode,
        "width": camera.output_width,
        "height": height,
        "orientation": camera.orientation,
        "FrameDurationLimits": [frame_duration, frame_duration],
    }
