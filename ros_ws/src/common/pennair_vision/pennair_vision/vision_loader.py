"""Load vision presets and resolve camera parameters when launching hardware."""

from pathlib import Path
from typing import Annotated, Self

import yaml
from pydantic import (
    BaseModel,
    ConfigDict,
    Field,
    NonNegativeFloat,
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


class CameraConfig(BaseModel):
    model_config = ConfigDict(extra="forbid")

    format: str
    width: PositiveInt
    height: PositiveInt | None = None
    orientation: int = Field(default=0, ge=0, le=270, multiple_of=90)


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


class VisionConfig(BaseModel):
    model_config = ConfigDict(extra="forbid")

    camera: CameraConfig | None = None
    manager: VisionManagerConfig = Field(default_factory=VisionManagerConfig)
    record_topics: list[Topic] = Field(default_factory=list)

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


def _detect_camera_model() -> str:
    """Read the first detected camera's sensor model, matching camera_ros's default selection."""
    try:
        import libcamera
    except ImportError as error:
        raise RuntimeError("Camera detection requires the libcamera Python bindings") from error

    camera_manager = libcamera.CameraManager.singleton()
    cameras = camera_manager.cameras
    if not cameras:
        raise RuntimeError("No cameras available")
    model = cameras[0].properties.get(libcamera.properties.Model, "unknown")
    return str(model).lower().split("_", 1)[0]  # e.g. imx219


def resolve_camera_params(camera: CameraConfig) -> dict[str, str | int]:
    """Resolve a hardware preset to the flat parameter mapping expected by camera_ros."""
    model = _detect_camera_model()
    if model not in SENSOR_MODES:
        raise ValueError(f"Unsupported camera model {model!r}")
    sensor_width, sensor_height = SENSOR_MODES[model]
    sensor_mode = f"{sensor_width}:{sensor_height}"
    height = camera.height
    if height is None:
        if camera.orientation in (90, 270):
            sensor_width, sensor_height = sensor_height, sensor_width
        # Round the proportional height to an even number for formats like YUV420.
        height = max(2, 2 * round(camera.width * sensor_height / sensor_width / 2))

    return {
        "format": camera.format,
        "width": camera.width,
        "height": height,
        "sensor_mode": sensor_mode,
        "orientation": camera.orientation,
    }
