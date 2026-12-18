"""Load vision presets and resolve ROS parameters for vision_manager and camera."""

import atexit
from pathlib import Path
from tempfile import NamedTemporaryFile
from typing import Annotated, Any, Self

import yaml
from pydantic import BaseModel, ConfigDict, Field, PositiveInt, StringConstraints

Name = Annotated[str, StringConstraints(strip_whitespace=True, min_length=1)]
Topic = Annotated[str, StringConstraints(pattern=r"^\S+$")]

# binned resolution used for 'sensor_mode' param in camera_node for efficient downsizing in hardware
# maps desired width->height to keep sensor aspect ratio and max FOV
# both values are intentionally divisible by 32 for YOLO stride length
CAMERA_MODELS: dict[str, tuple[str, dict[int, int]]] = {
    "imx219": (
        "1640:1232",  # 2x2 binned resolution from default of 3280x2464
        {
            640: 480,  # keep native 4:3 aspect ratio
            1024: 768,
            1280: 960,
            1408: 1056,
            1536: 1152,
        },
    ),
    "imx708": (
        "2304:1296",  # 2x2 binned resolution from default of 4608x2592
        {
            640: 360,  # keep native 16:9 aspect ratio
            1024: 576,
            1280: 720,
            1536: 864,
            1696: 954,
            2048: 1152,
            2304: 1296,
        },
    ),
}


class CameraConfig(BaseModel):
    model_config = ConfigDict(extra="forbid")

    format: str
    width: PositiveInt


class PluginConfig(BaseModel):
    """Configuration for a single vision plugin instance."""

    model_config = ConfigDict(extra="forbid")

    type: Name
    params: dict[str, Any] = Field(default_factory=dict)


class VisionConfig(BaseModel):
    model_config = ConfigDict(extra="forbid")

    camera: CameraConfig | None = None
    plugins: dict[str, PluginConfig] = Field(default_factory=dict)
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
    return str(model).lower()


def resolve_camera_params(
    camera: CameraConfig, config_directory: Path, cam_id: int
) -> dict[str, str | int]:
    """Resolve a hardware preset and its calibration for camera_ros."""
    model = _detect_camera_model()
    sensor = model.split("_", 1)[0]  # ex. imx219_noir -> imx219
    if sensor not in CAMERA_MODELS:
        raise ValueError(f"Unsupported camera model {model!r}")
    sensor_mode, width_to_heights = CAMERA_MODELS[sensor]
    width = camera.width
    if width not in width_to_heights:
        raise ValueError(
            f"Unsupported width {width} for {model}. Supported widths: {list(width_to_heights)}"
        )
    height = width_to_heights[width]

    path = config_directory / "camera_calibrations" / model / f"cam{cam_id}.yaml"
    calibration = yaml.safe_load(path.read_text(encoding="utf-8"))
    # scales intrinsic params based on desired width vs width during calibration
    scale = width / calibration["image_width"]
    if scale != 1:
        calibration["image_width"] = width
        calibration["image_height"] = height
        # scale first two rows of K and P accordingly
        for key in ("camera_matrix", "projection_matrix"):
            matrix = calibration[key]
            end = 2 * matrix["cols"]  # K: 3rows,3cols, P: 3rowsx4cols
            matrix["data"][:end] = [x * scale for x in matrix["data"][:end]]

        # create temporary yaml file to feed into camera_node for camera intrinsics
        with NamedTemporaryFile("w", suffix=".yaml", delete=False) as output:
            path = Path(output.name)
            atexit.register(path.unlink, missing_ok=True)
            yaml.safe_dump(calibration, output, sort_keys=False)

    return {
        "format": camera.format,
        "width": width,
        "height": height,
        "sensor_mode": sensor_mode,
        "camera_info_url": path.as_uri(),
    }
