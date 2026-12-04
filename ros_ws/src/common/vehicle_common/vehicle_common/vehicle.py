from abc import ABC, abstractmethod
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from rclpy.node import Node
else:
    # Avoid forcing ROS imports on pure-Python spec loaders; Node is type-hint only.
    Node = object


class Vehicle(ABC):
    """Abstract control target for mission modes."""

    def __init__(
        self,
        node: Node,
        name: str,
        *,
        has_camera: bool = False,
        camera_namespace: str | None = None,
        image_topic: str | None = None,
        camera_info_topic: str | None = None,
        camera_service_name: str | None = None,
        px4_topic_prefix: str = "fmu",
    ):
        self.node = node
        self.px4_topic_prefix = px4_topic_prefix.rstrip("/")
        self.name = name
        self.has_camera = bool(has_camera)
        self.camera_namespace = self._normalize_namespace(camera_namespace)
        self.image_topic = None
        self.camera_info_topic = None
        self.camera_service_name = None
        if self.has_camera:
            self.image_topic = image_topic or self._default_camera_path("camera")
            self.camera_info_topic = camera_info_topic or self._default_camera_path("camera_info")
            self.camera_service_name = camera_service_name or self._default_camera_path(
                "camera_data"
            )

    @staticmethod
    def _normalize_namespace(namespace: str | None) -> str | None:
        if namespace is None:
            return None
        normalized = str(namespace).strip().strip("/")
        if not normalized:
            return None
        return f"/{normalized}"

    def _default_camera_path(self, suffix: str) -> str | None:
        if not self.has_camera:
            return None
        return self.namespaced_path(suffix)

    def px4_transport_path(self, suffix: str) -> str:
        clean_suffix = suffix.lstrip("/")
        return f"{self.px4_topic_prefix}/{clean_suffix}"

    @property
    def logger(self):
        return self.node.get_logger()

    def namespaced_path(self, suffix: str, *, namespace: str | None = None) -> str:
        clean_suffix = suffix.lstrip("/")
        if namespace is None:
            return clean_suffix
        resolved_namespace = str(namespace).strip()
        if not resolved_namespace:
            return clean_suffix
        if resolved_namespace.startswith("/"):
            return f"{resolved_namespace.rstrip('/')}/{clean_suffix}"
        return f"{resolved_namespace.strip('/')}/{clean_suffix}"

    @abstractmethod
    def stop(self) -> None:
        """Cease active motion in a target-appropriate way."""
