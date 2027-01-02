import os
from abc import ABC, abstractmethod
from pathlib import Path
from time import time
from typing import Protocol, cast, runtime_checkable

from pydantic import BaseModel
from rclpy.node import Node
from std_srvs.srv import Trigger

from vehicle_common.mission_loader import RuntimeMission
from vehicle_common.mode import Mode
from vehicle_common.mode_loader import ModeRegistry
from vehicle_common.vehicle import Vehicle

MISSION_STARTED_MARKER_ENV = "PENNAIR_MISSION_STARTED_MARKER_PATH"


@runtime_checkable
class ModeManagerParams(Protocol):
    """Parameters every ModeManager subclass's schema must define.

    generate_parameter_library schemas can't be composed, so each package's
    *_mission_parameters.yaml repeats these fields. Keep them in sync.
    """

    vehicle_name: str
    auto_launch: bool


class ModeManager(Node, ABC):
    """Shared mission manager plumbing for a single bound vehicle."""

    def __init__(self, node_name: str) -> None:
        super().__init__(node_name)
        self.params = self.load_params()
        if not isinstance(self.params, ModeManagerParams):
            raise TypeError(
                f"{type(self).__name__}.load_params() must return params defining "
                "'vehicle_name' and 'auto_launch'; add them to the package's parameter schema."
            )
        self.vehicle: Vehicle | None = None
        self.modes: dict[str, Mode] = {}
        self.transitions: dict[str, dict[str, str]] = {}
        self.active_mode_label: str | None = None
        self.last_update_time = time()
        self.timer = None
        self.auto_launch = bool(self.params.auto_launch)
        self._auto_launch_timer = None
        self._runtime_vehicle_name = str(self.params.vehicle_name or "").strip().strip("/")
        self.start_mission_service = self.create_service(
            Trigger, "mode_manager/start_mission", self._start_mission_callback
        )
        self._clear_mission_started_marker()
        if self.auto_launch:
            self._auto_launch_timer = self.create_timer(0.1, self._maybe_auto_launch)

    # TODO(#386): base-class params are only checked at runtime, since each subclass
    # brings its own generated schema. Revisit whether shared params belong in a
    # vehicle_common schema loaded here, with subclasses adding their own on top.
    @abstractmethod
    def load_params(self) -> ModeManagerParams:
        """Declare, validate, and return this manager's ROS parameters."""

    @abstractmethod
    def spin_once(self) -> None:
        """Execute one iteration of the mode manager's control loop."""

    def get_active_mode(self) -> Mode:
        return self.modes[cast(str, self.active_mode_label)]

    def _mission_started_marker_path(self) -> Path:
        explicit_path = os.environ.get(MISSION_STARTED_MARKER_ENV, "").strip()
        if explicit_path:
            return Path(explicit_path)

        deploy_root = os.environ.get("DEPLOY_ROOT", "").strip()
        if deploy_root:
            return Path(deploy_root) / "state" / "mission-started"

        runtime_vehicle_name = str(getattr(self, "_runtime_vehicle_name", "") or "").strip()
        if runtime_vehicle_name:
            return Path("/tmp/pennair") / runtime_vehicle_name / "mission-started"
        return Path("/tmp/pennair/mission-started")

    def _write_mission_started_marker(self) -> None:
        marker_path = self._mission_started_marker_path()
        vehicle_name = str(getattr(self, "_runtime_vehicle_name", "") or "").strip()
        marker_text = f"started_at={time():.6f}\nvehicle_name={vehicle_name}\n"
        try:
            marker_path.parent.mkdir(parents=True, exist_ok=True)
            marker_path.write_text(marker_text, encoding="utf-8")
        except OSError as exc:
            self.get_logger().warn(f"Failed to write mission-start marker {marker_path}: {exc}")

    def _clear_mission_started_marker(self) -> None:
        marker_path = self._mission_started_marker_path()
        try:
            marker_path.unlink(missing_ok=True)
        except OSError as exc:
            self.get_logger().warn(f"Failed to clear mission-start marker {marker_path}: {exc}")

    def initialize_mode(self, mode_id: str, params: BaseModel) -> Mode:
        registered_mode = ModeRegistry.get().get_registered_mode(mode_id)
        mode_class = registered_mode.mode_cls
        instance = mode_class()
        instance.initialize(self, self.vehicle, params)
        return instance

    def setup_modes(self, runtime_mission: RuntimeMission) -> None:
        # runtime_mission is the parsed mission yaml
        for mode_label, runtime_mode in runtime_mission.modes.items():
            mode_instance = self.initialize_mode(runtime_mode.mode, runtime_mode._validated_params)
            self.modes[mode_label] = mode_instance
            self.get_logger().info(f"Mission mode label {mode_label!r} initialized.")
            self.transitions[mode_label] = runtime_mode.transitions

    def transition(self, outcome: str) -> str | None:
        # Look up the active mode's next step, leaving missing mappings for the caller to handle.
        mode_label = self.active_mode_label
        transition_target = self.transitions.get(mode_label or "", {}).get(outcome)
        if transition_target is None:
            self.get_logger().error(
                f"No transition from mode label {mode_label!r} for outcome {outcome!r}."
            )
            return
        else:
            self.get_logger().info(
                f"Mode label {mode_label!r} mapped outcome {outcome!r} "
                f"to transition target {transition_target!r}."
            )
            return transition_target

    def switch_mode(self, mode_label: str) -> None:
        if mode_label not in self.modes:
            self.get_logger().error(f"Mode label {mode_label!r} not found.")
            self.handle_mode_state("error")
            return

        if self.active_mode_label:
            previous_mode = self.get_active_mode()
            previous_mode.deactivate()

        self.active_mode_label = mode_label
        self.get_active_mode().activate()

    def run_active_mode(self, current_time: float) -> None:
        if not self.active_mode_label:
            return

        time_delta = current_time - self.last_update_time
        self.last_update_time = current_time
        mode = self.get_active_mode()
        try:
            mode.update(time_delta)
        except Exception as exc:
            self.get_logger().error(f"Error in mode {self.active_mode_label}: {exc}")
            self.handle_mode_state("error")
            return

        outcome = mode.check_status()
        self.handle_mode_state(outcome)

    def _deactivate_active_mode(self) -> None:
        if not self.active_mode_label:
            return

        mode_label = self.active_mode_label
        mode = self.modes.get(mode_label)
        self.active_mode_label = None
        if mode is None or not getattr(mode, "active", False):
            return

        try:
            mode.deactivate()
        except Exception as exc:
            self.get_logger().warn(f"Failed to deactivate mode {mode_label} during shutdown: {exc}")

    def _stop_vehicle(self) -> None:
        if self.vehicle is None:
            return
        stop_method = getattr(self.vehicle, "stop", None)
        if callable(stop_method):
            try:
                stop_method()
            except Exception as exc:
                self.get_logger().warn(f"Failed to stop vehicle during shutdown: {exc}")

    def _start_mission_callback(self, request, response):
        started = self.start_mission()
        response.success = True
        response.message = "Starting Mission!" if started else "Mission already started."
        return response

    def start_mission(self) -> bool:
        if self.timer is not None:
            return False
        self._cancel_auto_launch_timer()
        self.last_update_time = time()
        self.get_logger().info("MODE MANAGER | Starting Mission!")
        self.timer = self.create_timer(0.1, self.spin_once)
        self._write_mission_started_marker()
        return True

    def _cancel_auto_launch_timer(self) -> None:
        if self._auto_launch_timer is None:
            return
        cancel = getattr(self._auto_launch_timer, "cancel", None)
        if callable(cancel):
            cancel()
        self._auto_launch_timer = None

    def _auto_launch_ready(self) -> bool:
        return True

    def _maybe_auto_launch(self) -> None:
        if self.timer is not None:
            self._cancel_auto_launch_timer()
            return
        if not self._auto_launch_ready():
            return
        self.get_logger().info("MODE MANAGER | Auto-launch conditions satisfied.")
        self.start_mission()

    def handle_mode_state(self, outcome: str) -> None:
        if outcome == "error":
            self.get_logger().error(
                f"Error in mode {self.active_mode_label}. Switching to safe stop behavior."
            )
            self._clear_mission_started_marker()
            self._deactivate_active_mode()
            self._stop_vehicle()
        elif outcome == "terminate":
            self.get_logger().info("Mission has completed.")
            self._clear_mission_started_marker()
            self._deactivate_active_mode()
            self._stop_vehicle()
            # self.destroy_node()
        elif outcome != "continue":
            transition_target = self.transition(outcome)
            if transition_target is None:
                self.handle_mode_state("error")
            elif transition_target == "terminate":
                self.handle_mode_state("terminate")
            else:
                self.switch_mode(transition_target)
