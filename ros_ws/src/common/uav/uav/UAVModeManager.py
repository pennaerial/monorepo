from time import monotonic

from px4_msgs.msg import VehicleStatus
from std_srvs.srv import Trigger
from vehicle_common.mission_loader import RuntimeMission, get_mission_path
from vehicle_common.mode_manager import ModeManager

from uav.modes.LandingMode import LandingMode
from uav.uav_mission_parameters import uav_mission
from uav.vehicles.AirframeClass import AirframeClass
from uav.vehicles.Multicopter import Multicopter
from uav.vehicles.UAV import UAV
from uav.vehicles.VTOL import VTOL

POST_DISARM_GRACE = 1.0  # s, stay up after disarm so DroneShare broadcasts armed=False


class UAVModeManager(ModeManager):
    """Mission manager for MAVLink/PX4 UAV vehicles."""

    vehicle: UAV

    def __init__(self, node_name: str = "mission") -> None:
        super().__init__(node_name)
        mission_spec = RuntimeMission.load_from_path(
            self.params.mode_map or get_mission_path("basic", "uav")
        )
        if UAV not in mission_spec._targets:
            raise ValueError(
                "UAVModeManager requires a UAV mission spec, received targets "
                f"{sorted(t.__name__ for t in mission_spec._targets)}."
            )

        camera_offsets = list(self.params.camera_mount_offsets)
        vehicle_name = self.params.vehicle_name.strip()
        self.servo_only = self.params.servo_only
        vehicle_class = AirframeClass.parse(self.params.vehicle_class)

        self.failsafe_trigger_service = self.create_service(
            Trigger, "mode_manager/failsafe", self.trigger_failsafe
        )

        vehicle_kwargs = {
            "camera_offsets": camera_offsets,
            "vehicle_name": vehicle_name,
        }

        # TODO: use dependency injection here instead
        if vehicle_class == AirframeClass.VTOL:
            self.vehicle = VTOL(self, **vehicle_kwargs)
        else:
            self.vehicle = Multicopter(self, **vehicle_kwargs)

        self.get_logger().info("Mission Node has started.")
        self._disarmed_at: float | None = None
        self.setup_modes(mission_spec)

    def load_params(self) -> uav_mission.Params:
        return uav_mission.ParamListener(self).get_params()

    def _auto_launch_ready(self) -> bool:
        if self.vehicle is None:
            return False
        return (
            self.vehicle.vehicle_status is not None
            and self.vehicle.vehicle_attitude is not None
            and self.vehicle.yaw is not None
            and self.vehicle.local_position is not None
            and self.vehicle.global_position is not None
            and bool(self.vehicle.flight_check)
        )

    def trigger_failsafe(self, request, response):
        self.get_logger().info("Failsafe triggered via service call")
        if self.vehicle is not None and hasattr(self.vehicle, "failsafe_trigger"):
            self.vehicle.failsafe_trigger = True
            self.vehicle.failsafe = self.vehicle.failsafe_px4 or self.vehicle.failsafe_trigger
        response.success = True
        response.message = "Failsafe triggered."
        return response

    def spin_once(self) -> None:
        current_time = monotonic()
        if self.vehicle is None:
            return

        if self.active_mode is None:
            self.switch_mode("start")

        if self.vehicle.failsafe:
            if not self.vehicle.emergency_landing:
                self.vehicle.hover()
                self.get_logger().warn("Failsafe: Switching to AUTO_LOITER mode.")
                self.vehicle.emergency_landing = True
            if (
                self.vehicle.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LOITER
                or self.vehicle.arm_state != VehicleStatus.ARMING_STATE_ARMED
            ):
                self.vehicle.land()
                self.get_logger().warn("FAILSAFE: Initiating landing.")
            return

        if self.servo_only:
            self.run_active_mode(current_time)
            return

        if not self.vehicle.origin_set:
            self.vehicle.set_origin()

        if self.vehicle.arm_state != VehicleStatus.ARMING_STATE_ARMED:
            self.get_logger().info(f"UAV is not armed. Current arm state: {self.vehicle.arm_state}")
            landed = (
                self.active_mode is not None
                and isinstance(self.get_active_mode(), LandingMode)
                and self.vehicle.nav_state != VehicleStatus.NAVIGATION_STATE_AUTO_LAND
            )
            unexpected = self.vehicle.attempted_takeoff and self.active_mode is not None
            if self._disarmed_at is not None or landed or unexpected:
                if self._disarmed_at is None:
                    self._disarmed_at = current_time
                    if landed:
                        self.get_logger().info("Successfully Landed UAV")
                    else:
                        self.get_logger().error(
                            "UAV disarmed unexpectedly after takeoff attempt. Terminating to prevent infinite cycle."
                        )
                        self.get_logger().error(
                            "This usually indicates preflight check failures or PX4 safety triggers."
                        )
                if current_time - self._disarmed_at < POST_DISARM_GRACE:
                    return
                if landed:
                    self.get_logger().info("Finishing Mission")
                self.destroy_node()
                return

            self.vehicle.arm()
            self.get_logger().info("Arming UAV")
            self.start_time = current_time
            return

        self._disarmed_at = None

        if self.vehicle.local_position is None or self.vehicle.global_position is None:
            return

        self.vehicle.publish_offboard_control_heartbeat_signal()
        self.run_active_mode(current_time)

        if self.vehicle.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LAND:
            self.get_logger().info("Landing", throttle_duration_sec=1.0)

    def handle_mode_state(self, state: str) -> None:
        if state == "error":
            self.get_logger().error(f"Error in mode {self.active_mode}. Switching to failsafe.")
            if self.vehicle is not None:
                self.vehicle.failsafe = True
            return
        if state == "terminate":
            self.get_logger().info("Mission has completed.")
            self.destroy_node()
            return
        super().handle_mode_state(state)
