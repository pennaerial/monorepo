from unittest.mock import Mock

import pytest
from mock_classes import MockVerticalTakeoffParams
from vehicle_common.mission_loader import RuntimeMission
from vehicle_common.mode_manager import ModeManager


class ModeManagerHarness(ModeManager):
    """Exercise mission logic without initializing a ROS node."""

    def __init__(self):
        self.modes = {}
        self.transitions = {}
        self.active_mode_label = None
        self.last_update_time = 0.0
        self.vehicle = Mock()
        self.logger = Mock()
        self.initialize_mode = Mock(side_effect=lambda *_: Mock(active=True))
        self._clear_mission_started_marker = Mock()

    def load_params(self):
        raise NotImplementedError

    def spin_once(self):
        raise NotImplementedError

    def get_logger(self):
        return self.logger


@pytest.mark.parametrize("transitions", [{}, {"complete": "missing"}])
def test_unresolved_transition_stops_mission(transitions):
    manager = ModeManagerHarness()
    mode = Mock(active=True)
    mode.check_status.return_value = "complete"
    manager.active_mode_label = "start"
    manager.modes["start"] = mode
    manager.transitions["start"] = transitions

    manager.run_active_mode(1.0)

    assert manager.active_mode_label is None
    manager.vehicle.stop.assert_called_once()
    mode.deactivate.assert_called_once()


def test_mission_follows_valid_transitions_and_terminates():
    manager = ModeManagerHarness()
    mission = RuntimeMission(
        modes={
            "start": {"mode": "mock.VerticalTakeoffMode", "transitions": {"complete": "land"}},
            "land": {"mode": "mock.VerticalTakeoffMode", "transitions": {"complete": "terminate"}},
        }
    )
    manager.setup_modes(mission)
    manager.initialize_mode.assert_any_call("mock.VerticalTakeoffMode", MockVerticalTakeoffParams())
    manager.switch_mode("start")

    manager.handle_mode_state("complete")
    assert manager.active_mode_label == "land"
    manager.modes["start"].deactivate.assert_called_once()
    manager.modes["land"].activate.assert_called_once()

    manager.handle_mode_state("complete")
    assert manager.active_mode_label is None
    manager.vehicle.stop.assert_called_once()
