import pytest
import yaml
from mock_classes import (
    MockParams,
    MockVehicle,
    MockVerticalTakeoffParams,
)
from pydantic import ValidationError
from vehicle_common.mission_loader import RuntimeMission, RuntimeMode
from vehicle_common.mode_loader import ModeRegistry, ParamsBase

mode_registry = ModeRegistry.get()

mock_mode_yaml = """
mode: mock
params: {}
transitions: {}
"""


def test_mode_validate():
    mode_dict = yaml.safe_load(mock_mode_yaml)
    runtime_mode = RuntimeMode.model_validate(mode_dict)
    assert runtime_mode.mode == "mock"
    assert runtime_mode.transitions == {}
    assert runtime_mode.params == {}
    assert runtime_mode._validated_params == MockParams()
    assert runtime_mode._registered == mode_registry.get_registered_mode("mock")


mock_mission_yaml = """
modes:
  start:
    mode: mock.VerticalTakeoffMode
    params:
      takeoff_height: 10.0
      takeoff_method: OFFBOARD
    transitions:
      complete: loiter
  loiter:
    mode: mock.loiter
    params: {}
    transitions: {}
"""


def test_runtime_mission_parses_modes():
    mission = RuntimeMission.model_validate(yaml.safe_load(mock_mission_yaml))

    assert set(mission.modes) == {"start", "loiter"}
    takeoff = mission.modes["start"]
    assert takeoff.mode == "mock.VerticalTakeoffMode"
    assert takeoff.transitions == {"complete": "loiter"}
    assert takeoff._registered == mode_registry.get_registered_mode("mock.VerticalTakeoffMode")
    assert takeoff._validated_params == MockVerticalTakeoffParams(
        takeoff_height=10.0, takeoff_method="OFFBOARD"
    )

    loiter = mission.modes["loiter"]
    assert loiter.mode == "mock.loiter"
    assert loiter.transitions == {}
    assert loiter._registered == mode_registry.get_registered_mode("mock.loiter")
    assert mission._targets == {MockVehicle}


mission_no_params_field = """
modes:
  start:
    mode: no_params
"""


def test_missing_params_defaults_to_empty():
    mission = RuntimeMission.model_validate(yaml.safe_load(mission_no_params_field))
    runtime_mode = mission.modes["start"]

    assert runtime_mode.params == {}
    assert runtime_mode._validated_params == ParamsBase()
    assert runtime_mode.transitions == {}


def test_runtime_mission_forbids_extra_fields():
    with pytest.raises(ValidationError):
        RuntimeMission.model_validate({"modes": {"start": {"mode": "mock"}}, "unexpected": "field"})


def test_runtime_mode_forbids_extra_fields():
    with pytest.raises(ValidationError):
        RuntimeMode.model_validate({"mode": "mock", "unexpected": "field"})


bad_mission = """
modes:
  start:
    mode: does.not.exist
    params: {}
    transitions: {}
"""


def test_runtime_mission_unknown_mode_id_raises():
    with pytest.raises(KeyError):
        RuntimeMission.model_validate(yaml.safe_load(bad_mission))


bad_params = """
modes:
  start:
    mode: mock.VerticalTakeoffMode
    params:
      takeoff_height: not-a-number
    transitions: {}
"""


def test_runtime_mission_invalid_params_raises():
    with pytest.raises(ValidationError):
        RuntimeMission.model_validate(yaml.safe_load(bad_params))


missing_required_params = """
modes:
  start:
    mode: mock.required_params
"""


def test_missing_params_fails_with_required_model():
    with pytest.raises(ValidationError):
        RuntimeMission.model_validate(yaml.safe_load(missing_required_params))


@pytest.mark.parametrize(
    ("modes", "message"),
    [
        ({}, "Mission must define a 'start' mode label."),
        ({"typo": {"mode": "mock"}}, "Mission must define a 'start' mode label."),
        (
            {"start": {"mode": "mock.VerticalTakeoffMode", "transitions": {"complete": "missing"}}},
            "Mode label 'start' outcome 'complete' has unknown transition target 'missing'.",
        ),
        (
            {"start": {"mode": "mock.VerticalTakeoffMode", "transitions": {"completed": "start"}}},
            "Mode label 'start' has unknown outcome 'completed'.",
        ),
    ],
)
def test_runtime_mission_rejects_invalid_transition_graph(modes, message):
    with pytest.raises(ValidationError, match=message):
        RuntimeMission.model_validate({"modes": modes})


def test_runtime_mission_allows_unmapped_declared_transition():
    mission = RuntimeMission.model_validate(
        {"modes": {"start": {"mode": "mock.VerticalTakeoffMode"}}}
    )

    assert mission.modes["start"].transitions == {}
