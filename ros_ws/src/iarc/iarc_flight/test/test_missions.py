"""Validates every checked-in iarc_flight mission YAML through RuntimeMission.load_from_path."""

from __future__ import annotations

from pathlib import Path

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("uav")
pytest.importorskip("vehicle_common")

import iarc_flight.modes  # noqa: E402, F401
import uav.modes  # noqa: E402, F401
from vehicle_common.mission_loader import RuntimeMission  # noqa: E402

MISSIONS_DIR = Path(__file__).resolve().parents[1] / "missions"
MISSION_FILES = sorted(MISSIONS_DIR.glob("*.yaml"))


@pytest.mark.parametrize("path", MISSION_FILES, ids=lambda p: p.name)
def test_mission_yaml_loads(path: Path):
    mission = RuntimeMission.load_from_path(path)
    assert mission.modes
    for name, mode in mission.modes.items():
        if mode.mode == "iarc_flight.TrackMode" and mode._validated_params.stop_on:
            target = mode.transitions.get("stop")
            assert target in mission.modes, (
                f"{path.name}: {name} has stop_on without stop transition"
            )
            assert mission.modes[target].mode == "iarc_flight.StopMode", (
                f"{path.name}: {name}.transitions.stop must target iarc_flight.StopMode"
            )
