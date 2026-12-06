import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest
from iarc_flight.planning import FIELD_X, FIELD_Y, enu_to_ned, plan_path


@pytest.mark.parametrize("altitude", [2, 3, 4, 6])
def test_full_field_coverage_with_real_camera_geometry(altitude):
    root = Path(__file__).resolve().parents[5]
    camera = ET.parse(root / "gz-models/models/mono_cam/model.sdf").find(".//camera")
    horizontal = float(camera.findtext("horizontal_fov"))
    width = int(camera.findtext("image/width"))
    height = int(camera.findtext("image/height"))
    # Reserve the same 25% margin, ignoring the extra 0.1 m camera mount height.
    half_x = altitude * math.tan(horizontal / 2) * 0.75
    half_y = half_x * height / width
    path = plan_path(altitude)
    assert len(path) == 2 * math.ceil((FIELD_X[1] - FIELD_X[0]) / (2 * half_x))
    assert all(k.z == -altitude and k.yaw == 0 for k in path)
    for east in np.linspace(*FIELD_X, 80):
        for north in np.linspace(*FIELD_Y, 200):
            assert any(
                abs(east - a.y) <= half_x
                and min(a.x, b.x) - half_y <= north <= max(a.x, b.x) + half_y
                for a, b in zip(path[::2], path[1::2])
            )
    for i, (a, b) in enumerate(zip(path[::2], path[1::2])):
        assert a.y == b.y
        assert (b.x > a.x) == (i % 2 == 0)


def test_default_survey_uses_four_lanes():
    assert len(plan_path()) == 8


@pytest.mark.parametrize("altitude", [0, -1, math.inf, math.nan])
def test_invalid_altitude(altitude):
    with pytest.raises(ValueError):
        plan_path(altitude)


def test_coordinate_conversion_and_nonzero_origin():
    np.testing.assert_allclose(enu_to_ned((2, 3, 4), (1, 1, 1)), [2, 1, -3])
    path = plan_path(4, (2, 3, 1))
    assert path[0].x == 4  # World north=7, origin north=3.
    assert path[0].z == -4


def test_policy_can_be_replaced_without_modifying_the_flight_mode(monkeypatch):
    from iarc_flight import planning
    from iarc_flight.trajectories.min_snap import Keyframe

    target = Keyframe(x=10, y=2, z=-3, yaw=0)
    observations = object()
    monkeypatch.setattr(
        planning,
        "plan_path",
        lambda altitude, origin, mine_map: [target] if mine_map is observations else [],
    )
    planner = planning.SearchPlanner(mine_map=observations)
    planner.set_home([0, 0, -3])
    assert planner.waypoints == [target, planner.home]


def test_route_skips_only_coincident_points_and_keeps_close_waypoints(monkeypatch):
    from iarc_flight import planning
    from iarc_flight.trajectories.min_snap import Keyframe

    targets = [Keyframe(x=x, y=0, z=-3, yaw=0) for x in (0, 1, 1, 1.1)]
    monkeypatch.setattr(planning, "plan_path", lambda *args: targets)
    planner = planning.SearchPlanner()
    planner.set_home([0, 0, -3])
    assert [k.x for k in planner.waypoints] == [1, 1.1, 0]


def test_single_minsnap_passes_intermediate_waypoints_in_motion():
    from iarc_flight.trajectories.min_snap import Keyframe, MinSnapConfig

    trajectory = MinSnapConfig(
        keyframes=[Keyframe(x=x, y=0, z=-3, yaw=0, T=2) for x in (2, 4, 6)]
    ).build(np.array([0, 0, -3]), 0)
    for t, x in ((2, 2), (4, 4)):
        point = trajectory.sample(t)
        np.testing.assert_allclose(point.position, [x, 0, -3], atol=1e-8)
        assert np.linalg.norm(point.velocity) > 0.1
    np.testing.assert_allclose(trajectory.sample(6).velocity, 0, atol=1e-8)
