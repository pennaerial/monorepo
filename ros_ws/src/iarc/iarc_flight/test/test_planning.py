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
    sweep_segments = [(a, b) for a, b in zip(path, path[1:]) if a.y == b.y]
    lanes = list(dict.fromkeys(a.y for a, _ in sweep_segments))
    assert len(lanes) == math.ceil((FIELD_X[1] - FIELD_X[0]) / (2 * half_x))
    assert all(k.z == -altitude for k in path)
    for east in np.linspace(*FIELD_X, 80):
        for north in np.linspace(*FIELD_Y, 200):
            assert any(
                abs(east - a.y) <= half_x
                and min(a.x, b.x) - half_y <= north <= max(a.x, b.x) + half_y
                for a, b in sweep_segments
            )
    for i, east in enumerate(lanes):
        assert all((b.x > a.x) == (i % 2 == 0) for a, b in sweep_segments if a.y == east)


def test_default_route_matches_scaled_reference_mission():
    import yaml

    mission = yaml.safe_load(
        (Path(__file__).parents[1] / "missions/iarc_boustrophedon_minsnap.yaml").read_text()
    )
    reference = mission["modes"]["boustrophedon"]["params"]["trajectory"]["keyframes"]
    path = plan_path()
    assert len(path) == 79
    for a, b in zip(path, path[1:]):
        assert math.hypot(b.x - a.x, b.y - a.y) <= 5.0
    # Exclude crossing midpoints; retain each lane's first point and its thirds.
    lanes = sorted({p.y for p in path if p.mode == "scan"})
    lane_points = [p for p in path if p.y in lanes]
    template_points = [p for i, p in enumerate(lane_points) if i % 19 in (0, 6, 12, 18)]
    assert len(template_points) == len(reference) == 16
    near, far = FIELD_Y[0] + 2, FIELD_Y[1] - 2
    for waypoint, original in zip(template_points, reference):
        assert waypoint.x == pytest.approx(near + original["x"] / 15 * (far - near))
        assert waypoint.y == pytest.approx(-9.144 + original["y"] / 5 * 6.096)
        assert waypoint.yaw == pytest.approx(original["yaw"], abs=1e-5)
        assert waypoint.mode == original["mode"]


@pytest.mark.parametrize("altitude", [0, -1, math.inf, math.nan])
def test_invalid_altitude(altitude):
    with pytest.raises(ValueError):
        plan_path(altitude)


def test_coordinate_conversion_and_nonzero_origin():
    np.testing.assert_allclose(enu_to_ned((2, 3, 4), (1, 1, 1)), [2, 1, -3])
    path = plan_path(4, (2, 3, 1))
    assert path[0].x == 4  # World north=7, origin north=3.
    assert path[0].z == -4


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


def test_reference_pattern_builds_one_continuous_trajectory():
    from iarc_flight.trajectories.min_snap import MinSnapConfig

    path = plan_path()
    trajectory = MinSnapConfig(
        keyframes=path,
        time_optimal=True,
        v_max={"scan": 3, "move": 5},
        a_max={"scan": 1, "move": 3},
    ).build(np.array([0, 0, -4]), 0)
    times = np.linspace(trajectory.durations[0], trajectory.total_time, 10000)
    positions = np.array([trajectory.sample(t).position for t in times])
    assert np.all((positions[:, 0] >= FIELD_Y[0]) & (positions[:, 0] <= FIELD_Y[1]))
    assert np.all((positions[:, 1] >= FIELD_X[0]) & (positions[:, 1] <= FIELD_X[1]))
    for t, waypoint in zip(np.cumsum(trajectory.durations), path):
        np.testing.assert_allclose(
            trajectory.sample(t).position, [waypoint.x, waypoint.y, waypoint.z], atol=1e-7
        )
    np.testing.assert_allclose(trajectory.sample(trajectory.total_time).velocity, 0, atol=1e-7)
