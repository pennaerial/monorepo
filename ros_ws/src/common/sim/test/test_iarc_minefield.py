import math
import random
import struct
from pathlib import Path

import pytest
from pydantic import ValidationError
from sim.world_gen.iarc_world_node import (
    MINE_CLEARANCE,
    MINE_RADIUS,
    X_MAX,
    X_MIN,
    Y_MAX,
    Y_MIN,
    MinefieldConfig,
    generate_layout,
    segment_distance,
)


@pytest.mark.parametrize("seed", range(5))
def test_layout_is_bounded_separated_and_has_safe_crossing(seed):
    config = MinefieldConfig(seed=seed)
    layout = generate_layout(config)
    assert len(layout) == config.num_mines
    for i, (x, y, yaw) in enumerate(layout):
        assert X_MIN + MINE_RADIUS <= x <= X_MAX - MINE_RADIUS
        assert Y_MIN + MINE_RADIUS <= y <= Y_MAX - MINE_RADIUS
        assert -math.pi <= yaw <= math.pi
        assert all(math.hypot(x - px, y - py) >= config.min_spacing for px, py, _ in layout[:i])
        assert all(
            segment_distance((x, y), a, b) >= config.path_width / 2 + MINE_CLEARANCE + MINE_RADIUS
            for a, b in zip(config.safe_path, config.safe_path[1:])
        )


def test_seed_is_repeatable_and_does_not_change_global_random_state():
    state = random.getstate()
    a = generate_layout(MinefieldConfig(seed=17))
    assert a == generate_layout(MinefieldConfig(seed=17))
    assert a != generate_layout(MinefieldConfig(seed=18))
    assert random.getstate() == state


def test_empty_and_impossible_layouts():
    assert generate_layout(MinefieldConfig(num_mines=0)) == []
    with pytest.raises(ValueError, match="Could only place"):
        generate_layout(MinefieldConfig(seed=1, num_mines=2, min_spacing=1000))


@pytest.mark.parametrize(
    "params",
    [
        {"num_mines": -1},
        {"min_spacing": 0.01},
        {"path_width": float("nan")},
        {"safe_path": [[0, 6], [0, 96.44]]},
        {"safe_path": [[0, 5], [20, 40], [0, 96.44]]},
        {"safe_path": [[0, 5], [0, 90]]},
        {"num_mine": 10},
    ],
)
def test_invalid_config(params):
    with pytest.raises(ValidationError):
        MinefieldConfig(**params)


def test_segment_distance_handles_endpoints_and_degenerate_segments():
    assert segment_distance((1, 1), (0, 0), (2, 0)) == 1
    assert segment_distance((3, 0), (0, 0), (2, 0)) == 1
    assert segment_distance((3, 4), (0, 0), (0, 0)) == 5


def test_official_mesh_fits_clearance_radius():
    # Verify the real asset, including the SDF's mm scale and centring offset.
    import xml.etree.ElementTree as ET

    root = Path(__file__).resolve().parents[5] / "gz-models/models/iarc_mine"
    sdf = ET.parse(root / "model.sdf")
    visual = sdf.find(".//visual")
    offset = list(map(float, visual.findtext("pose").split()))
    scale = list(map(float, visual.findtext("geometry/mesh/scale").split()))
    data = (root / "meshes/IARC_PFM-1_mine.stl").read_bytes()
    triangles = struct.unpack_from("<I", data, 80)[0]
    assert len(data) == 84 + 50 * triangles
    for i in range(triangles):
        for j in range(3):
            x, y, z = struct.unpack_from("<fff", data, 84 + 50 * i + 12 + 12 * j)
            assert math.hypot(x * scale[0] + offset[0], y * scale[1] + offset[1]) < MINE_RADIUS
            assert 0 <= z * scale[2] < 0.022
