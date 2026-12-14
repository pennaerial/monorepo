from types import SimpleNamespace

import numpy as np
import pytest
from iarc_flight.tools.mine_map_compare import capture_truth, compare_maps, coordinates


def detected(*east):
    return {
        "frame": "local_ned",
        "world_origin_enu": [0, 0, 0],
        "search_complete": True,
        "mines": [{"id": i, "position": [0, x, 0]} for i, x in enumerate(east)],
    }


def truth(*east):
    return {
        "frame": "world_enu",
        "mines": [{"id": f"mine_{i}", "position": [x, 0, 0]} for i, x in enumerate(east)],
    }


def test_world_origin_and_ned_axes_are_applied_without_fitted_alignment():
    payload = detected(3)
    payload["world_origin_enu"] = [10, 20, 2]
    payload["mines"][0]["position"] = [4, 3, -5]
    np.testing.assert_allclose(coordinates(payload, "local_ned"), [[13, 24, 7]])


def test_duplicate_estimates_cannot_inflate_recall():
    report = compare_maps(detected(0.02, -0.04, 3), truth(0, 10))
    assert report["matched_count"] == 1
    assert report["extra_estimates"] == 2
    assert report["missed_count"] == 1
    assert report["precision"] == pytest.approx(1 / 3)
    assert report["recall"] == 0.5
    assert report["matched_rmse_m"] == pytest.approx(0.02)
    assert report["matches"][0]["detection_id"] == 0


def test_assignment_maximizes_valid_matches_before_minimizing_error():
    # Greedy nearest matching would assign 0.05 to 0 and leave -0.1 unmatched.
    report = compare_maps(detected(0.05, -0.1), truth(0, 0.2), radius=0.2)
    assert report["matched_count"] == 2
    assert report["extra_estimates"] == report["missed_count"] == 0
    assert [(m["detection_index"], m["truth_index"]) for m in report["matches"]] == [(0, 1), (1, 0)]


@pytest.mark.parametrize(
    "estimates,actual,counts", [([], [1], (0, 0, 1)), ([1], [], (0, 1, 0)), ([], [], (0, 0, 0))]
)
def test_empty_maps(estimates, actual, counts):
    report = compare_maps(detected(*estimates), truth(*actual))
    assert (report["matched_count"], report["extra_estimates"], report["missed_count"]) == counts
    assert report["matched_rmse_m"] is None


@pytest.mark.parametrize("radius", [0, -1, float("nan"), float("inf")])
def test_invalid_radius(radius):
    with pytest.raises(ValueError, match="radius"):
        compare_maps(detected(0), truth(0), radius)


def test_wrong_frames_and_nonfinite_positions_are_rejected():
    with pytest.raises(ValueError, match="Expected local_ned"):
        compare_maps(truth(0), truth(0))
    with pytest.raises(ValueError, match="finite"):
        compare_maps(detected(float("nan")), truth(0))


def test_capture_uses_only_read_only_scene_service(monkeypatch):
    calls = []

    def request(command, **kwargs):
        calls.append(command)
        return SimpleNamespace(
            stdout="""
model {name: "ground_plane"}
model {name: "iarc_mine_0001" pose {position {x: 2 y: 3 z: 0.001}}}
model {name: "x500_mono_cam_down_0"}
"""
        )

    monkeypatch.setattr("iarc_flight.tools.mine_map_compare.subprocess.run", request)
    payload = capture_truth()
    assert payload["frame"] == "world_enu"
    assert payload["mines"] == [{"id": "iarc_mine_0001", "position": [2, 3, 0.001]}]
    assert calls[0][0:4] == ["gz", "service", "-s", "/world/iarc/scene/info"]
