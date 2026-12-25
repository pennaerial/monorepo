"""Tests for runtime/drone_tracker.py, which turns other drones' DroneState messages into
predicted positions in our local NED frame. The tracker has no ROS imports, so these tests run
anywhere. Messages are stand-ins with DroneState's field names.
"""

from __future__ import annotations

import math
import os
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from iarc_flight.runtime.drone_tracker import (
    R_EARTH,
    DroneTracker,
    from_local,
    to_local,
)

ORIGIN = (39.9522, -75.1932, 10.0)  # our EKF origin: lat, lon (deg), alt AMSL (m)


# lat, lon, alt of the point north/east/up metres from ORIGIN
def at(north: float, east: float, up: float) -> tuple[float, float, float]:
    lat0, lon0, alt0 = ORIGIN
    lat = lat0 + math.degrees(north / R_EARTH)
    lon = lon0 + math.degrees(east / (R_EARTH * math.cos(math.radians(lat0))))
    return lat, lon, alt0 + up


# Stand-in DroneState (same field names) for a drone north/east/up of ORIGIN
def state(
    name="uav_1",
    north=0.0,
    east=0.0,
    up=2.0,
    vel=(0.0, 0.0, 0.0),
    eph=0.0,
    epv=0.0,
    armed=True,
    tracking=False,
    plan_dt=0.0,
    plan_north=(),
    plan_east=(),
    plan_down=(),
):
    lat, lon, alt = at(north, east, up)
    return SimpleNamespace(
        vehicle_name=name,
        armed=armed,
        tracking=tracking,
        lat=lat,
        lon=lon,
        alt=alt,
        eph=eph,
        epv=epv,
        velocity_ned=list(vel),
        plan_dt=plan_dt,
        plan_north=list(plan_north),
        plan_east=list(plan_east),
        plan_down=list(plan_down),
    )


# Predictions at time now for us at p_now, with the controller's dt and horizon
def predictions(tracker, now, p_now=(0.0, 0.0, -2.0), max_drones=3, own_error=(0.0, 0.0)):
    return tracker.predictions(now, ORIGIN, np.array(p_now), 0.1, 20, max_drones, own_error)


# drone_tracker.py must not import ROS, so it can be tested without it. Checked in a fresh
# interpreter because this one may already have rclpy loaded
def test_imports_no_ros():
    code = "import sys, iarc_flight.runtime.drone_tracker; print('rclpy' in sys.modules)"
    pkg = str(Path(__file__).resolve().parents[1])
    env = dict(os.environ, PYTHONPATH=os.pathsep.join([pkg, os.environ.get("PYTHONPATH", "")]))
    out = subprocess.run([sys.executable, "-c", code], env=env, capture_output=True, text=True)
    assert out.returncode == 0, out.stderr
    assert out.stdout.strip() == "False"


class TestToLocal:
    # Our origin maps to (0, 0, 0), and 2 m higher maps to z = -2 (NED z points down)
    def test_origin_and_up(self):
        np.testing.assert_allclose(to_local(*ORIGIN, ORIGIN), 0.0, atol=1e-9)
        np.testing.assert_allclose(to_local(*at(0.0, 0.0, 2.0), ORIGIN), [0, 0, -2.0], atol=1e-9)

    # The flat-earth distance matches the exact great-circle distance to within 1 mm over 100 m
    @pytest.mark.parametrize("north,east", [(50.0, 0.0), (0.0, 50.0), (60.0, -80.0)])
    def test_matches_great_circle_distance(self, north, east):
        lat0, lon0, _ = ORIGIN
        lat, lon, alt = at(north, east, 0.0)
        p1, p2, dl = math.radians(lat0), math.radians(lat), math.radians(lon - lon0)
        a = math.sin((p2 - p1) / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
        exact = 2 * R_EARTH * math.asin(math.sqrt(a))
        assert abs(np.linalg.norm(to_local(lat, lon, alt, ORIGIN)[:2]) - exact) < 1e-3

    # Same result as the uav package's UAV.gps_to_local, so both put targets in the same frame
    def test_matches_uav_gps_to_local(self):
        uav = pytest.importorskip("uav.vehicles.UAV")
        target = at(30.0, -20.0, 3.0)
        theirs = uav.UAV.gps_to_local(SimpleNamespace(gps_origin=ORIGIN, node=None), target)
        np.testing.assert_allclose(to_local(*target, ORIGIN), theirs, atol=1e-9)


# from_local undoes to_local, so a ghost placed in metres lands where the avoiding drone expects
def test_from_local_inverts_to_local():
    ned = np.array([5.0, -3.0, -2.5])
    np.testing.assert_allclose(to_local(*from_local(ned, ORIGIN), ORIGIN), ned, atol=1e-6)


class TestTracker:
    # A new message from a drone replaces its old one
    def test_keeps_the_newest_per_drone(self):
        t = DroneTracker(timeout=0.5, gap_warn=0.15)
        t.update(state("uav_1", north=1.0), now=1.0)
        t.update(state("uav_1", north=2.0), now=1.0)
        (d,) = predictions(t, now=1.0)
        np.testing.assert_allclose(d.q[:, 0], [2.0, 0.0, -2.0], atol=1e-6)

    # A drone is fresh up to exactly timeout seconds after its last message and lost after that
    def test_fresh_and_lost_split_at_the_timeout(self):
        t = DroneTracker(timeout=0.5, gap_warn=0.15)
        t.update(state("uav_1"), now=0.0)
        t.update(state("uav_2"), now=0.4)
        fresh = [(m.vehicle_name, round(age, 6)) for m, age in t.fresh(now=0.5)]
        assert fresh == [("uav_1", 0.5), ("uav_2", 0.1)]  # exactly timeout old is still fresh
        assert t.lost(now=0.5, origin=ORIGIN, min_height=0.5) == []
        assert t.lost(now=0.51, origin=ORIGIN, min_height=0.5) == ["uav_1"]

    # A drone going silent while disarmed (even with altitude drift) or on the ground (just landed
    # before sending armed=False) isn't lost; an armed airborne one is
    def test_silent_while_disarmed_or_on_ground_is_not_lost(self):
        t = DroneTracker(timeout=0.5, gap_warn=0.15)
        t.update(state("uav_1", up=2.0, armed=True), now=0.0)
        t.update(state("uav_2", up=2.0, armed=False), now=0.0)
        t.update(state("uav_3", up=0.2, armed=True), now=0.0)
        assert t.lost(now=1.0, origin=ORIGIN, min_height=0.5) == ["uav_1"]

    # A disarmed drone counts as fresh for discovery, but is left out of flight predictions
    def test_disarmed_drone_is_discovered_but_not_predicted(self):
        t = DroneTracker(timeout=0.5, gap_warn=0.15)
        t.update(state("uav_1", east=2.0, armed=False), now=1.0)
        t.update(state("uav_2", east=5.0, armed=True), now=1.0)
        assert set(t.fresh_names(now=1.0)) == {"uav_1", "uav_2"}
        (d,) = predictions(t, now=1.0)
        np.testing.assert_allclose(d.q[:, 0], [0.0, 5.0, -2.0], atol=1e-6)

    # An unnamed message is rejected
    def test_empty_vehicle_name_is_ignored(self):
        t = DroneTracker(timeout=0.5, gap_warn=0.15)
        assert t.update(state(""), now=1.0) is None
        assert t.fresh_names(now=1.0) == []


class TestLinks:
    # Gaps over gap_warn are counted, the worst kept, and a gap over timeout is a dropout even
    # when went_silent never ran during it
    def test_gaps_and_dropouts(self):
        t = DroneTracker(timeout=0.5, gap_warn=0.15)
        for now in (0.0, 0.1, 0.3, 1.3):
            link = t.update(state(), now)
        assert (link.count, link.gaps, link.dropouts) == (4, 2, 1)
        assert link.worst_gap == pytest.approx(1.0) and link.silent_time == pytest.approx(1.0)

    # A silent drone is reported once, and coming back doesn't count the dropout twice
    def test_went_silent_once_per_dropout(self):
        t = DroneTracker(timeout=0.5, gap_warn=0.15)
        t.update(state(), 0.0)
        assert t.went_silent(1.0) == ["uav_1"] and t.went_silent(1.1) == []
        assert t.update(state(), 1.2).dropouts == 1


class TestPredictions:
    # A drone's lat/lon/alt lands at the right place in our frame, and its NED velocity is used as
    # is, since every drone's NED axes point the same way
    def test_position_and_velocity_in_our_frame(self):
        t = DroneTracker(timeout=0.5, gap_warn=0.15)
        t.update(state(north=4.0, east=1.0, up=3.0, vel=(0.0, 1.0, -0.5)), now=1.0)
        (d,) = predictions(t, now=1.0)
        assert d.q.shape == (3, 21)
        np.testing.assert_allclose(d.q[:, 0], [4.0, 1.0, -3.0], atol=1e-6)
        np.testing.assert_allclose(d.q[:, 20], [4.0, 3.0, -4.0], atol=1e-6)

    # A message 0.4 s old from a drone flying 2 m/s east puts it 0.8 m further east now
    def test_message_age_moves_the_drone_forward(self):
        t = DroneTracker(timeout=0.5, gap_warn=0.15)
        t.update(state(east=3.0, vel=(0.0, 2.0, 0.0)), now=5.0)
        (d,) = predictions(t, now=5.4)
        np.testing.assert_allclose(d.q[:, 0], [0.0, 3.8, -2.0], atol=1e-6)

    # Predictions come closest first and stop at max_drones
    def test_closest_first_up_to_max_drones(self):
        t = DroneTracker(timeout=0.5, gap_warn=0.15)
        for i, east in enumerate([9.0, 3.0, 6.0, 12.0]):
            t.update(state(f"uav_{i + 1}", east=east), now=1.0)
        preds = predictions(t, now=1.0, max_drones=3)
        assert [round(float(d.q[1, 0])) for d in preds] == [3, 6, 9]

    # Their position relative to ours carries both GPS errors, which add in quadrature, and the
    # message age goes along for the controller's drift margin
    def test_errors_combine_and_age_is_kept(self):
        t = DroneTracker(timeout=0.5, gap_warn=0.15)
        t.update(state(eph=0.3, epv=0.6), now=1.0)
        (d,) = predictions(t, now=1.25, own_error=(0.4, 0.8))
        assert (d.err_h, d.err_v, d.age) == pytest.approx((0.5, 1.0, 0.25))

    # A drone not heard from within the timeout gets no prediction
    def test_stale_drones_are_left_out(self):
        t = DroneTracker(timeout=0.5, gap_warn=0.15)
        t.update(state("uav_1", east=1.0), now=0.0)
        t.update(state("uav_2", east=4.0), now=0.9)
        (d,) = predictions(t, now=1.0)
        np.testing.assert_allclose(d.q[:, 0], [0.0, 4.0, -2.0], atol=1e-6)

    # A message with NaN or inf in any field is dropped, so the drone counts as unheard or silent.
    # One NaN reaching the controller would make every solve raise
    @pytest.mark.parametrize("field", ["lat", "lon", "alt", "eph", "epv", "velocity_ned"])
    def test_non_finite_message_is_ignored(self, field):
        t = DroneTracker(timeout=0.5, gap_warn=0.15)
        bad = state("uav_1")
        setattr(bad, field, [float("nan"), 0.0, 0.0] if field == "velocity_ned" else float("inf"))
        t.update(bad, now=1.0)
        assert t.fresh_names(now=1.0) == []
        assert predictions(t, now=1.0) == []

    # Shared relative 3D plans are shifted forward by age and hold at the last planned point
    def test_shared_plan_replaces_constant_velocity_and_shifts_by_age(self):
        t = DroneTracker(timeout=0.5, gap_warn=0.15, own_name="uav_2")
        msg = state(
            "uav_1",
            north=1.0,
            east=2.0,
            up=3.0,
            tracking=True,
            plan_dt=0.1,
            plan_north=[0.0, 1.0, 2.0],
            plan_east=[0.0, 0.0, 0.0],
            plan_down=[0.0, 0.0, 0.0],
        )
        t.update(msg, now=10.0)
        (d,) = t.predictions(10.05, ORIGIN, np.zeros(3), 0.1, 2, None, (0.0, 0.0))
        # At age=0.05 -> 0.5 m north offset; +0.1 -> 1.5 m; +0.2 -> clamped at 2.0 m
        np.testing.assert_allclose(d.q[0], [1.5, 2.5, 3.0], atol=1e-6)
        np.testing.assert_allclose(d.q[1], [2.0, 2.0, 2.0], atol=1e-6)
        np.testing.assert_allclose(d.q[2], [-3.0, -3.0, -3.0], atol=1e-6)
        assert d.yields is False  # uav_1 has lower ID than uav_2

    # Lowest ID wins: higher-ID tracking drone yields to us, non-tracking drone never yields,
    # and predictions stay sorted closest first
    def test_priority_by_drone_id_and_tracking_flag(self):
        t = DroneTracker(timeout=0.5, gap_warn=0.15, own_name="uav_2")
        t.update(state("uav_3", east=1.0, tracking=True), now=1.0)  # higher ID, tracking -> yields
        t.update(state("uav_4", east=2.0, tracking=False), now=1.0)  # not tracking -> must avoid
        t.update(state("uav_1", east=5.0, tracking=True), now=1.0)  # lower ID -> must avoid
        preds = t.predictions(1.0, ORIGIN, np.zeros(3), 0.1, 5, None, (0.0, 0.0))
        assert [(d.name, d.yields) for d in preds] == [
            ("uav_3", True),
            ("uav_4", False),
            ("uav_1", False),
        ]

    # Malformed or non-finite plans are rejected
    def test_rejects_malformed_or_nan_plan(self):
        t = DroneTracker(timeout=0.5, gap_warn=0.15)
        bad_len = state(
            "uav_1", plan_dt=0.1, plan_north=[0.0, 1.0], plan_east=[0.0], plan_down=[0.0]
        )
        bad_dt = state("uav_1", plan_dt=0.0, plan_north=[0.0], plan_east=[0.0], plan_down=[0.0])
        bad_nan = state(
            "uav_1", plan_dt=0.1, plan_north=[float("nan")], plan_east=[0.0], plan_down=[0.0]
        )
        for bad in (bad_len, bad_dt, bad_nan):
            assert t.update(bad, now=1.0) is None
        assert t.fresh_names(now=1.0) == []
