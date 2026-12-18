"""Tests for runtime/drones.py (DroneShare) and the drone parts of TrackMode, on a fake node:
publishing our DroneState, listening to the other drones, and when TrackMode stops with
drone_loss. Needs a sourced ROS install with iarc_interfaces built; skips itself otherwise.
"""

from __future__ import annotations

import math
import time
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip("rclpy")
pytest.importorskip("iarc_interfaces")
pytest.importorskip("uav")

from builtin_interfaces.msg import Time  # noqa: E402
from iarc_flight.modes.track_mode import TrackMode, TrackParams  # noqa: E402
from iarc_flight.runtime.drone_tracker import R_EARTH  # noqa: E402
from iarc_flight.runtime.drones import SHARED_QOS, DroneShare  # noqa: E402
from iarc_interfaces.msg import DroneState  # noqa: E402
from pydantic import ValidationError  # noqa: E402

ORIGIN = (39.9522, -75.1932, 10.0)


# lat, lon, alt of the point north/east/up metres from origin
def at(north: float, east: float, up: float, origin=ORIGIN) -> tuple[float, float, float]:
    lat0, lon0, alt0 = origin
    lat = lat0 + math.degrees(north / R_EARTH)
    lon = lon0 + math.degrees(east / (R_EARTH * math.cos(math.radians(lat0))))
    return lat, lon, alt0 + up


class FakeNode:
    """Records what DroneShare creates. The clock is set by hand."""

    # Clock starts at 100 s, nothing created yet
    def __init__(self) -> None:
        self.t = 100.0
        self.publishers, self.subscriptions, self.timers = [], [], []
        self.logs: list[str] = []

    # Clock whose now() is self.t, with to_msg() for message stamps
    def get_clock(self):
        stamp = SimpleNamespace(nanoseconds=int(self.t * 1e9))
        stamp.to_msg = lambda: Time(sec=int(self.t))
        return SimpleNamespace(now=lambda: stamp)

    # Logger that keeps every info and warning line in .logs
    def get_logger(self):
        keep = lambda line, **kwargs: self.logs.append(line)  # noqa: E731
        return SimpleNamespace(warning=keep, info=keep)

    # Publisher that keeps everything published in .sent
    def create_publisher(self, msg_type, topic, qos):
        pub = SimpleNamespace(topic=topic, qos=qos, sent=[])
        pub.publish = pub.sent.append
        self.publishers.append(pub)
        return pub

    # Subscription whose callback a test calls by hand
    def create_subscription(self, msg_type, topic, callback, qos):
        sub = SimpleNamespace(topic=topic, callback=callback, qos=qos)
        self.subscriptions.append(sub)
        return sub

    # Timer that never fires; tests call publish() directly
    def create_timer(self, period, callback):
        self.timers.append(SimpleNamespace(period=period, callback=callback))


# PX4 VehicleLocalPosition fields DroneShare reads, for a drone at (0, 0, -2)
def local_position(origin=ORIGIN, valid=True, vel=(0.0, 0.0, 0.0)):
    return SimpleNamespace(
        x=0.0, y=0.0, z=-2.0, vx=vel[0], vy=vel[1], vz=vel[2], eph=0.02, epv=0.03,
        xy_global=valid, z_global=valid,
        ref_lat=origin[0] if valid else 0.0, ref_lon=origin[1] if valid else 0.0,
        ref_alt=origin[2] if valid else 0.0,
    )  # fmt: skip


# PX4 VehicleGlobalPosition fields DroneShare reads, for a point north/east/up of origin
def global_position(north=0.0, east=0.0, up=2.0, lat_lon_valid=True, alt_valid=True, origin=ORIGIN):
    lat, lon, alt = at(north, east, up, origin)
    return SimpleNamespace(
        lat=lat, lon=lon, alt=alt, eph=0.02, epv=0.03,
        lat_lon_valid=lat_lon_valid, alt_valid=alt_valid,
    )  # fmt: skip


# DroneShare for the named drone on its own fake node; returns (share, node, vehicle)
def share(name="uav_0"):
    node = FakeNode()
    vehicle = SimpleNamespace(name=name, global_position=None, local_position=None)
    return DroneShare(node, vehicle), node, vehicle


# DroneState from the named drone, north/east/up of ORIGIN
def message(name="uav_1", north=0.0, east=0.0, up=2.0):
    msg = DroneState()
    msg.vehicle_name = name
    msg.lat, msg.lon, msg.alt = at(north, east, up)
    return msg


class TestDroneShare:
    # Every TrackMode in a mission gets the same DroneShare, so we publish once, not once per mode
    def test_one_per_node(self):
        node = FakeNode()
        vehicle = SimpleNamespace(name="uav_0")
        assert DroneShare.get(node, vehicle) is DroneShare.get(node, vehicle)

    # We publish on the absolute /uav_<n>/shared/state at 10 Hz. Only /uav_<n>/shared/ topics cross
    # the Zenoh bridge between drones
    def test_publisher(self):
        drones, node, _ = share("uav_3")
        (pub,) = node.publishers
        assert pub.topic == "/uav_3/shared/state"
        assert pub.qos is SHARED_QOS
        assert [t.period for t in node.timers if t.callback == drones.publish] == [0.1]

    # Best effort, volatile, depth 1: lost positions are not resent, and old ones are not replayed
    # to a drone that joins late
    def test_qos_keeps_only_the_newest(self):
        from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSReliabilityPolicy

        assert SHARED_QOS.reliability == QoSReliabilityPolicy.BEST_EFFORT
        assert SHARED_QOS.durability == QoSDurabilityPolicy.VOLATILE
        assert (SHARED_QOS.history, SHARED_QOS.depth) == (QoSHistoryPolicy.KEEP_LAST, 1)

    # Nothing is published until PX4's global position is valid. UAV's early raw-GPS copies have
    # the valid flags left False, so they are never shared
    def test_publishes_nothing_without_a_valid_global_position(self):
        s, node, vehicle = share()
        s.publish()
        vehicle.local_position = local_position()
        for flags in ({"lat_lon_valid": False}, {"alt_valid": False}):
            vehicle.global_position = global_position(**flags)
            s.publish()
        assert node.publishers[0].sent == []

    # The published DroneState carries our name, a counting seq, the EKF position and accuracy, our
    # NED velocity and the time
    def test_message_fields(self):
        s, node, vehicle = share("uav_2")
        vehicle.local_position = local_position(vel=(1.0, 2.0, -0.5))
        vehicle.global_position = gp = global_position(north=3.0, east=4.0)
        for _ in range(2):
            s.publish()
        first, second = node.publishers[0].sent
        assert (first.vehicle_name, first.seq, second.seq) == ("uav_2", 0, 1)
        assert (first.lat, first.lon) == (gp.lat, gp.lon)
        assert first.alt == pytest.approx(gp.alt)
        assert (first.eph, first.epv) == pytest.approx((0.02, 0.03))
        np.testing.assert_allclose(first.velocity_ned, [1.0, 2.0, -0.5])
        assert first.stamp.sec == 100

    # follow subscribes to each other drone once, never to ourselves, across repeated calls
    def test_follow_skips_us_and_duplicates(self):
        s, node, _ = share("uav_0")
        s.follow(["uav_0", "uav_1", "uav_2"])
        s.follow(["uav_1", "uav_3"])
        assert [sub.topic for sub in node.subscriptions] == [
            "/uav_1/shared/state",
            "/uav_2/shared/state",
            "/uav_3/shared/state",
        ]

    # Without a valid PX4 origin, predictions is None (unknown), not [] (nobody). With
    # ref_lat/ref_lon still 0, every drone would land thousands of km away
    def test_no_predictions_without_a_gps_origin(self):
        s, _, vehicle = share()
        s.on_state(message(east=5.0))
        assert s.predictions(0.1, 20, 3) is None
        vehicle.local_position = local_position(valid=False)
        assert s.predictions(0.1, 20, 3) is None
        vehicle.local_position = local_position()
        assert len(s.predictions(0.1, 20, 3)) == 1

    # End to end: uav_1's origin is 5 m east of ours. What it publishes must land 5 m east in our
    # frame, moved forward by the message's 0.1 s age
    def test_two_drones_with_different_origins(self):
        a, node_a, veh_a = share("uav_0")
        b, node_b, veh_b = share("uav_1")
        origin_b = at(0.0, 5.0, 0.0)
        veh_a.local_position = local_position()
        veh_b.local_position = local_position(origin=origin_b, vel=(1.0, 0.0, 0.0))
        veh_b.global_position = global_position(north=2.0, up=3.0, origin=origin_b)
        a.follow(["uav_1"])
        b.publish()
        node_a.subscriptions[0].callback(node_b.publishers[0].sent[0])
        node_a.t += 0.1  # 0.1 s old at 1 m/s north, so 0.1 m further north by now
        (d,) = a.predictions(0.1, 20, 3)
        np.testing.assert_allclose(d.q[:, 0], [2.1, 5.0, -3.0], atol=1e-3)


# TrackParams avoiding uav_1 with cbf_mpc and drone_loss, with any fields overridden
def params(**overrides) -> TrackParams:
    base = {
        "trajectory": {"type": "circle"},
        "controller": {"type": "cbf_mpc"},
        "avoid": ["uav_1"],
        "stop_on": ["drone_loss"],
    }
    return TrackParams.model_validate(base | overrides)


class TestTrackParams:
    # Missions without avoid behave as before: nobody to avoid, no new stop
    def test_avoiding_nobody_is_the_default(self):
        p = TrackParams.model_validate({"trajectory": {"type": "circle"}})
        assert p.avoid == [] and p.stop_on == []

    # avoid works without drone_loss in stop_on: losing a drone then only drops it, no stop
    def test_avoid_without_drone_loss_loads(self):
        assert params(stop_on=[]).avoid == ["uav_1"]

    # avoid with a controller that ignores drones fails at load instead of silently not avoiding
    @pytest.mark.parametrize("controller", ["mpc", "feedforward"])
    def test_avoid_needs_cbf_mpc(self, controller):
        with pytest.raises(ValidationError):
            params(controller={"type": controller})

    # avoid_wait must be above 0
    def test_avoid_wait_must_be_positive(self):
        with pytest.raises(ValidationError):
            params(avoid_wait=0.0)


# TrackMode with only what other_drones and waiting_for_drones need, skipping initialize
def track_mode(avoid=("uav_1",), wait=60.0, **extra):
    mode = object.__new__(TrackMode)
    mode.params = params(avoid=list(avoid), avoid_wait=wait, **extra)
    mode.share, mode.node, mode.vehicle = share("uav_0")
    mode.vehicle.local_position = local_position()
    mode.reasons = []
    mode.trigger = SimpleNamespace(fire=lambda source, reason: mode.reasons.append(reason))
    mode.plan_start = time.perf_counter()
    return mode


class TestDroneLoss:
    # No valid GPS origin means other drones can't be placed, so drone_loss fires
    def test_no_gps_origin_stops(self):
        mode = track_mode()
        mode.vehicle.local_position = local_position(valid=False)
        assert mode.other_drones() == []
        assert mode.reasons == ["no GPS origin, can't place other drones"]

    # A drone we avoid going silent while flying fires drone_loss
    def test_silent_while_flying_stops(self):
        mode = track_mode()
        mode.share.on_state(message(up=2.0))
        assert len(mode.other_drones()) == 1
        mode.node.t += 1.0
        assert mode.other_drones() == []
        assert mode.reasons == ["uav_1 went silent while flying"]

    # A silent drone that only another mode avoids doesn't stop this one. DroneShare is shared by
    # every TrackMode, so it can hold drones this mode never listed
    def test_only_drones_this_mode_avoids_can_stop_it(self):
        mode = track_mode(avoid=["uav_1"])
        mode.share.on_state(message("uav_1"))
        mode.share.on_state(message("uav_2"))
        mode.node.t += 1.0
        mode.share.on_state(message("uav_1"))
        mode.other_drones()
        assert mode.reasons == []

    # Tracking waits until every drone in avoid has sent at least once; our own name is ignored
    def test_waits_until_every_drone_is_heard(self):
        mode = track_mode(avoid=["uav_0", "uav_1"])  # our own name is in the list too
        assert mode.waiting_for_drones()
        mode.share.on_state(message("uav_1"))
        assert not mode.waiting_for_drones()
        assert mode.reasons == []

    # A drone 2 cm up going silent stops us only if lost_min_height from the mission is below that
    def test_landed_drone_going_silent_does_not_stop(self):
        for min_height, stopped in ((0.3, False), (0.0, True)):
            mode = track_mode(lost_min_height=min_height)
            mode.share.on_state(message(up=0.02))
            mode.node.t += 1.0
            mode.other_drones()
            assert bool(mode.reasons) is stopped

    # A drone still never heard after avoid_wait fires drone_loss
    def test_never_heard_stops_after_avoid_wait(self):
        mode = track_mode(wait=60.0)
        assert mode.waiting_for_drones() and mode.reasons == []
        mode.plan_start -= 61.0
        assert mode.waiting_for_drones()
        assert mode.reasons == ["uav_1 never heard"]


class TestLinkLog:
    # Hearing a drone, losing it and hearing it again each log one line, in that order
    def test_first_heard_silent_and_back(self):
        drones, node, _ = share("uav_0")
        drones.follow(["uav_1"])
        drones.on_state(message())
        node.t += 1.0
        drones.check_links()
        drones.check_links()  # still silent: no second line
        drones.on_state(message())
        assert node.logs == [
            "Drone link: uav_1 first heard",
            "Drone link: uav_1 silent for 0.5 s",
            "Drone link: uav_1 back after 1.0 s silent (1 dropouts so far)",
        ]


# TrackMode avoiding uav_1 without drone_loss: no stop trigger, so firing one would raise
def track_mode_no_stop(**extra):
    mode = track_mode(stop_on=[], **extra)
    mode.trigger = None
    return mode


class TestWithoutDroneLoss:
    # A drone going silent while flying is left out, then avoided again once it is heard
    def test_silent_drone_is_dropped_then_rejoins(self):
        mode = track_mode_no_stop()
        mode.share.on_state(message(up=2.0))
        mode.node.t += 1.0
        assert mode.other_drones() == []
        mode.share.on_state(message(up=2.0))
        assert len(mode.other_drones()) == 1

    # A drone never heard keeps us holding at the start past avoid_wait, without stopping
    def test_never_heard_keeps_holding(self):
        mode = track_mode_no_stop(wait=60.0)
        mode.plan_start -= 61.0
        assert mode.waiting_for_drones()

    # No GPS origin means nobody can be placed: hold at the start, and in flight avoid nobody
    # rather than stop
    def test_no_gps_origin_holds_without_stopping(self):
        mode = track_mode_no_stop(wait=60.0)
        mode.share.on_state(message())
        mode.vehicle.local_position = local_position(valid=False)
        mode.plan_start -= 61.0
        assert mode.waiting_for_drones()
        assert mode.other_drones() == []
