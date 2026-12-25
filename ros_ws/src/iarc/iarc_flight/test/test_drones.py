"""Tests for runtime/drones.py (DroneShare) and the drone parts of TrackMode, on a fake node:
publishing our DroneState, discovering other drones on /shared/drone_state, stale PX4 position
guard, monotonic timing, and when TrackMode stops with drone_loss. Needs a sourced ROS install
with iarc_interfaces built; skips itself otherwise.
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
from iarc_flight.runtime.drones import SHARED_QOS, SHARED_STATE_TOPIC, DroneShare  # noqa: E402
from iarc_interfaces.msg import DroneState  # noqa: E402
from px4_msgs.msg import VehicleStatus  # noqa: E402
from pydantic import ValidationError  # noqa: E402

ORIGIN = (39.9522, -75.1932, 10.0)


# lat, lon, alt of the point north/east/up metres from origin
def at(north: float, east: float, up: float, origin=ORIGIN) -> tuple[float, float, float]:
    lat0, lon0, alt0 = origin
    lat = lat0 + math.degrees(north / R_EARTH)
    lon = lon0 + math.degrees(east / (R_EARTH * math.cos(math.radians(lat0))))
    return lat, lon, alt0 + up


class FakeNode:
    """Records what DroneShare creates. Wall clock (t) and monotonic clock (mono) are separate."""

    def __init__(self) -> None:
        self.t = 100.0  # ROS wall clock (used only for diagnostic msg.stamp)
        self.mono = 50.0  # Monotonic clock (used for message age and timeouts)
        self.publishers, self.subscriptions, self.timers = [], [], []
        self.logs: list[str] = []

    def get_clock(self):
        stamp = SimpleNamespace(nanoseconds=int(self.t * 1e9))
        stamp.to_msg = lambda: Time(sec=int(self.t))
        return SimpleNamespace(now=lambda: stamp)

    def get_logger(self):
        keep = lambda line, **kwargs: self.logs.append(line)  # noqa: E731
        return SimpleNamespace(warning=keep, info=keep)

    def create_publisher(self, msg_type, topic, qos):
        pub = SimpleNamespace(topic=topic, qos=qos, sent=[])
        pub.publish = pub.sent.append
        self.publishers.append(pub)
        return pub

    def create_subscription(self, msg_type, topic, callback, qos):
        sub = SimpleNamespace(topic=topic, callback=callback, qos=qos)
        self.subscriptions.append(sub)
        return sub

    def create_timer(self, period, callback):
        self.timers.append(SimpleNamespace(period=period, callback=callback))


# PX4 VehicleLocalPosition fields DroneShare reads, for a drone at (0, 0, -2)
def local_position(origin=ORIGIN, valid=True, vel=(0.0, 0.0, 0.0), timestamp=1):
    return SimpleNamespace(
        timestamp=timestamp,
        x=0.0, y=0.0, z=-2.0, vx=vel[0], vy=vel[1], vz=vel[2], eph=0.02, epv=0.03,
        xy_global=valid, z_global=valid,
        ref_lat=origin[0] if valid else 0.0, ref_lon=origin[1] if valid else 0.0,
        ref_alt=origin[2] if valid else 0.0,
    )  # fmt: skip


# PX4 VehicleGlobalPosition fields DroneShare reads, for a point north/east/up of origin
def global_position(
    north=0.0, east=0.0, up=2.0, lat_lon_valid=True, alt_valid=True, origin=ORIGIN, timestamp=1
):
    lat, lon, alt = at(north, east, up, origin)
    return SimpleNamespace(
        timestamp=timestamp,
        lat=lat, lon=lon, alt=alt, eph=0.02, epv=0.03,
        lat_lon_valid=lat_lon_valid, alt_valid=alt_valid,
    )  # fmt: skip


# DroneShare for the named drone on its own fake node; returns (share, node, vehicle)
def share(name="uav_0", armed=True, nav_state=VehicleStatus.NAVIGATION_STATE_OFFBOARD):
    node = FakeNode()
    arm_state = VehicleStatus.ARMING_STATE_ARMED if armed else VehicleStatus.ARMING_STATE_DISARMED
    vehicle = SimpleNamespace(
        name=name,
        arm_state=arm_state,
        nav_state=nav_state,
        global_position=None,
        local_position=None,
    )
    return DroneShare(node, vehicle, clock=lambda: node.mono), node, vehicle


# DroneState from the named drone, north/east/up of ORIGIN
def message(name="uav_1", north=0.0, east=0.0, up=2.0, armed=True):
    msg = DroneState()
    msg.vehicle_name = name
    msg.armed = armed
    msg.lat, msg.lon, msg.alt = at(north, east, up)
    return msg


class TestDroneShare:
    # Every TrackMode in a mission gets the same DroneShare, so we publish once, not once per mode
    def test_one_per_node(self):
        node = FakeNode()
        vehicle = SimpleNamespace(name="uav_0")
        assert DroneShare.get(node, vehicle) is DroneShare.get(node, vehicle)

    # Every drone publishes and subscribes on the single shared topic at 10 Hz
    def test_publisher_and_subscriber_use_shared_topic(self):
        drones, node, _ = share("uav_3")
        (pub,) = node.publishers
        (sub,) = node.subscriptions
        assert pub.topic == SHARED_STATE_TOPIC
        assert sub.topic == SHARED_STATE_TOPIC
        assert pub.qos is SHARED_QOS and sub.qos is SHARED_QOS
        assert [t.period for t in node.timers if t.callback == drones.publish] == [0.1]

    # Best effort, volatile, depth > 1 so bursts from multiple drones on one topic don't overwrite
    # each other before rclpy drains the queue
    def test_qos_handles_multi_drone_bursts(self):
        from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSReliabilityPolicy

        assert SHARED_QOS.reliability == QoSReliabilityPolicy.BEST_EFFORT
        assert SHARED_QOS.durability == QoSDurabilityPolicy.VOLATILE
        assert SHARED_QOS.history == QoSHistoryPolicy.KEEP_LAST
        assert SHARED_QOS.depth >= 10

    # Own broadcasts coming back on the shared topic are ignored
    def test_ignores_own_messages(self):
        s, _, vehicle = share("uav_0")
        vehicle.local_position = local_position()
        s.on_state(message("uav_0"))
        assert s.fresh_names() == []
        assert s.predictions(0.1, 20) == []

    # Nothing is published until PX4's global position is valid and arm_state is known.
    def test_publishes_nothing_without_valid_position_or_arm_state(self):
        s, node, vehicle = share()
        s.publish()
        vehicle.local_position = local_position()
        for flags in ({"lat_lon_valid": False}, {"alt_valid": False}):
            vehicle.global_position = global_position(**flags)
            s.publish()
        vehicle.global_position = global_position()
        vehicle.arm_state = None
        s.publish()
        assert node.publishers[0].sent == []

    # The published DroneState carries our name, seq, armed flag, EKF position/accuracy, NED
    # velocity and stamp
    def test_message_fields(self):
        s, node, vehicle = share("uav_2", armed=False)
        vehicle.local_position = local_position(vel=(1.0, 2.0, -0.5), timestamp=10)
        vehicle.global_position = gp = global_position(north=3.0, east=4.0, timestamp=10)
        s.publish()
        vehicle.arm_state = VehicleStatus.ARMING_STATE_ARMED
        vehicle.local_position = local_position(vel=(1.0, 2.0, -0.5), timestamp=20)
        vehicle.global_position = global_position(north=3.0, east=4.0, timestamp=20)
        s.publish()
        first, second = node.publishers[0].sent
        assert (first.vehicle_name, first.seq, second.seq) == ("uav_2", 0, 1)
        assert (first.armed, second.armed) == (False, True)
        assert (first.lat, first.lon) == (gp.lat, gp.lon)
        assert first.alt == pytest.approx(gp.alt)
        assert (first.eph, first.epv) == pytest.approx((0.02, 0.03))
        np.testing.assert_allclose(first.velocity_ned, [1.0, 2.0, -0.5])
        assert first.stamp.sec == 100
        # Without set_plan, publishes tracking=False with empty plan arrays (constant-velocity fallback)
        assert first.tracking is False
        assert first.plan_dt == pytest.approx(0.0)
        assert list(first.plan_north) == []
        assert list(first.plan_east) == []
        assert list(first.plan_down) == []

    # set_plan attaches relative NED offsets anchored at (0,0,0), shifted forward by elapsed time
    # between set_plan() and publish(); clear_plan omits plan arrays and sets tracking=False
    def test_plan_sharing_shifts_for_timer_skew_and_clears(self):
        s, node, vehicle = share("uav_0")
        vehicle.local_position = local_position(timestamp=10)
        vehicle.global_position = global_position(timestamp=10)
        plan = np.array([[10.0, 10.2, 10.4], [0.0, 0.1, 0.2], [-2.0, -2.0, -2.0]])
        s.set_plan(plan, dt=0.1, tracking=True)
        # 50 ms passes before publish() runs, and lpos has moved forward by 0.1 m
        node.mono += 0.05
        vehicle.local_position.x = 10.1
        s.publish()
        msg = node.publishers[0].sent[-1]
        assert msg.tracking is True and msg.plan_dt == pytest.approx(0.1)
        # Step 0 is always 0 (anchored to current gpos); future steps reflect the shifted curve
        np.testing.assert_allclose(msg.plan_north, [0.0, 0.2, 0.3], atol=1e-6)
        np.testing.assert_allclose(msg.plan_east, [0.0, 0.1, 0.15], atol=1e-6)
        np.testing.assert_allclose(msg.plan_down, [0.0, 0.0, 0.0], atol=1e-6)

        # Leaving OFFBOARD drops the saved plan immediately on the next publish, even before
        # TrackMode's next tick calls clear_plan()
        vehicle.nav_state = VehicleStatus.NAVIGATION_STATE_POSCTL
        vehicle.local_position = local_position(timestamp=15)
        vehicle.global_position = global_position(timestamp=15)
        s.publish()
        posctl = node.publishers[0].sent[-1]
        assert posctl.tracking is False and list(posctl.plan_north) == []

        vehicle.nav_state = VehicleStatus.NAVIGATION_STATE_OFFBOARD
        s.clear_plan()
        vehicle.local_position = local_position(timestamp=20)
        vehicle.global_position = global_position(timestamp=20)
        s.publish()
        cleared = node.publishers[0].sent[-1]
        assert cleared.tracking is False
        assert list(cleared.plan_north) == []

    # If PX4 stops updating either global or local position, DroneShare refuses to re-stamp and
    # republish the frozen position
    def test_does_not_republish_stale_px4_position(self):
        s, node, vehicle = share("uav_0")
        vehicle.local_position = local_position(timestamp=100)
        vehicle.global_position = global_position(timestamp=100)
        s.publish()
        s.publish()  # both unchanged -> skipped
        vehicle.global_position = global_position(timestamp=200)
        s.publish()  # local_position still unchanged -> skipped
        vehicle.local_position = local_position(timestamp=200)
        s.publish()  # both advanced -> published
        assert [m.seq for m in node.publishers[0].sent] == [0, 1]

    # Message age and timeouts use the monotonic clock, so a ROS wall-clock jump (NTP / push)
    # does not corrupt message age or falsely mark drones silent
    def test_wall_clock_jump_does_not_affect_message_age(self):
        s, node, vehicle = share("uav_0")
        vehicle.local_position = local_position()
        s.on_state(message("uav_1"))
        node.t += 600.0  # wall clock jumped 10 minutes
        assert s.fresh_names() == ["uav_1"]
        assert s.lost() == []
        (d,) = s.predictions(0.1, 20)
        assert d.age == pytest.approx(0.0)

    # Without a valid PX4 origin, predictions is None (unknown), not [] (nobody)
    def test_no_predictions_without_a_gps_origin(self):
        s, _, vehicle = share()
        s.on_state(message(east=5.0))
        assert s.predictions(0.1, 20) is None
        vehicle.local_position = local_position(valid=False)
        assert s.predictions(0.1, 20) is None
        vehicle.local_position = local_position()
        assert len(s.predictions(0.1, 20)) == 1

    # End to end: uav_1's origin is 5 m east of ours. What it publishes (including its shared plan)
    # must land 5 m east in our frame, shifted forward by the message's 0.1 s age
    def test_two_drones_with_different_origins(self):
        a, node_a, veh_a = share("uav_0")
        b, node_b, veh_b = share("uav_1")
        origin_b = at(0.0, 5.0, 0.0)
        veh_a.local_position = local_position()
        veh_b.local_position = local_position(origin=origin_b, vel=(1.0, 0.0, 0.0))
        veh_b.global_position = global_position(north=2.0, up=3.0, origin=origin_b)
        b.set_plan(
            np.array([[0.1 * k for k in range(21)], [0.0] * 21, [-2.0] * 21]),
            dt=0.1,
            tracking=True,
        )
        b.publish()
        node_a.subscriptions[0].callback(node_b.publishers[0].sent[0])
        node_a.mono += 0.1  # 0.1 s old at 1 m/s north, so 0.1 m further north by now
        (d,) = a.predictions(0.1, 20)
        np.testing.assert_allclose(d.q[:, 0], [2.1, 5.0, -3.0], atol=1e-3)
        assert d.yields is True  # uav_1 > uav_0 and tracking=True


# TrackParams avoiding discovered drones with mpc and drone_loss, with any fields overridden
def params(**overrides) -> TrackParams:
    base = {
        "trajectory": {"type": "circle"},
        "controller": {"type": "mpc"},
        "avoid": True,
        "expect_drones": 1,
        "stop_on": ["drone_loss"],
    }
    return TrackParams.model_validate(base | overrides)


class TestTrackParams:
    # Missions without avoid behave as before: nobody to avoid, no new stop
    def test_avoiding_nobody_is_the_default(self):
        p = TrackParams.model_validate({"trajectory": {"type": "circle"}})
        assert p.avoid is None and p.expect_drones == 0 and p.stop_on == []

    # avoid works without drone_loss in stop_on: losing a drone then only drops it, no stop
    def test_avoid_without_drone_loss_loads(self):
        assert params(stop_on=[]).avoid is not None

    # avoid with a controller that can't avoid drones fails at load instead of silently not avoiding
    @pytest.mark.parametrize(
        "controller",
        [{"type": "feedforward"}, {"type": "quick_mpc"}, {"type": "mpc", "max_drones": 0}],
    )
    def test_avoid_needs_mpc_with_drone_slots(self, controller):
        with pytest.raises(ValidationError):
            params(controller=controller)

    # avoid accepts either a bool or an AvoidConfig dict (e.g. {clearance: 2.5})
    def test_avoid_accepts_config_dict(self):
        p = params(avoid={"clearance": 2.5, "max_drop": 0.2}, stop_on=[])
        assert p.avoid is not None
        assert p.avoid.clearance == 2.5 and p.avoid.max_drop == 0.2

    # Explicit clearance must exceed the rotated CBF radius d_safe / cos(rotation_angle)
    def test_rejects_clearance_inside_rotated_cbf_radius(self):
        with pytest.raises(ValidationError):
            params(
                controller={"type": "mpc", "d_safe": 3.0, "rotation_angle": 0.5},
                avoid={"clearance": 3.0},
                stop_on=[],
            )

    # Misspelled keys in TrackParams fail at mission load
    def test_rejects_unknown_keys(self):
        with pytest.raises(ValidationError):
            params(expected_drones=1)

    # expect_drones > 0 or stop_on drone_loss without avoid fails at load
    def test_expect_drones_and_drone_loss_need_avoid(self):
        with pytest.raises(ValidationError):
            params(avoid=False, expect_drones=1, stop_on=[])
        with pytest.raises(ValidationError):
            params(avoid=False, expect_drones=0, stop_on=["drone_loss"])

    # avoid_wait must be above 0 and expect_drones non-negative
    def test_bounds(self):
        with pytest.raises(ValidationError):
            params(avoid_wait=0.0)
        with pytest.raises(ValidationError):
            params(expect_drones=-1)


# TrackMode with only what other_drones and waiting_for_drones need, skipping initialize
def track_mode(expect_drones=1, wait=60.0, **extra):
    mode = object.__new__(TrackMode)
    mode.params = params(expect_drones=expect_drones, avoid_wait=wait, **extra)
    mode.share, mode.node, mode.vehicle = share("uav_0")
    mode.vehicle.local_position = local_position()
    mode.reasons = []
    mode.trigger = SimpleNamespace(fire=lambda source, reason: mode.reasons.append(reason))
    mode.plan_start = time.perf_counter()
    mode.wait_start = None
    return mode


class TestDroneLoss:
    # No valid GPS origin means other drones can't be placed, so drone_loss fires
    def test_no_gps_origin_stops(self):
        mode = track_mode()
        mode.vehicle.local_position = local_position(valid=False)
        assert mode.other_drones() == []
        assert mode.reasons == ["no GPS origin, can't place other drones"]

    # An armed drone going silent fires drone_loss
    def test_silent_while_armed_stops(self):
        mode = track_mode()
        mode.share.on_state(message(armed=True))
        assert len(mode.other_drones()) == 1
        mode.node.mono += 1.0
        assert mode.other_drones() == []
        assert mode.reasons == ["uav_1 went silent while armed"]

    # A disarmed drone (on the ground / after landing, even with altitude drift) going silent does
    # not stop us; an armed drone going silent at low altitude (e.g. taking off) does
    def test_disarmed_drone_going_silent_does_not_stop(self):
        mode = track_mode()
        mode.share.on_state(message("uav_1", up=2.0, armed=False))
        mode.node.mono += 1.0
        mode.other_drones()
        assert mode.reasons == []
        mode.share.on_state(message("uav_2", up=0.2, armed=True))
        mode.node.mono += 1.0
        mode.other_drones()
        assert mode.reasons == ["uav_2 went silent while armed"]

    # Tracking waits until expect_drones other drones are fresh (even if disarmed on the pad);
    # our own name is ignored
    def test_waits_until_expected_drones_are_heard(self):
        mode = track_mode(expect_drones=2)
        mode.share.on_state(message("uav_0"))  # ourselves
        mode.share.on_state(message("uav_1", armed=False))
        assert mode.waiting_for_drones()
        mode.share.on_state(message("uav_2", armed=True))
        assert not mode.waiting_for_drones()
        assert mode.reasons == []

    # Fewer than expect_drones peers still fresh after avoid_wait fires drone_loss;
    # avoid_wait counts from when waiting began (after planning finished), not plan_start
    def test_missing_expected_drones_stops_after_avoid_wait(self):
        mode = track_mode(expect_drones=1, wait=60.0)
        mode.plan_start -= 120.0  # long trajectory build does not eat into avoid_wait
        assert mode.waiting_for_drones() and mode.reasons == []
        mode.wait_start -= 61.0
        assert mode.waiting_for_drones()
        assert mode.reasons == ["only 0/1 other drones heard"]


class TestLinkLog:
    # Hearing a drone, losing it and hearing it again each log one line, in that order
    def test_first_heard_silent_and_back(self):
        drones, node, _ = share("uav_0")
        drones.on_state(message())
        node.mono += 1.0
        drones.check_links()
        drones.check_links()  # still silent: no second line
        drones.on_state(message())
        assert node.logs == [
            "Drone link: uav_1 first heard",
            "Drone link: uav_1 silent for 0.5 s",
            "Drone link: uav_1 back after 1.0 s silent (1 dropouts so far)",
        ]


# TrackMode avoiding without drone_loss: no stop trigger, so firing one would raise
def track_mode_no_stop(**extra):
    mode = track_mode(stop_on=[], **extra)
    mode.trigger = None
    return mode


class TestWithoutDroneLoss:
    # An armed drone going silent is dropped, then avoided again once it is heard
    def test_silent_drone_is_dropped_then_rejoins(self):
        mode = track_mode_no_stop()
        mode.share.on_state(message(armed=True))
        mode.node.mono += 1.0
        assert mode.other_drones() == []
        mode.share.on_state(message(armed=True))
        assert len(mode.other_drones()) == 1

    # Missing expected drones keep us holding at the start past avoid_wait, without stopping
    def test_missing_expected_drones_keeps_holding(self):
        mode = track_mode_no_stop(expect_drones=1, wait=60.0)
        mode.wait_start = time.perf_counter() - 61.0
        assert mode.waiting_for_drones()

    # No GPS origin means nobody can be placed: hold at the start, and in flight avoid nobody
    # rather than stop
    def test_no_gps_origin_holds_without_stopping(self):
        mode = track_mode_no_stop(expect_drones=1, wait=60.0)
        mode.share.on_state(message())
        mode.vehicle.local_position = local_position(valid=False)
        mode.wait_start = time.perf_counter() - 61.0
        assert mode.waiting_for_drones()
        assert mode.other_drones() == []


class TestUAVModeManagerDisarmGrace:
    """UAVModeManager stays up for POST_DISARM_GRACE after any disarm shutdown so DroneShare
    has time to broadcast armed=False before the node exits."""

    def _run_case(
        self, monkeypatch, *, in_landing: bool, nav_state: int, flick_to_land: bool = False
    ):
        import uav.UAVModeManager as mm_mod
        from uav.modes.LandingMode import LandingMode
        from uav.UAVModeManager import POST_DISARM_GRACE, UAVModeManager

        now = [10.0]
        monkeypatch.setattr(mm_mod, "monotonic", lambda: now[0])

        mgr = UAVModeManager.__new__(UAVModeManager)
        mgr._disarmed_at = None
        mgr.servo_only = False
        mgr.active_mode = "land" if in_landing else "track"
        mode_obj = LandingMode.__new__(LandingMode) if in_landing else object()
        mgr.get_active_mode = lambda: mode_obj
        mgr.destroyed = False
        mgr.destroy_node = lambda: setattr(mgr, "destroyed", True)
        mgr.armed_calls = 0
        logs: list[str] = []
        keep = lambda line, **kwargs: logs.append(line)  # noqa: E731
        mgr.get_logger = lambda: SimpleNamespace(info=keep, warn=keep, warning=keep, error=keep)
        mgr.vehicle = SimpleNamespace(
            failsafe=False,
            origin_set=True,
            arm_state=VehicleStatus.ARMING_STATE_DISARMED,
            nav_state=nav_state,
            attempted_takeoff=True,
            arm=lambda: setattr(mgr, "armed_calls", mgr.armed_calls + 1),
        )

        # First tick starts the grace window without destroying or re-arming
        mgr.spin_once()
        assert not mgr.destroyed and mgr.armed_calls == 0

        # Halfway through grace (even if nav_state flickers back to AUTO_LAND), still alive
        now[0] += POST_DISARM_GRACE * 0.5
        if flick_to_land:
            mgr.vehicle.nav_state = VehicleStatus.NAVIGATION_STATE_AUTO_LAND
        mgr.spin_once()
        assert not mgr.destroyed and mgr.armed_calls == 0

        # Past grace window -> destroys cleanly without ever re-arming
        now[0] += POST_DISARM_GRACE * 0.6
        mgr.spin_once()
        assert mgr.destroyed and mgr.armed_calls == 0

    def test_clean_landing_disarm_waits_full_grace(self, monkeypatch):
        self._run_case(
            monkeypatch,
            in_landing=True,
            nav_state=VehicleStatus.NAVIGATION_STATE_POSCTL,
            flick_to_land=True,
        )

    def test_unexpected_disarm_in_track_mode_waits_full_grace(self, monkeypatch):
        self._run_case(
            monkeypatch, in_landing=False, nav_state=VehicleStatus.NAVIGATION_STATE_POSCTL
        )

    def test_disarm_while_still_in_auto_land_waits_full_grace(self, monkeypatch):
        self._run_case(
            monkeypatch, in_landing=True, nav_state=VehicleStatus.NAVIGATION_STATE_AUTO_LAND
        )


class TestTrackModeLifecycle:
    # validate_mission catches stop_on without a stop -> StopMode transition before arming
    def test_validate_mission_requires_stop_mode_and_transition(self):
        mode = track_mode(stop_on=["drone_loss"])
        with pytest.raises(ValueError, match="stop"):
            mode.validate_mission("track", {"track": mode}, {"track": {"complete": "land"}})

    # Leaving OFFBOARD suspends TrackMode so it never completes into LandingMode or fires stop
    # triggers; flipping back to OFFBOARD holds stationary at the current position/yaw instead of
    # going silent (which would let PX4 keep the last POSCTL stick velocity)
    def test_pilot_takeover_suspends_track_mode(self):
        from iarc_flight.runtime.takeover import PilotTakeover
        from iarc_flight.trajectories.circle import CircleConfig

        mode = track_mode_no_stop(avoid=False, expect_drones=0)
        mode.controller = SimpleNamespace(
            failed=False,
            plan=None,
            step=lambda *a, **k: SimpleNamespace(
                position=np.zeros(3), velocity=np.zeros(3), acceleration=np.zeros(3), yaw=0.0
            ),
        )
        mode.trajectory = CircleConfig(radius=5, laps=1).build(np.array([0.0, 0.0, -2.0]), 0.0)
        mode.t = 0.0
        mode.clock = None
        mode.takeover = PilotTakeover(mode.vehicle)
        mode.takeover.reset()
        mode.stop_planner = None
        mode.errors, mode.step_ms, mode.speeds = [], [], []
        sent = []
        mode.vehicle.publish_trajectory_setpoint = lambda *a: sent.append(a)
        mode.vehicle.yaw = 0.25

        # Normal OFFBOARD tick advances t and publishes a setpoint
        mode.on_update(0.1)
        assert mode.t == pytest.approx(0.1) and len(sent) == 1
        assert mode.share._plan is not None

        # Pilot switches to POSCTL: t stops advancing, plan cleared, no setpoints sent, never completes
        mode.vehicle.nav_state = VehicleStatus.NAVIGATION_STATE_POSCTL
        mode.t = 1e6  # even past trajectory end
        mode.on_update(0.1)
        assert mode.takeover.active is True
        assert mode.share._plan is None
        assert len(sent) == 1
        assert mode.check_status() == "continue"

        # Pilot moves and flips back to OFFBOARD: publishes stationary hold at new pose, never resumes
        mode.vehicle.local_position = SimpleNamespace(
            x=4.0, y=-2.0, z=-3.0, vx=3.0, vy=0.0, vz=0.0, heading=0.5
        )
        mode.vehicle.yaw = 0.5
        mode.vehicle.nav_state = VehicleStatus.NAVIGATION_STATE_OFFBOARD
        mode.on_update(0.1)
        assert mode.takeover.active is True
        assert mode.share._plan is None
        assert mode.t == 1e6
        assert len(sent) == 2
        hold_p, hold_v, hold_a, hold_yaw = sent[-1]
        np.testing.assert_allclose(hold_p, [4.0, -2.0, -3.0])
        np.testing.assert_allclose(hold_v, [0.0, 0.0, 0.0])
        np.testing.assert_allclose(hold_a, [0.0, 0.0, 0.0])
        assert hold_yaw == pytest.approx(0.5)
        assert mode.check_status() == "continue"

        # Leaving OFFBOARD again clears the captured hold and stops publishing; returning recaptures
        mode.vehicle.nav_state = VehicleStatus.NAVIGATION_STATE_POSCTL
        mode.on_update(0.1)
        assert len(sent) == 2
        mode.vehicle.local_position = SimpleNamespace(
            x=7.0, y=1.0, z=-3.5, vx=0.0, vy=0.0, vz=0.0, heading=1.0
        )
        mode.vehicle.yaw = 1.0
        mode.vehicle.nav_state = VehicleStatus.NAVIGATION_STATE_OFFBOARD
        mode.on_update(0.1)
        np.testing.assert_allclose(sent[-1][0], [7.0, 1.0, -3.5])
        assert sent[-1][3] == pytest.approx(1.0)

    # StopMode shares the same pilot-takeover guard: hovering in POSCTL never completes into land
    def test_pilot_takeover_suspends_stop_mode(self):
        from iarc_flight.modes.stop_mode import StopMode, StopParams
        from iarc_flight.runtime.takeover import PilotTakeover

        node = FakeNode()
        sent = []
        veh = SimpleNamespace(
            nav_state=VehicleStatus.NAVIGATION_STATE_OFFBOARD,
            local_position=SimpleNamespace(
                x=1.0, y=2.0, z=-3.0, vx=0.0, vy=0.0, vz=0.0, heading=0.2
            ),
            yaw=0.2,
            publish_trajectory_setpoint=lambda *a: sent.append(a),
        )
        mode = StopMode.__new__(StopMode)
        mode.node, mode.vehicle, mode.params = node, veh, StopParams()
        mode.planner = SimpleNamespace(
            engage=lambda: None, step=lambda s: None, publish=lambda p: None
        )
        mode.takeover = PilotTakeover(veh)
        mode.on_enter()

        # Pilot switches to POSCTL and hovers at v=0 for longer than stopped_time -> stays suspended
        veh.nav_state = VehicleStatus.NAVIGATION_STATE_POSCTL
        for _ in range(10):
            mode.on_update(0.1)
        assert mode.takeover.active is True
        assert mode.check_status() == "continue"
        assert len(sent) == 0

        # Returning to OFFBOARD publishes a stationary hold instead of braking or completing
        veh.nav_state = VehicleStatus.NAVIGATION_STATE_OFFBOARD
        mode.on_update(0.1)
        assert len(sent) == 1
        np.testing.assert_allclose(sent[-1][0], [1.0, 2.0, -3.0])
        assert mode.check_status() == "continue"

    # A failed controller solve logs a warning and freezes trajectory time while holding
    def test_controller_failure_logs_warning_and_freezes_time(self):
        from iarc_flight.runtime.takeover import PilotTakeover
        from iarc_flight.trajectories.circle import CircleConfig

        mode = track_mode_no_stop(avoid=False, expect_drones=0)
        mode.controller = SimpleNamespace(
            failed=True,
            plan=None,
            step=lambda *a, **k: SimpleNamespace(
                position=np.zeros(3), velocity=np.zeros(3), acceleration=np.zeros(3), yaw=0.0
            ),
        )
        mode.trajectory = CircleConfig(radius=5, laps=1).build(np.array([0.0, 0.0, -2.0]), 0.0)
        mode.clock = None
        mode.t = 1.0
        mode.takeover = PilotTakeover(mode.vehicle)
        mode.takeover.reset()
        mode.stop_planner = None
        mode.errors, mode.step_ms, mode.speeds = [], [], []
        mode.vehicle.publish_trajectory_setpoint = lambda *a: None

        mode.on_update(0.1)
        assert mode.t == pytest.approx(1.0)
        assert any("solve failed" in msg for msg in mode.node.logs)


class TestSharePlanSafety:
    # A failed MPC solve, manual pilot takeover, or lost GPS origin clears the shared plan
    # instead of advertising a moving curve with tracking=True
    def test_clears_plan_on_failed_solve_or_pilot_takeover(self):
        from iarc_flight.runtime.path_clock import AvoidConfig, PathClock

        mode = track_mode_no_stop()
        mode.clock = PathClock(AvoidConfig(), dt=0.1, horizon=20, clearance=2.0)
        plan = np.zeros((3, 21))
        mode.controller = SimpleNamespace(plan=plan, slack_used=0.0, failed=False)

        # Healthy OFFBOARD tracking shares the MPC plan with tracking=True
        mode._share_plan()
        assert mode.share._plan is not None and mode.share._plan_tracking is True

        # Failed MPC solve (controller.plan is None) clears the plan instead of sending clock.route
        mode.controller.plan = None
        mode._share_plan()
        assert mode.share._plan is None and mode.share._plan_tracking is False

        # Pilot switches out of OFFBOARD (e.g. RC to Position) -> clears plan and tracking=False
        mode.controller.plan = plan
        mode.vehicle.nav_state = VehicleStatus.NAVIGATION_STATE_POSCTL
        mode._share_plan()
        assert mode.share._plan is None and mode.share._plan_tracking is False

        # Lost GPS origin while OFFBOARD -> clears plan and tracking=False
        mode.vehicle.nav_state = VehicleStatus.NAVIGATION_STATE_OFFBOARD
        mode.vehicle.local_position = local_position(valid=False)
        mode._share_plan()
        assert mode.share._plan is None and mode.share._plan_tracking is False
