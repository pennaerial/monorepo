"""Exercise the PX4 and peer gates without a ROS installation."""

import json
import math
import unittest
from types import SimpleNamespace

from test_payload_capture import DOCK, follow, record
from test_payload_parking import MOUNT, ControllerTest, aircraft, survey

# isort: split
from payload.delivery import Delivery
from payload.interlock import GroundCheck, check_message, confirm_peer
from payload.pilot import Parking


def reports(now):
    fields = dict(
        land=dict(landed=True, at_rest=True, freefall=False),
        gps=dict(fix_type=6, eph=0.01, jamming_state=1, spoofing_state=1),
        attitude=dict(quat_reset_counter=0),
        status=dict(
            system_id=1,
            arming_state=1,
            ARMING_STATE_DISARMED=1,
            failsafe=False,
            calibration_enabled=False,
            failure_detector_status=0,
        ),
    )
    return {
        key: SimpleNamespace(timestamp=round(now * 1e6), **data) for key, data in fields.items()
    }


def feed(guard, now, skip=()):
    for key, msg in reports(now).items():
        if key not in skip:
            guard.receive(key, msg, now)


class InterlockTests(unittest.TestCase):
    def test_inputs_required_and_independent(self):
        for missing, age in GroundCheck.MAX_AGE.items():
            g = GroundCheck()
            feed(g, 1, [missing])
            with self.assertRaises(ValueError):
                g.check(1)
            feed(g, 1.1)
            g.check(1.1)
            for i in range(1, round(age * 10) + 1):
                feed(g, 1.1 + i * 0.1, [missing])
            g.receive(missing, reports(1.1)[missing], 1.1 + age)
            with self.assertRaises(ValueError):
                g.check(1.1 + age + 0.01)

    def test_ground_messages_may_arrive_slower_than_position(self):
        guard = GroundCheck()
        for i in range(50):
            now = 2 + i / 10
            skip = {k for k, n in (("land", 10), ("status", 5), ("gps", 2)) if i % n}
            feed(guard, now, skip)
            guard.check(now)

    def test_unsafe_even_for_one_callback(self):
        for key, field, value in (
            ("status", "arming_state", 2),
            ("status", "failsafe", True),
            ("status", "failure_detector_status", 1),
            ("status", "system_id", 2),
            ("land", "freefall", True),
            ("land", "at_rest", False),
            ("land", "landed", False),
            ("attitude", "quat_reset_counter", 1),
            ("attitude", "timestamp", 1),
            ("gps", "fix_type", 5),
            ("gps", "eph", math.nan),
            ("gps", "eph", 0.1),
            ("gps", "spoofing_state", 3),
            ("gps", "jamming_state", 3),
        ):
            with self.subTest(key=key, field=field):
                guard = GroundCheck()
                feed(guard, 1)
                guard.check(1)
                bad = reports(1.1)[key]
                setattr(bad, field, value)
                guard.receive(key, bad, 1.1)
                feed(guard, 1.2)
                with self.assertRaises(ValueError):
                    guard.check(1.2)
                guard.clear()
                guard.check(1.2)

    def test_cross_stream_clock_skew(self):
        guard = GroundCheck()
        feed(guard, 1)
        guard.receive("status", reports(4)["status"], 1.1)
        with self.assertRaisesRegex(ValueError, "Unsynchronized"):
            guard.check(1.1)

    def test_matching_handoff_only(self):
        packet = dict(exchange_id="example", waiting_id=1, parked=dict(payload_id=2))
        self.assertIs(check_message(packet, "example", 1, 2), packet["parked"])
        for change in (
            dict(exchange_id="old"),
            dict(waiting_id=0),
            dict(parked={}),
            dict(parked=1),
        ):
            with self.assertRaises(ValueError):
                check_message(packet | change, "example", 1, 2)
        with self.assertRaises(ValueError):
            check_message(packet, "", 1, 2)


class HandoffTests(ControllerTest):
    def test_current_landing_required(self):
        pad = survey()
        initial = record(pad, [-0.9144, 0.9144], -math.pi / 4)
        plane = aircraft([0, 0])
        outbound = Parking(
            self.lib, pad, Delivery(0, [0, 0, 0], MOUNT), plane, DOCK, peer=initial, simulation=True
        )
        _, now = follow(self, outbound, (0, 0), 0, offset=(0, 0.018, 0))
        parked = json.loads(outbound.save(now, self.folder.name).read_text())
        inbound = Parking(
            self.lib,
            pad,
            Delivery(1, [0, 0, 0], MOUNT),
            plane,
            DOCK,
            parked=initial,
            simulation=True,
        )
        current = aircraft([0, 0], now=now + 0.1)
        confirm_peer(parked, inbound, current, after_us=1)
        for change in (
            dict(aircraft={}),
            dict(aircraft=parked["aircraft"] | dict(latitude_deg=40.01)),
            dict(tag21_to_base_map_m=[0, 0, 0]),
            dict(antenna_to_tag21_frd_m=[0.1, 0, 0]),
            dict(map_to_frd=[[0] * 3] * 3),
            dict(latitude_deg=40),
        ):
            with self.assertRaises(ValueError):
                confirm_peer(parked | change, inbound, current, after_us=1)
        for after_us, dt in ((current.attitude_us, 0.1), (1, 3), (1, -2)):
            with self.assertRaises(ValueError):
                confirm_peer(parked, inbound, aircraft([0, 0], now=now + dt), after_us=after_us)


if __name__ == "__main__":
    unittest.main()
