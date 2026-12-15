#!/usr/bin/env python3
"""Set PX4's DDS namespace, domain, and system ID to this drone's.

Sets UXRCE_DDS_NS_IDX, UXRCE_DDS_DOM_ID, and MAV_SYS_ID on the flight controller over MAVLink,
so PX4's topics are /uav_<n>/fmu/... in this drone's ROS domain, like in SITL. PX4
only reads them at boot, so a change reboots the flight controller. That only
happens when a value is wrong, which means the flight controller was moved from
another drone, and never while armed.
"""

import struct
import sys
import time
from argparse import ArgumentParser

from pymavlink import mavutil


def int_to_param(value: int) -> float:
    # PX4 sends an int parameter's bytes as they are in MAVLink's float field
    return struct.unpack("<f", struct.pack("<i", value))[0]


def param_to_int(value: float) -> int:
    return struct.unpack("<i", struct.pack("<f", value))[0]


def read_param(master, name: str) -> int | None:
    for _ in range(3):
        master.param_fetch_one(name)
        msg = master.recv_match(type="PARAM_VALUE", blocking=True, timeout=2)
        if msg is not None and msg.param_id == name:
            return param_to_int(msg.param_value)
    return None


def wait_autopilot_heartbeat(master, timeout: float, expected_system: int | None = None):
    """Waits for PX4's heartbeat and sends later messages to it.

    Other heartbeats, like a ground station's that PX4 forwards, are skipped.
    """
    deadline = time.time() + timeout
    while time.time() < deadline:
        heartbeat = master.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
        if heartbeat is not None and heartbeat.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID:
            if expected_system is not None and heartbeat.get_srcSystem() != expected_system:
                continue
            master.target_system = heartbeat.get_srcSystem()
            master.target_component = heartbeat.get_srcComponent()
            return heartbeat
    return None


def is_armed(master) -> bool:
    heartbeat = wait_autopilot_heartbeat(master, timeout=3)
    if heartbeat is None:
        return True  # couldn't tell, so act as if it's armed
    return bool(heartbeat.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)


def main() -> int:
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("device", help="MAVLink serial device, e.g. /dev/ttyAMA5")
    parser.add_argument("--baud", type=int, default=921600)
    parser.add_argument("--ns-idx", type=int, required=True, help="6 makes PX4 use uav_6")
    parser.add_argument("--domain", type=int, required=True, help="ROS domain for PX4's topics")
    parser.add_argument("--sys-id", type=int, required=True, help="MAVLink system ID for PX4")
    args = parser.parse_args()
    if not 1 <= args.sys_id <= 250:
        parser.error("--sys-id must be between 1 and 250")
    wanted = {
        "UXRCE_DDS_NS_IDX": args.ns_idx,
        "UXRCE_DDS_DOM_ID": args.domain,
        "MAV_SYS_ID": args.sys_id,
    }

    master = mavutil.mavlink_connection(args.device, baud=args.baud)
    if wait_autopilot_heartbeat(master, timeout=10) is None:
        print(f"no heartbeat on {args.device}, so PX4 settings weren't checked", file=sys.stderr)
        return 1

    wrong = {}
    for name, value in wanted.items():
        current = read_param(master, name)
        if current is None:
            print(f"couldn't read {name}", file=sys.stderr)
            return 1
        if current != value:
            wrong[name] = current
    # A saved MAV_SYS_ID can differ from the live heartbeat until PX4 reboots.
    if not wrong and master.target_system == args.sys_id:
        print(f"PX4 settings are already {wanted}")
        return 0
    if is_armed(master):
        print("PX4 may be armed. Refusing to change settings or reboot.", file=sys.stderr)
        return 1

    for name in wrong:
        print(f"{name} is {wrong[name]}. Setting it to {wanted[name]}.")
        master.param_set_send(
            name, int_to_param(wanted[name]), mavutil.mavlink.MAV_PARAM_TYPE_INT32
        )
        if read_param(master, name) != wanted[name]:
            print(f"setting {name} didn't take", file=sys.stderr)
            return 1

    print("Rebooting the flight controller so PX4 uses the new settings.")
    time.sleep(2)  # PX4 saves parameters to storage shortly after a change
    master.reboot_autopilot()
    ack = master.recv_match(type="COMMAND_ACK", blocking=True, timeout=3)
    if ack is None or ack.result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
        print("the flight controller refused to reboot. Power cycle it to use the new settings.", file=sys.stderr)  # fmt: skip
        return 1
    time.sleep(5)  # don't mistake a heartbeat sent before the reboot for one after it
    if wait_autopilot_heartbeat(master, timeout=30, expected_system=args.sys_id) is None:
        print(f"no heartbeat from system {args.sys_id} after reboot", file=sys.stderr)
        return 1
    if any(read_param(master, name) != wanted[name] for name in wrong):
        print("the new settings weren't saved before the reboot", file=sys.stderr)
        return 1
    print(f"flight controller rebooted with {wanted}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
