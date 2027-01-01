"""Runs the ROS side of a SITL mission on a Pi, for uav_sitl.launch.py hitl:=<pi>.

PX4 and Gazebo stay on the laptop. The Pi runs MicroXRCEAgent and uav_mission, like on the
drone, but the agent listens on UDP instead of the flight controller's UART. Nothing here
opens that UART, so a flight controller wired to the Pi is never commanded.
"""

import ipaddress
import re
import shlex
import subprocess
from pathlib import Path

AGENT_PORT = 8888

# Runs on the Pi. Mission and agent share a session with ssh's terminal (ssh -tt), so they
# stop when the launch does, and the launch stops when either of them exits.
_PI_SCRIPT = """
if pgrep -x 'uav_mission|MicroXRCEAgent' >/dev/null; then
    echo "uav_mission or MicroXRCEAgent is already running on $(hostname). Stop it first." >&2
    exit 1
fi
source /opt/ros/jazzy/setup.bash
source ~/monorepo/ros_ws/install/setup.bash || exit 1
export ROS_DOMAIN_ID={domain} PYTHONUNBUFFERED=1
mission=$(mktemp --suffix=.yaml)
trap 'kill $(jobs -p) 2>/dev/null; wait; rm -f "$mission"' EXIT
trap 'exit 130' HUP INT TERM
printf '%s' {mission_yaml} >"$mission"
MicroXRCEAgent udp4 -p {port} -v {verbosity} &
ros2 run uav uav_mission --ros-args -p mode_map:="$mission" {ros_args} &
wait -n
"""


def pi_domain(target: str) -> int:
    """ROS domain of a Pi given its ssh alias: 9 for 9, 9usb, 9eth and 9mesh."""
    match = re.fullmatch(r"([1-9][0-9]?)(eth|usb|mesh)?", target)
    if match is None:
        raise ValueError(f"'{target}' is not a Pi alias like 9, 9usb, 9eth or 9mesh")
    return int(match[1])


def pi_address(target: str) -> str:
    """IP address that ssh uses for a Pi alias written by `pennair ssh-config`."""
    config = subprocess.run(
        ["ssh", "-G", target], capture_output=True, text=True, check=True, timeout=15
    ).stdout
    hostname = next(
        line.split(maxsplit=1)[1] for line in config.splitlines() if line.startswith("hostname ")
    )
    try:
        address = ipaddress.IPv4Address(hostname)
    except ValueError:
        address = None
    # ssh reads a bare 9 as 0.0.0.9 when the alias is missing
    if address is None or int(address) < 2**24:
        raise ValueError(f"No ssh alias for '{target}'. Run 'pennair ssh-config' first.")
    return str(address)


def px4_agent_ip(address: str) -> str:
    """IPv4 address as the signed int32 that PX4's UXRCE_DDS_AG_IP takes."""
    value = int(ipaddress.IPv4Address(address))
    return str(value - 2**32 if value >= 2**31 else value)


def pi_command(
    target: str,
    mission_path: str | Path,
    vehicle_ns: str,
    vehicle_class: str,
    auto_launch: bool,
    debug: bool,
) -> list[str]:
    """ssh command that runs the agent and the laptop's mission file on the Pi."""
    ros_args = [
        *("-r", "__node:=mode_manager"),
        *("-r", f"__ns:=/{vehicle_ns}"),
        *("-p", f"vehicle_name:={vehicle_ns}"),
        *("-p", f"vehicle_class:={vehicle_class}"),
        *("-p", f"auto_launch:={str(auto_launch).lower()}"),
        *("--log-level", f"{vehicle_ns}.mode_manager:={'debug' if debug else 'info'}"),
    ]
    script = _PI_SCRIPT
    for key, value in {
        "{domain}": str(pi_domain(target)),
        "{port}": str(AGENT_PORT),
        "{verbosity}": "4" if debug else "3",
        "{ros_args}": shlex.join(ros_args),
        "{mission_yaml}": shlex.quote(Path(mission_path).read_text()),
    }.items():
        script = script.replace(key, value)
    return [
        *("ssh", "-tt", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5"),
        *("-o", "ServerAliveInterval=2", "-o", "ServerAliveCountMax=3"),
        target,
        f"bash -c {shlex.quote(script)}",
    ]
