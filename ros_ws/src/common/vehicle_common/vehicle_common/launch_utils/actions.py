from datetime import datetime
from enum import IntEnum
from pathlib import Path

from launch import Action
from launch.actions import DeclareLaunchArgument


class TraceMode(IntEnum):
    OFF = 0
    ROS = 1
    ROS_CPU = 2


def trace_argument(name: str, *, default: TraceMode = TraceMode.OFF) -> DeclareLaunchArgument:
    return DeclareLaunchArgument(
        name,
        default_value=str(default.value),
        choices=[str(mode.value) for mode in TraceMode],
        description="0 disables tracing, 1 records ROS events, 2 adds system-wide CPU scheduling.",
    )


def mission_trace(value: str) -> list[Action]:
    """Return the trace actions to run before starting mission processes."""
    mode = TraceMode(int(value))
    if mode is TraceMode.OFF:
        return []

    from tracetools_launch.action import Trace
    from tracetools_trace.tools import names

    now = datetime.now()
    trace = Trace(
        session_name=now.strftime("%H:%M:%S"),
        base_path=str(Path.home() / ".pennair" / now.strftime("%Y-%m-%d") / "tracing"),
        events_kernel=["sched_switch", "sched_wakeup"] if mode is TraceMode.ROS_CPU else [],
        context_fields={
            names.DOMAIN_TYPE_USERSPACE: names.DEFAULT_CONTEXT,
            names.DOMAIN_TYPE_KERNEL: [],
        },
    )
    return [trace]
