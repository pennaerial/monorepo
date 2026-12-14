import signal
from pathlib import Path
from types import SimpleNamespace

import pytest
from launch import LaunchContext
from launch.launch_description_sources import load_python_launch_file_as_module

QGC = "10.10.0.254:14550"
ULOG = "127.0.0.1:14551"


@pytest.fixture
def hardware_processes(monkeypatch, tmp_path):
    """Resolve the real launch arguments and capture process settings without starting hardware."""
    hardware = load_python_launch_file_as_module(
        Path(__file__).resolve().parents[1] / "launch" / "uav_hardware.launch.py"
    )
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setattr(hardware, "pi_id", lambda: None)
    monkeypatch.setattr(hardware, "ExecuteProcess", SimpleNamespace)

    def processes(**overrides):
        context = LaunchContext()
        context.launch_configurations.update(trace="0", **overrides)
        for arg in hardware.generate_launch_description().get_launch_arguments():
            arg.execute(context)
        actions = [a for a in hardware.launch_setup(context) if isinstance(a, SimpleNamespace)]
        by_name = {action.name: action for action in actions}
        assert len(by_name) == len(actions), "Duplicate hardware process"
        return by_name

    return processes


@pytest.mark.parametrize(
    "overrides, endpoints",
    [
        ({}, [QGC]),
        ({"mavproxy": "false"}, []),
        ({"ulog": "true"}, [QGC, ULOG]),
        ({"mavproxy": "false", "ulog": "true"}, [ULOG]),
    ],
)
def test_mavlink_endpoints(hardware_processes, overrides, endpoints, tmp_path):
    processes = hardware_processes(**overrides)
    assert "MicroXRCEAgent" in processes
    assert "mavproxy" not in processes
    assert ("mavlink-routerd" in processes) == bool(endpoints)
    assert ("ulog_logger" in processes) == (ULOG in endpoints)
    if not endpoints:
        return

    router = processes["mavlink-routerd"]
    expected = ["mavlink-routerd", "-t", "0"]
    for endpoint in endpoints:
        expected.extend(["-e", endpoint])
    assert router.cmd == [*expected, "/dev/pennair-mavlink:921600"]
    if ULOG in endpoints:
        assert router.prefix == "/usr/bin/env --block-signal=INT"
        assert processes["ulog_logger"].cmd[-3:] == [
            f"udpin:{ULOG}",
            "-o",
            str(tmp_path / "px4-logs"),
        ]
    else:
        assert router.prefix is None


@pytest.mark.parametrize(
    "qgc, shutdown, stop_router",
    [("true", False, False), ("true", True, True), ("false", False, True)],
)
def test_router_lifetime_after_logger_exits(hardware_processes, qgc, shutdown, stop_router):
    processes = hardware_processes(mavproxy=qgc, ulog="true")
    events = []
    context = SimpleNamespace(is_shutdown=shutdown, emit_event_sync=events.append)
    processes["ulog_logger"].on_exit(None, context)
    if stop_router:
        (event,) = events
        assert event.signal == signal.SIGTERM
        assert event.process_matcher(processes["mavlink-routerd"])
    else:
        assert not events
