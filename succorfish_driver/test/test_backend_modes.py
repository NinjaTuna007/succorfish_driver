"""End-to-end tests of the 'test' backend over a real rclpy graph.

No hardware or serial port: the driver answers a SendCommand the way a modem would.
"""

import threading
import time

import pytest

rclpy = pytest.importorskip("rclpy")

from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402

from succorfish_msgs.msg import SerialLine, Topics  # noqa: E402
from succorfish_msgs.srv import SendCommand  # noqa: E402
import succorfish_driver.succorfish_driver_node as driver_module  # noqa: E402
from succorfish_driver.succorfish_driver_node import SuccorfishDriver  # noqa: E402


def _wait_until(predicate, timeout=5.0, period=0.02):
    deadline = time.time() + timeout
    while time.time() < deadline:
        if predicate():
            return True
        time.sleep(period)
    return predicate()


def _spin(overrides):
    rclpy.init()
    node = SuccorfishDriver(parameter_overrides=overrides)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    assert _wait_until(lambda: node._connected is True), "driver never connected"
    return node, executor


def _teardown(node, executor):
    node.shutdown()
    executor.shutdown()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


# --------------------------------------------------------------------------- #
# 'test' backend                                                              #
# --------------------------------------------------------------------------- #

def test_test_backend_answers_succorfish_ping():
    node, executor = _spin([
        Parameter("backend", value="test"),
        Parameter("profile", value="succorfish"),
        Parameter("test.range_m", value=1500.0),
        Parameter("test.sound_velocity", value=1500.0),
        Parameter("reconnect_delay_s", value=0.1),
    ])
    client = rclpy.create_node("ping_client")
    cexec = MultiThreadedExecutor()
    cexec.add_node(client)
    threading.Thread(target=cexec.spin, daemon=True).start()
    try:
        cli = client.create_client(SendCommand, Topics.SEND_COMMAND_SERVICE)
        assert cli.wait_for_service(timeout_sec=5.0)
        req = SendCommand.Request()
        req.command = "$P007"
        req.append_terminator = True
        req.expect_regex = r"T\d+"
        req.timeout = 3.0
        future = cli.call_async(req)
        assert _wait_until(lambda: future.done(), timeout=6.0)
        resp = future.result()
        assert resp.success
        assert resp.matched_line == "#R007T32000"  # 1500 m -> 32000 ticks
    finally:
        cexec.shutdown()
        client.destroy_node()
        _teardown(node, executor)


def test_test_backend_acks_teensy_config():
    node, executor = _spin([
        Parameter("backend", value="test"),
        Parameter("profile", value="teensy"),
        Parameter("reconnect_delay_s", value=0.1),
    ])
    client = rclpy.create_node("cfg_client")
    cexec = MultiThreadedExecutor()
    cexec.add_node(client)
    threading.Thread(target=cexec.spin, daemon=True).start()
    try:
        cli = client.create_client(SendCommand, Topics.SEND_COMMAND_SERVICE)
        assert cli.wait_for_service(timeout_sec=5.0)
        req = SendCommand.Request()
        req.command = "$Y101R"
        req.append_terminator = True
        req.expect_regex = r"^#Y,OK,101"
        req.timeout = 3.0
        future = cli.call_async(req)
        assert _wait_until(lambda: future.done(), timeout=6.0)
        resp = future.result()
        assert resp.matched_line == "#Y,OK,101,R"
        assert list(resp.lines) == ["#A101", "#Y,OK,101,R"]
    finally:
        cexec.shutdown()
        client.destroy_node()
        _teardown(node, executor)


def test_bad_regex_is_refused_before_anything_is_written():
    node, executor = _spin([
        Parameter("backend", value="test"),
        Parameter("reconnect_delay_s", value=0.1),
    ])
    client = rclpy.create_node("bad_regex_client")
    heard = []
    client.create_subscription(SerialLine, Topics.RX_TOPIC, lambda m: heard.append(m.line), 10)
    cexec = MultiThreadedExecutor()
    cexec.add_node(client)
    threading.Thread(target=cexec.spin, daemon=True).start()
    try:
        cli = client.create_client(SendCommand, Topics.SEND_COMMAND_SERVICE)
        assert cli.wait_for_service(timeout_sec=5.0)
        req = SendCommand.Request()
        req.command = "$P007"
        req.append_terminator = True
        req.expect_regex = "(#R"
        req.timeout = 3.0
        future = cli.call_async(req)
        assert _wait_until(lambda: future.done(), timeout=6.0)
        resp = future.result()
        assert not resp.success
        assert resp.message.startswith("bad expect_regex")
        # Had $P007 reached the pretend modem, it would answer #R007T... on rx.
        time.sleep(1.0)
        assert heard == []
    finally:
        cexec.shutdown()
        client.destroy_node()
        _teardown(node, executor)


# --------------------------------------------------------------------------- #
# Startup and port choice                                                     #
# --------------------------------------------------------------------------- #

def test_unknown_backend_stops_the_node_at_startup():
    rclpy.init()
    try:
        with pytest.raises(ValueError, match="unknown backend 'unity'"):
            SuccorfishDriver(parameter_overrides=[Parameter("backend", value="unity")])
    finally:
        rclpy.shutdown()


def test_a_missing_pinned_port_is_waited_for_not_replaced(tmp_path, monkeypatch):
    """The profile's ports exist but must not be opened while the pinned one is missing."""
    opened = []
    monkeypatch.setattr(driver_module.serial, "Serial", lambda port, *a, **k: opened.append(port))
    rclpy.init()
    node = SuccorfishDriver(parameter_overrides=[
        Parameter("serial.port_override", value=str(tmp_path / "usb-Teensy_gone")),
        Parameter("serial.port", value="/dev/null"),
        Parameter("serial.port_fallback", value="/dev/null"),
        Parameter("reconnect_delay_s", value=0.05),
    ])
    try:
        # The reader thread has retried several times by now.
        time.sleep(0.5)
        assert opened == []
        assert node._connected is False
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()
