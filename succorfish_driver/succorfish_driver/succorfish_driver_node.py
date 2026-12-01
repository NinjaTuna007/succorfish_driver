"""Transparent serial bridge for the Succorfish modem / Teensy front-end.

This node exclusively owns one serial port and exposes it to the rest of the
ROS graph as a protocol-agnostic serial pipe:

* publishes every inbound *text* line on ``RX_TOPIC`` (``succorfish_msgs/SerialLine``),
* publishes every inbound frame as raw bytes on ``RX_BYTES_TOPIC``
  (``succorfish_msgs/SerialFrame``),
* writes any raw command received on ``TX_TOPIC`` (``std_msgs/String``, appends
  the configured terminator),
* writes ``TX_BYTES_TOPIC`` (``SerialFrame``) to the UART as-is (no terminator),
* reports link state on ``STATUS_TOPIC`` (``std_msgs/Bool``, latched),
* offers a generic ``SendCommand`` service for synchronous request/response
  (write a command, optionally wait for a reply line matching a regex).

NM3 ``$B``/``$U`` payloads may contain any byte, including CR/LF. The assembler
uses the two-digit length field on ``#B``/``#U`` so those frames are not split
on an interior newline. Everything else is still newline-delimited. Binary
``#B``/``#U`` frames are published only on ``RX_BYTES_TOPIC`` (printable ASCII
payloads also appear on ``RX_TOPIC`` so existing nodes keep working).

Higher-level framing (``$P``, ``#R...T...``, ``#I``, codecs) stays client-side.
A single background thread does all reading so the serial port has exactly one
owner. Outbound commands share one TX session so a topic write cannot land on
the wire while ``SendCommand`` is still waiting for a reply. Optional
``min_tx_gap_s`` spaces successive writes.

The node is one module past 300 lines because the port, the reader thread,
the TX session and the ``SendCommand`` wait share state only this class
touches; the framing (``frame_assembler``, ``nm3_frame``) and the pretend
modem (``backends``) are their own modules. The stall watch is here too: it
reads a timestamp only the reader writes, and it exits the process instead of
publishing a warning through the DDS lock it is watching for.
"""

import os
import re
import signal
import sys
import threading
import time
from collections import deque
from collections.abc import Iterable
from types import FrameType

import rclpy
import serial
from builtin_interfaces.msg import Time
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import QoSDurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String

from succorfish_msgs.msg import SerialFrame, SerialLine, Topics
from succorfish_msgs.srv import SendCommand

from succorfish_driver.backends import TestBackend
from succorfish_driver.frame_assembler import FrameAssembler

# backend parameter values: the real port, and the in-memory pretend modem.
_SERIAL_BACKENDS = ("serial", "real", "")
_TEST_BACKENDS = ("test", "dummy")
# How often a driver waiting for its pinned port says so.
_WAITING_LOG_PERIOD_S = 30.0


def _reader_stalled(beat_s: float, now_s: float, stall_s: float) -> bool:
    """True when the reader has not marked progress for longer than ``stall_s``.

    ``beat_s`` and ``now_s`` are monotonic seconds. A beat of 0 means the
    reader has not started, which is not a stall.
    """
    if beat_s <= 0.0:
        return False
    return now_s - beat_s > stall_s


def first_match(lines: Iterable[str], regex: re.Pattern) -> str | None:
    """Return the first line ``regex`` finds a match in (``search``), else ``None``."""
    for line in lines:
        if regex.search(line):
            return line
    return None


class SuccorfishDriver(Node):
    """Owns the serial link and bridges it to ROS topics + a service."""

    def __init__(self, **kwargs) -> None:
        super().__init__("succorfish_driver_node", **kwargs)

        self.declare_parameter("serial.port", "/dev/ttyUSB0")
        self.declare_parameter("serial.port_fallback", "/dev/ttyUSB1")
        self.declare_parameter("serial.port_override", "")
        self.declare_parameter("serial.baudrate", 9600)
        self.declare_parameter("serial.timeout", 1.0)
        self.declare_parameter("command_terminator", "\r\n")
        self.declare_parameter("encoding", "utf-8")
        self.declare_parameter("reconnect_delay_s", 2.0)
        # Longer than a blocking read and a reconnect wait. Past this with no
        # reader progress, the process exits: a FastDDS shared-memory deadlock
        # sticks the publish inside the reader, so the thread never raises.
        self.declare_parameter("reader_stall_s", 10.0)
        self.declare_parameter("recent_lines_buffer", 200)
        self.declare_parameter("min_tx_gap_s", 0.0)
        self.declare_parameter("profile", "succorfish")

        # Where the bytes come from. 'serial' (default) is the real port;
        # 'test'/'dummy' is an in-memory pretend modem. See backends.py.
        self.declare_parameter("backend", "serial")
        # 'test' backend knobs.
        self.declare_parameter("test.range_m", 100.0)
        self.declare_parameter("test.sound_velocity", 1500.0)
        self.declare_parameter("test.fault.drop_prob", 0.0)
        self.declare_parameter("test.fault.garble_prob", 0.0)

        gp = self.get_parameter
        self.port = gp("serial.port").get_parameter_value().string_value
        self.port_fallback = gp("serial.port_fallback").get_parameter_value().string_value
        self.port_override = gp("serial.port_override").get_parameter_value().string_value
        self.baudrate = gp("serial.baudrate").get_parameter_value().integer_value
        self.serial_timeout = gp("serial.timeout").get_parameter_value().double_value
        self.command_terminator = gp("command_terminator").get_parameter_value().string_value
        self.encoding = gp("encoding").get_parameter_value().string_value
        self.reconnect_delay_s = gp("reconnect_delay_s").get_parameter_value().double_value
        self.reader_stall_s = gp("reader_stall_s").get_parameter_value().double_value
        buf_len = gp("recent_lines_buffer").get_parameter_value().integer_value
        self.min_tx_gap_s = gp("min_tx_gap_s").get_parameter_value().double_value
        self.profile = gp("profile").get_parameter_value().string_value
        self.backend = gp("backend").get_parameter_value().string_value.lower()
        # Refused here, where the launch sees it, instead of an error every
        # reconnect_delay_s for as long as the driver runs.
        if self.backend not in _SERIAL_BACKENDS + _TEST_BACKENDS:
            raise ValueError(
                f"succorfish_driver_node: unknown backend '{self.backend}'; valid: serial, test.")
        quiet_s = max(self.serial_timeout, self.reconnect_delay_s)
        if self.reader_stall_s <= quiet_s:
            raise ValueError(
                f"succorfish_driver_node: reader_stall_s={self.reader_stall_s} must be longer "
                f"than serial.timeout ({self.serial_timeout}) and reconnect_delay_s "
                f"({self.reconnect_delay_s}); a healthy read or reconnect lasts that long.")

        self._assembler = FrameAssembler(encoding=self.encoding)
        self._ser = None
        self._connected = None  # None = unknown, forces first status publish
        self._running = True
        self._stop_event = threading.Event()  # wakes the reconnect sleep on shutdown
        # Opaque command a client asks us to write right before we close the port
        # on a graceful exit (e.g. an OWTT node registering "$Y<id>W" wire mode).
        # The driver stays protocol-agnostic: it just replays whatever string was
        # last registered, while it is still the holder of the open port.
        self._shutdown_command = ""
        # One session for all outbound paths (topic TX, SendCommand, shutdown).
        # SendCommand holds it until the optional reply wait finishes.
        self._tx_session = threading.Lock()
        self._write_lock = threading.Lock()
        self._last_tx_monotonic = 0.0
        self._cond = threading.Condition()
        self._seq = 0
        self._recent = deque(maxlen=max(buf_len, 1))

        cb = ReentrantCallbackGroup()

        self.rx_pub = self.create_publisher(SerialLine, Topics.RX_TOPIC, 10)
        self.rx_bytes_pub = self.create_publisher(
            SerialFrame, Topics.RX_BYTES_TOPIC, 10)
        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(Bool, Topics.STATUS_TOPIC, latched)

        self.tx_sub = self.create_subscription(
            String, Topics.TX_TOPIC, self._on_tx, 10, callback_group=cb)
        self.tx_bytes_sub = self.create_subscription(
            SerialFrame, Topics.TX_BYTES_TOPIC, self._on_tx_bytes, 10,
            callback_group=cb)
        self.send_srv = self.create_service(
            SendCommand, Topics.SEND_COMMAND_SERVICE, self._on_send_command,
            callback_group=cb)
        # Latched so a client's registration survives even if it was published
        # before the driver came up (or the driver restarts).
        self.shutdown_cmd_sub = self.create_subscription(
            String, Topics.SHUTDOWN_COMMAND_TOPIC, self._on_shutdown_command,
            latched, callback_group=cb)

        if self.backend in _TEST_BACKENDS:
            source = "in-memory test modem"
        elif self.port_override:
            source = f"{self.port_override} (pinned, no fallback) @ {self.baudrate} baud"
        else:
            source = f"{self.port} @ {self.baudrate} baud"
        self.get_logger().info(
            f"succorfish_driver_node ({self.profile}, {self.backend or 'serial'}) "
            f"bridging {source}  ->  RX:{Topics.RX_TOPIC}  TX:{Topics.TX_TOPIC}  "
            f"RX_BYTES:{Topics.RX_BYTES_TOPIC}  TX_BYTES:{Topics.TX_BYTES_TOPIC}")

        self._reader_beat = time.monotonic()
        self._reader = threading.Thread(target=self._reader_loop, daemon=True)
        self._reader_watch = threading.Thread(target=self._watch_reader, daemon=True)
        self._reader.start()
        self._reader_watch.start()

    # ----- serial lifecycle -------------------------------------------------

    def _open_serial(self) -> serial.Serial | None:
        # A pinned port (serial_port:=/dev/serial/by-id/...) is the only one:
        # when it is gone (box rebooting, USB reset) the profile's ttyACM0/1
        # can be another box's port (HIL 2026-11-30: stick 1's driver opened
        # stick 3's host port for 34 s). Wait for it instead.
        if self.port_override:
            if not os.path.exists(self.port_override):
                self.get_logger().warning(
                    f"Waiting for pinned port {self.port_override}; not falling back.",
                    throttle_duration_sec=_WAITING_LOG_PERIOD_S)
                return None
            ports = (self.port_override,)
        else:
            ports = (self.port, self.port_fallback)
        for port in ports:
            if not port:
                continue
            try:
                ser = serial.Serial(port, self.baudrate, timeout=self.serial_timeout)
                if ser.is_open:
                    self.get_logger().info(f"Serial port {port} opened at {self.baudrate} baud")
                    return ser
            except serial.SerialException as exc:
                self.get_logger().warning(f"Could not open {port}: {exc}")
        return None

    def _make_backend(self) -> serial.Serial | TestBackend | None:
        """Open the configured I/O source; returns a serial-like object or None.

        All backends expose the same ``in_waiting``/``read``/``write``/``close``
        slice of the pyserial interface, so the reader loop, service and shutdown
        paths are identical regardless of source.
        """
        if self.backend in _SERIAL_BACKENDS:
            return self._open_serial()
        gp = self.get_parameter
        return TestBackend(
            profile=self.profile,
            terminator=self.command_terminator,
            encoding=self.encoding,
            read_timeout=self.serial_timeout,
            range_m=gp("test.range_m").get_parameter_value().double_value,
            sound_velocity=gp("test.sound_velocity").get_parameter_value().double_value,
            drop_prob=gp("test.fault.drop_prob").get_parameter_value().double_value,
            garble_prob=gp("test.fault.garble_prob").get_parameter_value().double_value,
            logger=self.get_logger())

    def _connect(self) -> None:
        try:
            ser = self._make_backend()
        except Exception as exc:  # noqa: BLE001 - bad params / missing deps
            self.get_logger().error(
                f"Could not open backend '{self.backend}': {exc}")
            ser = None
        if ser is not None:
            self._ser = ser
            self._set_connected(True)
        else:
            self._set_connected(False)
            self._stop_event.wait(self.reconnect_delay_s)

    def _on_disconnect(self, reason: str) -> None:
        self.get_logger().warning(f"Serial link lost ({reason}); reconnecting...")
        try:
            if self._ser is not None:
                self._ser.close()
        except Exception:
            pass
        self._ser = None
        self._set_connected(False)
        self._stop_event.wait(self.reconnect_delay_s)

    def _set_connected(self, value: bool) -> None:
        if value != self._connected:
            self._connected = value
            self.status_pub.publish(Bool(data=value))

    # ----- reader thread ----------------------------------------------------

    def _watch_reader(self) -> None:
        """Exit the process if the reader stops marking progress.

        The stall seen on the sticks is the reader's publish blocked in
        FastDDS shared memory, with every thread on that participant lock, so
        this thread does not log through ROS and does not try to close the
        port. succorfish_driver.launch respawns it with a new process.
        ``_stop_event`` ends the wait on shutdown, before the limit can fire.
        """
        while not self._stop_event.wait(1.0):
            if not _reader_stalled(self._reader_beat, time.monotonic(), self.reader_stall_s):
                continue
            sys.stderr.write(
                "succorfish_driver_node: reader made no progress for "
                f"{self.reader_stall_s:.0f}s; exiting\n")
            sys.stderr.flush()
            os._exit(1)

    def _reader_loop(self) -> None:
        while self._running:
            self._reader_beat = time.monotonic()
            ser = self._ser
            if ser is None:
                self._connect()
                continue
            try:
                waiting = ser.in_waiting
                data = ser.read(waiting if waiting > 0 else 1)
            except Exception as exc:  # noqa: BLE001 - any serial error -> reconnect
                if self._running:
                    self._on_disconnect(f"read error: {exc}")
                continue
            if not data:
                continue
            for raw, text in self._assembler.feed(data):
                self._publish_frame(raw, text)

    @staticmethod
    def _is_teensy_config_tx(command: str) -> bool:
        """Host→Teensy mode/config commands worth surfacing at INFO."""
        return command.startswith("$Y") or command.startswith("$Z")

    @staticmethod
    def _is_board_reply(line: str) -> bool:
        """Teensy/modem replies that settle a config ($Y/$Z) or refuse a $G/$K payload."""
        return (
            line.startswith("#Y")
            or line.startswith("#A")
            or line.startswith("#E,Y")
            or line.startswith("#E,K")
            or line.startswith("#E,G")
            or line.startswith("#IGNOREPPSAFTER")
            or line.startswith("#TXWARN")
        )

    def _publish_frame(self, raw: bytes, text: str | None) -> None:
        stamp = self.get_clock().now().to_msg()
        frame = SerialFrame()
        frame.stamp = stamp
        frame.data = bytes(raw)
        self.rx_bytes_pub.publish(frame)
        if text is None:
            self.get_logger().debug(f"RX bytes: {bytes(raw)!r}")
            return
        self._publish_line(text, stamp=stamp)

    def _publish_line(self, line: str, stamp: Time | None = None) -> None:
        msg = SerialLine()
        msg.stamp = stamp if stamp is not None else self.get_clock().now().to_msg()
        msg.line = line
        self.rx_pub.publish(msg)
        with self._cond:
            self._seq += 1
            self._recent.append((self._seq, line))
            self._cond.notify_all()
        if self._is_board_reply(line):
            self.get_logger().info(f"RX board reply: {line}")
        else:
            self.get_logger().debug(f"RX: {line!r}")

    # ----- writing ----------------------------------------------------------

    def _enter_tx(self, timeout: float | None = None) -> bool:
        """Acquire the outbound session and honour ``min_tx_gap_s``.

        ``timeout`` is seconds to wait for the session (None = block). Returns
        False if the lock was not acquired.
        """
        if timeout is None:
            acquired = self._tx_session.acquire()
        else:
            acquired = self._tx_session.acquire(timeout=timeout)
        if not acquired:
            return False
        gap = self.min_tx_gap_s
        if gap > 0.0 and self._last_tx_monotonic > 0.0:
            wait = gap - (time.monotonic() - self._last_tx_monotonic)
            if wait > 0.0:
                self._stop_event.wait(wait)
        return True

    def _leave_tx(self) -> None:
        self._tx_session.release()

    def _write_bytes(self, raw: bytes) -> tuple[bool, str]:
        """Write ``raw`` to the UART as-is. Caller must hold ``_tx_session``."""
        ser = self._ser
        if ser is None or not self._connected:
            return False, "serial port not connected"
        payload = bytes(raw)
        if not payload:
            return False, "empty payload"
        try:
            with self._write_lock:
                ser.write(payload)
            self._last_tx_monotonic = time.monotonic()
            self.get_logger().debug(f"TX bytes: {payload!r}")
            return True, ""
        except Exception as exc:  # noqa: BLE001 - any serial error -> reconnect
            self._on_disconnect(f"write error: {exc}")
            return False, f"write failed: {exc}"

    def _write(self, command: str, append_terminator: bool) -> tuple[bool, str]:
        payload = command + (self.command_terminator if append_terminator else "")
        ok, err = self._write_bytes(payload.encode(self.encoding, "replace"))
        if ok:
            if self._is_teensy_config_tx(command):
                self.get_logger().info(f"TX config: {command}")
            else:
                self.get_logger().debug(f"TX: {payload!r}")
        return ok, err

    def _on_tx(self, msg: String) -> None:
        self._enter_tx()   # blocks until the session is free
        try:
            ok, err = self._write(msg.data, True)
        finally:
            self._leave_tx()
        if not ok:
            self.get_logger().warning(f"TX dropped {msg.data!r}: {err}")

    def _on_tx_bytes(self, msg: SerialFrame) -> None:
        raw = bytes(msg.data)
        self._enter_tx()   # blocks until the session is free
        try:
            ok, err = self._write_bytes(raw)
        finally:
            self._leave_tx()
        if not ok:
            self.get_logger().warning(f"TX bytes dropped ({len(raw)} B): {err}")

    def _on_shutdown_command(self, msg: String) -> None:
        self._shutdown_command = msg.data
        if msg.data:
            self.get_logger().info(
                f"Registered shutdown command {msg.data!r} (written to the wire "
                f"on graceful exit).")

    # ----- synchronous send-command service ---------------------------------

    def _on_send_command(self, request: SendCommand.Request,
                         response: SendCommand.Response) -> SendCommand.Response:
        self._enter_tx()   # blocks until the session is free
        try:
            return self._send_command_locked(request, response)
        finally:
            self._leave_tx()

    def _send_command_locked(self, request: SendCommand.Request,
                             response: SendCommand.Response) -> SendCommand.Response:
        # A pattern that cannot compile is the caller's error: refuse it before
        # anything is written, so the modem never acts on a command nobody can
        # wait for.
        expected = None
        if request.expect_regex:
            try:
                expected = re.compile(request.expect_regex)
            except re.error as exc:
                response.success = False
                response.message = f"bad expect_regex: {exc}"
                return response

        with self._cond:
            start_seq = self._seq

        ok, err = self._write(request.command, request.append_terminator)
        if not ok:
            response.success = False
            response.message = err
            return response

        wants_reply = expected is not None or request.timeout > 0.0
        if not wants_reply:
            response.success = True
            response.message = "written"
            return response

        deadline = time.monotonic() + max(request.timeout, 0.0)
        collected = []
        seen_seq = start_seq
        matched = None

        with self._cond:
            while True:
                for seq, line in self._recent:
                    if seq > seen_seq:
                        collected.append(line)
                        seen_seq = seq
                if expected is not None:
                    matched = first_match(collected, expected)
                remaining = deadline - time.monotonic()
                if matched is not None or remaining <= 0.0:
                    break
                self._cond.wait(timeout=remaining)

        response.lines = collected
        if expected is not None:
            response.success = matched is not None
            response.matched_line = matched or ""
            response.message = "matched" if matched else "timeout: no matching reply"
        else:
            response.success = True
            response.message = f"collected {len(collected)} line(s)"
        return response

    # ----- shutdown ---------------------------------------------------------

    def shutdown(self) -> None:
        self._running = False
        self._stop_event.set()  # wake the reader out of any reconnect wait
        try:
            if self._reader.is_alive():
                self._reader.join(timeout=2.0)
        except KeyboardInterrupt:
            # A second SIGINT during teardown: the reader is a daemon, so let go.
            pass
        # Last act while we still own an open port: replay the registered shutdown
        # command (e.g. an OWTT node's "$Y<id>W"), then let it drain before close.
        try:
            if self._shutdown_command and self._ser is not None and self._connected:
                # Prefer the session so we do not interleave with an in-flight
                # ping; fall back to a raw write if shutdown is already stopping.
                held = self._enter_tx(timeout=1.0)
                try:
                    ok, err = self._write(self._shutdown_command, True)
                finally:
                    if held:
                        self._leave_tx()
                if ok:
                    self.get_logger().info(
                        f"Wrote shutdown command {self._shutdown_command!r} on exit.")
                    try:
                        self._ser.flush()
                    except Exception:
                        pass
                    time.sleep(0.1)
                else:
                    self.get_logger().warning(f"Shutdown command not written: {err}")
        except Exception:
            pass
        try:
            if self._ser is not None:
                self._ser.close()
        except Exception:
            pass
        finally:
            self._ser = None


def main(args: list[str] | None = None) -> None:
    # Disable rclpy's default signal handlers and drive a manual spin loop so a
    # SIGINT/SIGTERM (and any escalating repeats from ros2 launch) just set a stop
    # flag instead of raising KeyboardInterrupt mid-teardown. This lets us close
    # the serial port and tear down cleanly without an ugly traceback.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = SuccorfishDriver()
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    stop = threading.Event()

    def _handler(signum: int, frame: FrameType | None) -> None:
        stop.set()

    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            signal.signal(sig, _handler)
        except (ValueError, OSError):
            pass

    try:
        while rclpy.ok() and not stop.is_set():
            executor.spin_once(timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
