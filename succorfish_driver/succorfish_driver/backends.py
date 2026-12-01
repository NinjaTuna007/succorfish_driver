"""Pluggable I/O backends for the succorfish driver.

The driver's value is its ROS contract (``rx``/``tx``/``connected``/
``send_command``/``shutdown_command``); *where the bytes come from* is a
separate concern. A backend is any object that quacks like the slice of
``serial.Serial`` the driver uses -- ``in_waiting``, ``read(size)``,
``write(bytes)``, ``close()`` -- so the driver's reader loop, frame assembler,
service matching, status latching and shutdown replay all stay unchanged
regardless of the source.

Two backends ship:

* ``serial`` -- the real ``pyserial`` port (constructed in the node; this module
  only provides the fake).
* ``test`` (a.k.a. ``dummy``) -- an in-memory pretend modem. No hardware: it
  answers commands the way a modem would (``$P<id>`` -> ``#R<id>T<ticks>``,
  ``$B<nn><payload>`` -> ``$B<nn>``; with the teensy profile,
  ``$Y<id><mode>`` -> ``#A<id>`` then ``#Y,OK,...``, and the rest goes on to
  the modem as the board forwards it),
  with optional fault injection. Good for exercising the behavioural loops with
  zero dependencies.
"""

import random
import re
import threading
from typing import Protocol

from succorfish_driver.nm3_frame import PING_TICK_S, broadcast_echo

_LINE_SPLIT = re.compile(r"\r\n|\n|\r")


class _WarningLogger(Protocol):
    """What the test backend logs faults to (an rclpy logger fits)."""

    def warning(self, message: str) -> None: ...


def split_lines(text: str) -> tuple[list[str], str]:
    """Split ``text`` into complete lines plus a trailing incomplete remainder.

    Returns ``(lines, remainder)``. ``remainder`` is whatever followed the last
    line terminator (empty if ``text`` ended on a terminator) and should be
    prepended to the next chunk.
    """
    parts = _LINE_SPLIT.split(text)
    remainder = parts.pop()
    return parts, remainder


def _garble(line: str, rng: random.Random) -> str:
    """Corrupt one character of ``line`` to model a noisy/garbled reply."""
    if not line:
        return line
    idx = rng.randrange(len(line))
    repl = rng.choice("0123456789#$TIRB?*")
    return line[:idx] + repl + line[idx + 1:]


# --------------------------------------------------------------------------- #
# Thread-safe byte channel (device -> host)                                   #
# --------------------------------------------------------------------------- #

class ByteChannel:
    """A thread-safe byte FIFO exposing the pyserial read interface.

    The fake backends push device->host bytes in with ``feed`` (from a ROS
    callback or a synchronous reply) while the driver's reader thread pulls them
    out via ``in_waiting``/``read`` exactly as it would a serial port.
    """

    def __init__(self, read_timeout: float = 1.0) -> None:
        self._buf = bytearray()
        self._cv = threading.Condition()
        self._closed = False
        self._read_timeout = read_timeout

    @property
    def in_waiting(self) -> int:
        with self._cv:
            return len(self._buf)

    def read(self, size: int | None = 1) -> bytes:
        """Return up to ``size`` bytes, blocking briefly when the buffer is empty."""
        with self._cv:
            if not self._buf and not self._closed:
                self._cv.wait(self._read_timeout)
            if size is None or size <= 0:
                size = len(self._buf)
            out = bytes(self._buf[:size])
            del self._buf[:size]
            return out

    def feed(self, data: bytes) -> None:
        """Push device->host bytes for the driver to read."""
        if not data:
            return
        with self._cv:
            self._buf.extend(data)
            self._cv.notify_all()

    @property
    def is_open(self) -> bool:
        return not self._closed

    def close(self) -> None:
        with self._cv:
            self._closed = True
            self._cv.notify_all()


# --------------------------------------------------------------------------- #
# Modem models (the 'test' backend's brain)                                   #
# --------------------------------------------------------------------------- #

def succorfish_replies(command: str, range_m: float, sound_velocity: float) -> list[str]:
    """Reply lines a Succorfish modem would emit for ``command`` (or ``[]``).

    Answers a ``$P<id>`` ping with ``#R<id>T<ticks>`` where ``ticks`` encodes
    ``range_m`` via the modem tick period, so the client recovers ``range_m``,
    and a ``$B<nn><payload>`` broadcast with ``$B<nn>``.
    """
    echo = broadcast_echo(command)
    if echo is not None:
        return [echo]
    command = command.strip()
    if command.startswith("$P") and len(command) >= 5:
        modem_id = command[2:5]
        ticks = int(round(range_m / (PING_TICK_S * sound_velocity)))
        return [f"#R{modem_id}T{ticks}"]
    return []


# owtt_teensy owtt_radio.cpp handle_config_command limits: an address is three digits up to 255,
# a period 1..3600 epochs with an optional trailing s.
_MAX_MODEM_ADDRESS = 255
_MAX_PERIOD_EPOCHS = 3600
_PERIOD = re.compile(r"^(\d+)[sS]?$")


def _address(text: str) -> str | None:
    """The three-digit modem address at the start of ``text``, or None."""
    # ASCII digits only: str.isdigit() also accepts e.g. superscripts, which int() rejects.
    if not re.fullmatch(r"[0-9]{3}", text[:3]) or int(text[:3]) > _MAX_MODEM_ADDRESS:
        return None
    return text[:3]


# The board's own commands: config, GPS, telemetry, bench. Every other line
# goes on to the modem (owtt_teensy owtt_host.cpp).
_TEENSY_COMMANDS = ("$Y", "$G", "$K", "$Z")


def teensy_replies(command: str, range_m: float, sound_velocity: float) -> list[str]:
    """Reply lines a Teensy OWTT front-end would emit for ``command`` (or ``[]``).

    A ``$Y<own_id><mode><args>`` config is checked in the firmware's order and
    answered as the board answers it: ``#A<id>`` from the modem, then
    ``#Y,OK,<id>,<W|R>`` or ``#Y,OK,<id>,T,<listen>,<period>``. A config the
    board refuses gets ``#E,Y,<reason>,<command>`` with the firmware's reason.
    The OWTT nodes gate startup on ``#Y,OK`` and retry on ``#E,Y``. ``$G``,
    ``$K`` and ``$Z`` get no reply from this fake. Anything else the board
    forwards to the modem, which answers as ``succorfish_replies`` does: a
    ``$B<nn><payload>`` with ``$B<nn>``, a ``$P<id>`` with the ``#R`` for
    ``range_m`` at ``sound_velocity``.
    """
    line = command.strip()
    if not line.startswith(_TEENSY_COMMANDS):
        return succorfish_replies(command, range_m, sound_velocity)
    if not line.startswith("$Y"):
        return []
    own = _address(line[2:])
    if own is None:
        return [f"#E,Y,BAD_OWN_ID,{line}"]
    mode, args = line[5:6].upper(), line[6:]
    if mode == "W" or mode == "R":
        if args:
            return [f"#E,Y,{'BAD_EXTRA' if mode == 'W' else 'BAD_ARGS'},{line}"]
        return [f"#A{own}", f"#Y,OK,{own},{mode}"]
    if mode == "T":
        listen = _address(args)
        if listen is None:
            return [f"#E,Y,BAD_LISTEN_ID,{line}"]
        period = _PERIOD.match(args[3:])
        if period is None or not 1 <= int(period[1]) <= _MAX_PERIOD_EPOCHS:
            return [f"#E,Y,BAD_PERIOD,{line}"]
        return [f"#A{own}", f"#Y,OK,{own},T,{listen},{int(period[1])}"]
    return [f"#E,Y,BAD_MODE,{line}"]


# --------------------------------------------------------------------------- #
# Test (dummy) backend                                                        #
# --------------------------------------------------------------------------- #

class TestBackend:
    """In-memory pretend modem: answers commands without any hardware."""

    __test__ = False  # not a pytest test class despite the 'Test' prefix

    def __init__(self,
                 profile: str = "succorfish",
                 terminator: str = "\r\n",
                 encoding: str = "utf-8",
                 read_timeout: float = 1.0,
                 range_m: float = 100.0,
                 sound_velocity: float = 1500.0,
                 drop_prob: float = 0.0,
                 garble_prob: float = 0.0,
                 logger: _WarningLogger | None = None,
                 rng: random.Random | None = None) -> None:
        self._chan = ByteChannel(read_timeout)
        self._terminator = terminator
        self._encoding = encoding
        self._partial = ""
        self._profile = profile
        self._range_m = range_m
        self._sound_velocity = sound_velocity
        self._drop_prob = drop_prob
        self._garble_prob = garble_prob
        self._rng = rng or random.Random()
        self._log = logger

    # ----- pyserial-like interface -----
    @property
    def in_waiting(self) -> int:
        return self._chan.in_waiting

    def read(self, size: int | None = 1) -> bytes:
        return self._chan.read(size)

    @property
    def is_open(self) -> bool:
        return self._chan.is_open

    def close(self) -> None:
        self._chan.close()

    def write(self, data: bytes) -> int:
        # tx_bytes writes a binary $B<nn><payload> whole, with no terminator
        # (the payload may hold CR/LF), so it is answered as one command.
        whole = bytes(data).decode("latin-1")
        if not self._partial and broadcast_echo(whole) is not None:
            self._answer(whole)
            return len(data)
        text = self._partial + data.decode(self._encoding, "replace")
        lines, self._partial = split_lines(text)
        for line in lines:
            self._answer(line)
        return len(data)

    # ----- internals -----
    def _answer(self, command: str) -> None:
        for reply in self._replies(command):
            reply = self._maybe_fault(reply)
            if reply is None:
                continue
            self._chan.feed(
                (reply + self._terminator).encode(self._encoding, "replace"))

    def _replies(self, line: str) -> list[str]:
        if self._profile == "teensy":
            return teensy_replies(line, self._range_m, self._sound_velocity)
        return succorfish_replies(line, self._range_m, self._sound_velocity)

    def _maybe_fault(self, reply: str) -> str | None:
        if self._drop_prob and self._rng.random() < self._drop_prob:
            if self._log:
                self._log.warning(f"[test backend] dropped reply {reply!r}")
            return None
        if self._garble_prob and self._rng.random() < self._garble_prob:
            garbled = _garble(reply, self._rng)
            if self._log:
                self._log.warning(
                    f"[test backend] garbled reply {reply!r} -> {garbled!r}")
            return garbled
        return reply
