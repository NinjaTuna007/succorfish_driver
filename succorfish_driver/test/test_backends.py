"""Pure unit tests for the pluggable driver backends (no ROS, no hardware).

Covers the in-memory byte channel, the 'test' modem model (Succorfish ping and
Teensy config), and fault injection.
"""

import random

from succorfish_driver.backends import (
    ByteChannel,
    TestBackend,
    split_lines,
    succorfish_replies,
    teensy_replies,
)
from succorfish_driver.nm3_frame import PING_TICK_S


def _teensy(command: str) -> list[str]:
    return teensy_replies(command, 100.0, 1500.0)


# --------------------------------------------------------------------------- #
# split_lines / ByteChannel                                                   #
# --------------------------------------------------------------------------- #

def test_split_lines_keeps_incomplete_remainder():
    lines, remainder = split_lines("$P001\r\n$Y101R\r\n$par")
    assert lines == ["$P001", "$Y101R"]
    assert remainder == "$par"


def test_split_lines_complete_leaves_empty_remainder():
    lines, remainder = split_lines("a\r\nb\r\n")
    assert lines == ["a", "b"]
    assert remainder == ""


def test_byte_channel_feed_read_close():
    chan = ByteChannel(read_timeout=0.05)
    chan.feed(b"hello")
    assert chan.in_waiting == 5
    assert chan.read(3) == b"hel"
    assert chan.read(10) == b"lo"
    # Empty + closed returns immediately without blocking.
    chan.close()
    assert chan.read(1) == b""
    assert chan.is_open is False


# --------------------------------------------------------------------------- #
# Modem models                                                                #
# --------------------------------------------------------------------------- #

def test_succorfish_ping_reply_encodes_range():
    # 1500 m at 1500 m/s -> ticks = 1500 / (PING_TICK_S * 1500) = 32000.
    replies = succorfish_replies("$P007", range_m=1500.0, sound_velocity=1500.0)
    assert replies == ["#R007T32000"]
    # And the client-side conversion recovers the range.
    ticks = int(replies[0].split("T")[1])
    assert abs(PING_TICK_S * 1500.0 * ticks - 1500.0) < 1e-6


def test_succorfish_ignores_non_ping():
    assert succorfish_replies("$Y101R", 100.0, 1500.0) == []


def test_teensy_config_is_acked_like_the_board():
    # The modem's #A, then the Teensy's #Y,OK in the firmware's format.
    assert _teensy("$Y101R") == ["#A101", "#Y,OK,101,R"]
    assert _teensy("$Y007w") == ["#A007", "#Y,OK,007,W"]
    assert _teensy("$Y042T0074s") == ["#A042", "#Y,OK,042,T,007,4"]
    assert _teensy("$Y043T0420012") == ["#A043", "#Y,OK,043,T,042,12"]


def test_teensy_refuses_config_with_the_firmware_reason():
    assert _teensy("$Y999R") == ["#E,Y,BAD_OWN_ID,$Y999R"]
    assert _teensy("$Y07R") == ["#E,Y,BAD_OWN_ID,$Y07R"]
    assert _teensy("$Y0²7R") == ["#E,Y,BAD_OWN_ID,$Y0²7R"]
    assert _teensy("$Y042Wx") == ["#E,Y,BAD_EXTRA,$Y042Wx"]
    assert _teensy("$Y042Rx") == ["#E,Y,BAD_ARGS,$Y042Rx"]
    assert _teensy("$Y042T9994s") == ["#E,Y,BAD_LISTEN_ID,$Y042T9994s"]
    assert _teensy("$Y042T0000s") == ["#E,Y,BAD_PERIOD,$Y042T0000s"]
    assert _teensy("$Y042T0003601s") == ["#E,Y,BAD_PERIOD,$Y042T0003601s"]
    assert _teensy("$Y042X") == ["#E,Y,BAD_MODE,$Y042X"]


def test_teensy_fake_ignores_gps_and_telemetry():
    assert _teensy("$G59.0,18.0") == []
    assert _teensy("$K05hello") == []
    assert _teensy("$ZTICKHZ?") == []


def test_teensy_forwards_a_ping_to_the_modem():
    """The board passes $P on in every mode; the modem answers #R as it would on its own."""
    assert teensy_replies("$P001", 150.0, 1500.0) == ["#R001T3200"]   # 150 m = 100 ms = 3200 counts


def test_fakes_echo_a_whole_broadcast_as_the_nm3_does():
    for replies in (_teensy, lambda c: succorfish_replies(c, 100.0, 1500.0)):
        assert replies("$B05He\nlo") == ["$B05"]
        assert replies("$B02OK") == ["$B02"]
        # Not the length the header says: the modem would still be waiting, or refuse it.
        assert replies("$B05He") == []
        assert replies("$B02OK\r\n") == []


# --------------------------------------------------------------------------- #
# TestBackend (in-memory pretend modem)                                       #
# --------------------------------------------------------------------------- #

def test_test_backend_succorfish_ping_roundtrip():
    be = TestBackend(profile="succorfish", read_timeout=0.1,
                     range_m=100.0, sound_velocity=1500.0)
    be.write(b"$P007\r\n")
    line = be.read(be.in_waiting).decode()
    assert line.strip() == "#R007T2133"  # round(100 / 0.046875)


def test_test_backend_teensy_config_ack():
    be = TestBackend(profile="teensy", read_timeout=0.1)
    be.write(b"$Y101R\r\n")
    assert be.read(be.in_waiting).decode().split() == ["#A101", "#Y,OK,101,R"]


def test_test_backend_echoes_a_binary_broadcast_written_whole():
    for profile in ("teensy", "succorfish"):
        be = TestBackend(profile=profile, read_timeout=0.1)
        be.write(b"$B05\r\x00\n\xff\n")
        assert be.read(be.in_waiting) == b"$B05\r\n"
        # A text $B through tx gets its terminator from the driver and is echoed too.
        be.write(b"$B0459.1\r\n")
        assert be.read(be.in_waiting) == b"$B04\r\n"


def test_test_backend_drop_fault_suppresses_reply():
    be = TestBackend(profile="succorfish", read_timeout=0.05, drop_prob=1.0)
    be.write(b"$P007\r\n")
    assert be.in_waiting == 0


def test_test_backend_garble_fault_changes_reply():
    be = TestBackend(profile="succorfish", read_timeout=0.05, garble_prob=1.0,
                     rng=random.Random(1))
    be.write(b"$P007\r\n")
    line = be.read(be.in_waiting).decode().strip()
    assert line != "#R007T2133" and line  # corrupted but non-empty
