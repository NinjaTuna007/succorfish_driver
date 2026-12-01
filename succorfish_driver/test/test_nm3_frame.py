"""NM3 frame codec: address, length, payload bytes, trailer. No ROS."""

import pytest

from succorfish_driver.nm3_frame import (
    INCOMPLETE_HEADER,
    PING_TICK_S,
    Nm3FrameKind,
    broadcast_echo,
    build_broadcast,
    build_ping,
    build_unicast,
    data_packet_duration_s,
    header_layout,
    parse,
)


def test_broadcast_address_is_three_digits():
    frame = b'#B11105Hello'
    msg = parse(frame)
    assert msg.kind is Nm3FrameKind.BROADCAST
    assert msg.source_address == 111
    assert msg.source_id == '111'
    assert msg.payload == b'Hello'


def test_broadcast_trailer_is_not_payload():
    msg = parse(b'#B00705HelloQ56D-012T00000000000014')
    assert msg.payload == b'Hello'
    assert msg.lqi == 56
    assert msg.doppler == -12
    assert msg.timestamp_count == 14


def test_payload_keeps_interior_newline_and_binary():
    newline = b'He\nlo'
    msg = parse(b'#B00705' + newline)
    assert msg.payload == newline
    binary = bytes([0x00, 0xFF, 0x0A])
    msg = parse(b'#B11103' + binary)
    assert msg.payload == binary
    assert msg.source_id == '111'
    assert msg.payload_text() is None


def test_short_payload_rejected():
    assert parse(b'#B00733short') is None
    assert parse(b'#B007foo') is None
    assert parse(b'hello') is None


def test_address_above_255_rejected():
    assert parse(b'#B25602OK') is None


def test_unicast_has_no_source_on_uplink():
    msg = parse(b'#U02OK')
    assert msg.kind is Nm3FrameKind.UNICAST
    assert msg.source_id is None
    assert msg.payload == b'OK'


def test_range_ticks():
    msg = parse('#R111T32000')
    assert msg.kind is Nm3FrameKind.RANGE
    assert msg.source_id == '111'
    assert msg.range_ticks == 32000


def test_build_ping_and_its_tick():
    assert build_ping(1) == '$P001'
    assert build_ping('042') == '$P042'
    with pytest.raises(ValueError):
        build_ping(256)
    # 32000 counts of the 16 kHz round-trip counter: one second each way.
    assert parse('#R111T32000').range_ticks * PING_TICK_S == pytest.approx(1.0)


def test_build_broadcast_and_unicast():
    assert build_broadcast(b'He\nlo') == b'$B05He\nlo'
    assert build_broadcast('OK') == b'$B02OK'
    assert build_unicast(111, b'OK') == b'$U11102OK'
    with pytest.raises(ValueError):
        build_unicast(256, b'OK')


def test_header_layout_matches_assembler_cases():
    assert header_layout(b'#B00705Hello') == (7, 5)
    assert header_layout(b'#U04') == (4, 4)
    assert header_layout(b'#BUSY') is INCOMPLETE_HEADER
    assert header_layout(b'#BUSY\r\n') is None
    assert header_layout(b'#R001T1234') is None


def test_data_packet_duration_follows_the_manual():
    # 0.105 + (n + 16) * 0.0125. 24 is the locked leader pose.
    assert data_packet_duration_s(0) == pytest.approx(0.305)
    assert data_packet_duration_s(24) == pytest.approx(0.605)
    assert data_packet_duration_s(99) == pytest.approx(1.5425)


def test_data_packet_duration_rejects_a_length_the_field_cannot_name():
    with pytest.raises(ValueError, match='0–99'):
        data_packet_duration_s(100)
    with pytest.raises(ValueError, match='0–99'):
        data_packet_duration_s(-1)
    with pytest.raises(TypeError, match='int'):
        data_packet_duration_s(24.0)


def test_broadcast_echo_is_the_header_of_a_whole_broadcast():
    assert broadcast_echo(b'$B05He\nlo') == '$B05'
    assert broadcast_echo('$B02OK') == '$B02'
    assert broadcast_echo(b'$B05He') is None        # still arriving
    assert broadcast_echo(b'$B02OK\r\n') is None    # a terminator is not payload
    assert broadcast_echo(b'#B00102OK') is None
    assert broadcast_echo(b'$Bxx') is None
