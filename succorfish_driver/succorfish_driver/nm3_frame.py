"""NM3 data-frame codec and the air time of one data packet. No ROS and no serial port.

The modem frame is ``$B`` / ``#B``, ``$U`` / ``#U``, and ``#R``, the answer to a
``$P`` ping (or ``#TO`` when none comes back). The address is
the three-digit modem id (0–255). The two-digit length counts payload bytes.
Anything after that payload is an optional ASCII trailer (``Q`` link quality,
``D`` Doppler, ``T`` timestamp), not part of the payload.

Application layouts (ASCII position, DCCL, the stick timestamp envelope)
stay with the caller. This module cuts the header, and gives how long a data
packet occupies the channel (Delphis user guide v4, section 5.2).
"""

from dataclasses import dataclass
from enum import Enum, auto
from typing import Literal

# Delphis user guide v4 §5.2: a data packet of n payload bytes occupies the
# channel for 0.105 + (n + 16) * 0.0125 seconds. The 16 bytes are the modem's
# own overhead; n is the $B / $U length field, two digits.
_DATA_PACKET_FIXED_S = 0.105
_DATA_PACKET_S_PER_BYTE = 0.0125
_DATA_PACKET_OVERHEAD_BYTES = 16
_DATA_PACKET_MAX_BYTES = 99
_MAX_MODEM_ADDRESS = 255

# NM3 serial-command manual, $P: "the propagation time <ttt> is a 16 kHz
# counter. Range = <ttt> x c x 3.125e-5". The counter runs over the round
# trip, so one count is 31.25 us of one-way flight.
PING_TICK_S = 3.125e-5
# What the NM3 writes when no ping reply came back.
PING_TIMEOUT_LINE = '#TO'


class Nm3FrameKind(Enum):
    """Which NM3 frame ``parse`` cut: ``#B``, ``#U`` or ``#R``."""

    BROADCAST = auto()
    UNICAST = auto()
    RANGE = auto()


class _HeaderState(Enum):
    INCOMPLETE = auto()


# header_layout's answer while a ``#B`` / ``#U`` header has not all arrived:
# the assembler waits for more bytes instead of treating the buffer as text.
INCOMPLETE_HEADER = _HeaderState.INCOMPLETE


def _as_bytes(data: bytes | bytearray | memoryview | str) -> bytes:
    if isinstance(data, (bytes, bytearray, memoryview)):
        return bytes(data)
    if isinstance(data, str):
        # Latin-1 so a binary blob that arrived as a str still round-trips.
        return data.encode('latin-1')
    raise TypeError(f'expected bytes or str, got {type(data)!r}')


def _digits2(buf: bytes, offset: int) -> int | None:
    """Two-digit ASCII integer at ``offset``, or None."""
    if offset + 2 > len(buf):
        return None
    a, b = buf[offset], buf[offset + 1]
    if 0x30 <= a <= 0x39 and 0x30 <= b <= 0x39:
        return (a - 0x30) * 10 + (b - 0x30)
    return None


def _all_digits(buf: bytes, start: int, end: int) -> bool:
    return all(0x30 <= buf[i] <= 0x39 for i in range(start, end))


def header_layout(
    buf: bytes | bytearray,
) -> tuple[int, int] | Literal[_HeaderState.INCOMPLETE] | None:
    """Length-prefixed ``#B`` / ``#U`` layout, for the UART assembler.

    Returns ``(payload_start, nbytes)``, ``INCOMPLETE_HEADER`` when the header
    is still short, or ``None`` when ``buf`` is not a data frame.
    """
    if not buf:
        return None
    if buf[0] != 0x23:  # '#'
        return None
    if len(buf) < 2:
        return INCOMPLETE_HEADER
    if buf[1] == 0x42:  # 'B'  #B<aaa><nn>
        if len(buf) < 7:
            return INCOMPLETE_HEADER
        if not _all_digits(buf, 2, 7):
            return None
        return (7, _digits2(buf, 5))
    if buf[1] == 0x55:  # 'U'  #U<nn>
        if len(buf) < 4:
            return INCOMPLETE_HEADER
        n = _digits2(buf, 2)
        if n is None:
            return None
        return (4, n)
    return None


def length_prefixed(prefix: bytes | str, payload: bytes | str) -> bytes:
    """``prefix`` plus a two-digit byte count plus ``payload``.

    ``prefix`` is ASCII (``b'$B'``, ``b'$K'``, …). ``payload`` is ``bytes`` or
    ``str``. The length field is always two digits, so a 5-byte payload is
    ``05``. Payloads longer than the two-digit length field do not fit.
    """
    raw = _as_bytes(payload)
    if len(raw) > _DATA_PACKET_MAX_BYTES:
        raise ValueError(
            f'payload is {len(raw)} bytes; NM3 length is two digits, '
            f'0–{_DATA_PACKET_MAX_BYTES}')
    if isinstance(prefix, str):
        prefix = prefix.encode('ascii')
    return prefix + f'{len(raw):02d}'.encode('ascii') + raw


def build_broadcast(payload: bytes | str) -> bytes:
    """``$B<nn><payload>``."""
    return length_prefixed(b'$B', payload)


def data_packet_duration_s(payload_bytes: int) -> float:
    """Seconds one NM3 data packet of ``payload_bytes`` occupies the channel.

    Delphis user guide v4 §5.2: ``0.105 + (n + 16) * 0.0125``. ``n`` is the
    payload after the ``$B<nn>`` or ``$U<aaa><nn>`` header. Raises ``TypeError``
    unless ``payload_bytes`` is an int, and ``ValueError`` outside 0–99, which
    is all the two-digit length field can name.
    """
    if isinstance(payload_bytes, bool) or not isinstance(payload_bytes, int):
        raise TypeError(
            'data_packet_duration_s: payload_bytes must be an int, '
            f'got {type(payload_bytes).__name__}')
    if not 0 <= payload_bytes <= _DATA_PACKET_MAX_BYTES:
        raise ValueError(
            f'data_packet_duration_s: payload_bytes={payload_bytes}, '
            f'the NM3 length field is 0–{_DATA_PACKET_MAX_BYTES}')
    return (
        _DATA_PACKET_FIXED_S
        + (payload_bytes + _DATA_PACKET_OVERHEAD_BYTES) * _DATA_PACKET_S_PER_BYTE)


def broadcast_echo(command: bytes | str) -> str | None:
    """What the NM3 answers when it takes ``command``: ``$B<nn>``, or None.

    ``command`` must be a whole ``$B<nn><payload>``, exactly ``nn`` payload
    bytes and no terminator (the payload may be binary). A busy modem answers
    nothing; a Teensy in T or R mode passes the answer through.
    """
    raw = _as_bytes(command)
    if not raw.startswith(b'$B'):
        return None
    nbytes = _digits2(raw, 2)
    if nbytes is None or len(raw) != 4 + nbytes:
        return None
    return raw[:4].decode('ascii')


def _checked_address(address: int | str) -> int:
    addr = int(address)
    if addr < 0 or addr > _MAX_MODEM_ADDRESS:
        raise ValueError(f'modem address {addr} is outside 0–{_MAX_MODEM_ADDRESS}')
    return addr


def build_ping(address: int | str) -> str:
    """``$P<aaa>``: ping modem ``address``; it answers ``#R<aaa>T<ticks>`` or ``#TO``."""
    return f'$P{_checked_address(address):03d}'


def build_unicast(address: int | str, payload: bytes | str) -> bytes:
    """``$U<aaa><nn><payload>``. ``address`` is the destination modem id."""
    addr = _checked_address(address)
    raw = _as_bytes(payload)
    if len(raw) > _DATA_PACKET_MAX_BYTES:
        raise ValueError(
            f'payload is {len(raw)} bytes; NM3 length is two digits, '
            f'0–{_DATA_PACKET_MAX_BYTES}')
    return b'$U' + f'{addr:03d}'.encode('ascii') + f'{len(raw):02d}'.encode('ascii') + raw


def _parse_trailer(trailer: bytes) -> tuple[int | None, int | None, int | None]:
    """``Q<ll>``, ``D<±ddd>``, ``T<digits>`` in any order, then stop."""
    lqi = doppler = timestamp = None
    i = 0
    while i < len(trailer):
        tag = trailer[i]
        if tag == ord('Q') and i + 3 <= len(trailer) and _all_digits(trailer, i + 1, i + 3):
            lqi = int(trailer[i + 1:i + 3])
            i += 3
            continue
        if (
            tag == ord('D')
            and i + 5 <= len(trailer)
            and trailer[i + 1] in (ord('+'), ord('-'))
            and _all_digits(trailer, i + 2, i + 5)
        ):
            doppler = int(trailer[i + 1:i + 5])
            i += 5
            continue
        if tag == ord('T') and i + 2 <= len(trailer) and 0x30 <= trailer[i + 1] <= 0x39:
            j = i + 1
            while j < len(trailer) and 0x30 <= trailer[j] <= 0x39:
                j += 1
            timestamp = int(trailer[i + 1:j])
            i = j
            continue
        break
    return lqi, doppler, timestamp


@dataclass(frozen=True)
class Nm3Frame:
    """One NM3 data or range frame.

    ``source_id`` is the zero-padded modem address (``'111'``). Unicast
    uplinks (``#U``) do not carry a source address, so it is ``None``.
    ``range_ticks`` is set only for ``#R`` replies: the one-way flight is
    ``range_ticks * PING_TICK_S`` seconds.
    """

    kind: Nm3FrameKind
    payload: bytes
    source_address: int | None = None
    lqi: int | None = None
    doppler: int | None = None
    timestamp_count: int | None = None
    range_ticks: int | None = None

    @property
    def source_id(self) -> str | None:
        if self.source_address is None:
            return None
        return f'{self.source_address:03d}'

    def payload_text(self) -> str | None:
        """ASCII payload, or None when the bytes are not ASCII."""
        try:
            return self.payload.decode('ascii')
        except UnicodeDecodeError:
            return None


def parse(frame: bytes | str) -> Nm3Frame | None:
    """Parse one complete frame (CRLF already removed).

    Accepts ``#B``, ``#U``, and ``#R``. Returns ``None`` when the bytes are
    not that frame or the length field overruns the buffer.
    """
    raw = _as_bytes(frame)
    if len(raw) >= 2 and raw[1] in (ord('B'), ord('U')) and raw[0] == ord('#'):
        return _parse_data(raw)
    if raw.startswith(b'#R'):
        return _parse_range(raw)
    return None


def _parse_data(raw: bytes) -> Nm3Frame | None:
    header = header_layout(raw)
    if header is None or header is INCOMPLETE_HEADER:
        return None
    payload_start, nbytes = header
    payload_end = payload_start + nbytes
    if len(raw) < payload_end:
        return None
    payload = raw[payload_start:payload_end]
    lqi, doppler, timestamp = _parse_trailer(raw[payload_end:])
    if raw[1] == ord('B'):
        source = int(raw[2:5])
        if source > _MAX_MODEM_ADDRESS:
            return None
        return Nm3Frame(
            kind=Nm3FrameKind.BROADCAST,
            source_address=source,
            payload=payload,
            lqi=lqi,
            doppler=doppler,
            timestamp_count=timestamp,
        )
    return Nm3Frame(
        kind=Nm3FrameKind.UNICAST,
        payload=payload,
        lqi=lqi,
        doppler=doppler,
        timestamp_count=timestamp,
    )


def _parse_range(raw: bytes) -> Nm3Frame | None:
    # #R<aaa>T<ticks>
    if len(raw) < 6 or raw[5] != ord('T') or not _all_digits(raw, 2, 5):
        return None
    ticks = raw[6:]
    if not ticks or not _all_digits(ticks, 0, len(ticks)):
        return None
    return Nm3Frame(
        kind=Nm3FrameKind.RANGE,
        source_address=int(raw[2:5]),
        payload=b'',
        range_ticks=int(ticks),
    )
