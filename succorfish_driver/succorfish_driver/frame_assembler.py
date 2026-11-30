"""Assemble UART bytes into complete frames, including NM3 length-prefixed data.

Text commands and acks are newline-delimited. Broadcast/unicast *data* frames
are not: ``#B<aaa><nn><data>...`` / ``#U<nn><data>...`` carry ``nn`` payload
bytes that may include CR/LF. The length field is consumed first, then the
optional ASCII trailer (LQI / Doppler / timestamp) is read until CRLF.

Kept free of ROS so it can be unit-tested directly. The ``#B`` / ``#U``
header layout lives in ``nm3_frame.header_layout`` so the stream splitter
and the frame parser share one length rule.
"""

from collections.abc import Iterator

from succorfish_driver.nm3_frame import INCOMPLETE_HEADER, header_layout


_PRINTABLE = frozenset(range(0x20, 0x7F))


def payload_is_printable(frame: bytes, payload_start: int, nbytes: int) -> bool:
    """True when the NM3 data payload is 7-bit printable ASCII."""
    chunk = frame[payload_start:payload_start + nbytes]
    return len(chunk) == nbytes and all(b in _PRINTABLE for b in chunk)


class FrameAssembler:
    """Accumulates raw UART bytes and yields complete frames (CRLF stripped).

    Each yielded item is ``(raw_bytes, text_line_or_none)``. ``text_line`` is
    a UTF-8 string suitable for ``SerialLine`` when the frame is a normal
    newline record, or an NM3 data frame whose payload is printable. Binary
    data frames yield ``text_line is None`` so existing string subscribers
    do not see a split or mojibake line.
    """

    def __init__(self, encoding: str = "utf-8", errors: str = "replace") -> None:
        self._buf = bytearray()
        self.encoding = encoding
        self.errors = errors

    def feed(self, chunk: bytes) -> Iterator[tuple[bytes, str | None]]:
        if not chunk:
            return
        self._buf.extend(chunk)
        while True:
            frame = self._pop_frame()
            if frame is None:
                break
            yield frame

    def _pop_frame(self) -> tuple[bytes, str | None] | None:
        buf = self._buf
        if not buf:
            return None

        header = header_layout(buf)
        if header is INCOMPLETE_HEADER:
            return None
        if header is not None:
            payload_start, nbytes = header
            # Payload, then optional ASCII trailer, then CRLF.
            after_payload = payload_start + nbytes
            if len(buf) < after_payload:
                return None
            nl = bytes(buf[after_payload:]).find(b'\n')
            if nl == -1:
                return None
            end = after_payload + nl
            raw = bytes(buf[:end])
            if raw.endswith(b'\r'):
                raw = raw[:-1]
            del buf[:end + 1]
            text = None
            if payload_is_printable(raw, payload_start, nbytes):
                text = raw.decode(self.encoding, self.errors).strip()
            return raw, text

        nl = buf.find(b'\n')
        if nl == -1:
            return None
        raw = bytes(buf[:nl])
        if raw.endswith(b'\r'):
            raw = raw[:-1]
        del buf[:nl + 1]
        if not raw:
            return self._pop_frame()
        text = raw.decode(self.encoding, self.errors).strip()
        if not text:
            return self._pop_frame()
        return raw, text

    @property
    def pending(self) -> bytes:
        return bytes(self._buf)
