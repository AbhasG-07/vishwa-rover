"""VISHWA serial framing shared by the Teensy and ESP32 bridges.

Wire format (all multi-byte integers are little-endian)::

    +--------+--------+---------+----------+------------+----------+-------------+-------+
    | SOF1   | SOF2   | VERSION | MSG_TYPE | SEQ (u16)  | LEN (u16)| PAYLOAD     | CRC16 |
    | 0xAA   | 0x55   | u8      | u8       | 2 bytes    | 2 bytes  | LEN bytes   | 2 B   |
    +--------+--------+---------+----------+------------+----------+-------------+-------+

* VERSION is 1.
* LEN is 0..MAX_PAYLOAD (64).
* CRC16 is CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, xorout 0)
  computed over VERSION, MSG_TYPE, SEQ, LEN and PAYLOAD.
* The parser is byte-stream oriented and resynchronises after garbage, bad
  lengths, unsupported versions and CRC failures without blocking.

This module intentionally has no ROS or serial dependency so it can be unit
tested on any machine. The firmware implements the identical algorithm in C++.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable, List, Optional, Union

SOF1 = 0xAA
SOF2 = 0x55
START = bytes((SOF1, SOF2))
PROTOCOL_VERSION = 1
MAX_PAYLOAD = 64
HEADER_LEN = 8  # SOF1, SOF2, VERSION, MSG_TYPE, SEQ(u16), LEN(u16)
CRC_LEN = 2
FRAME_OVERHEAD = HEADER_LEN + CRC_LEN


def crc16_ccitt_false(data: Union[bytes, bytearray, memoryview]) -> int:
    """CRC-16/CCITT-FALSE: poly=0x1021, init=0xFFFF, refin=false, refout=false, xorout=0."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


@dataclass(frozen=True)
class Frame:
    """A validated protocol frame."""

    version: int
    msg_type: int
    sequence: int
    payload: bytes


def encode_frame(
    msg_type: int,
    sequence: int,
    payload: Union[bytes, bytearray] = b"",
    version: int = PROTOCOL_VERSION,
) -> bytes:
    """Encode one frame. Raises ValueError for values that cannot be represented."""
    payload = bytes(payload)
    if not 0 <= int(msg_type) <= 0xFF:
        raise ValueError("msg_type must fit in uint8")
    if not 0 <= int(version) <= 0xFF:
        raise ValueError("version must fit in uint8")
    if not 0 <= int(sequence) <= 0xFFFF:
        raise ValueError("sequence must fit in uint16")
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(f"payload length {len(payload)} exceeds MAX_PAYLOAD={MAX_PAYLOAD}")
    body = bytes(
        (
            int(version),
            int(msg_type),
            int(sequence) & 0xFF,
            (int(sequence) >> 8) & 0xFF,
            len(payload) & 0xFF,
            (len(payload) >> 8) & 0xFF,
        )
    ) + payload
    crc = crc16_ccitt_false(body)
    return START + body + bytes((crc & 0xFF, (crc >> 8) & 0xFF))


class FrameParser:
    """Incremental, non-blocking frame parser with error counters.

    Feed arbitrary chunks to :meth:`feed`; complete, CRC-valid frames are
    returned in arrival order. Malformed bytes are discarded one byte at a
    time so a valid start marker hidden inside a corrupt frame can resync.
    """

    def __init__(self, max_payload: int = MAX_PAYLOAD) -> None:
        if not 0 <= max_payload <= MAX_PAYLOAD:
            raise ValueError("max_payload out of range")
        self._max_payload = max_payload
        self._buffer = bytearray()
        self.frames_ok = 0
        self.crc_errors = 0
        self.version_errors = 0
        self.length_errors = 0
        self.framing_errors = 0
        # Bytes discarded while searching for a start marker or on resync.
        self.bytes_discarded = 0

    @property
    def buffered_bytes(self) -> int:
        return len(self._buffer)

    def reset(self) -> None:
        self._buffer.clear()

    def feed(self, data: Union[bytes, bytearray, memoryview]) -> List[Frame]:
        if data:
            self._buffer.extend(data)
        frames: List[Frame] = []
        while True:
            idx = self._buffer.find(START)
            if idx < 0:
                # Keep a trailing 0xAA because it may be the first byte of a marker
                # split across two reads.
                if self._buffer and self._buffer[-1] == SOF1:
                    self.bytes_discarded += max(0, len(self._buffer) - 1)
                    del self._buffer[:-1]
                else:
                    self.bytes_discarded += len(self._buffer)
                    self._buffer.clear()
                break
            if idx > 0:
                self.bytes_discarded += idx
                del self._buffer[:idx]
            if len(self._buffer) < HEADER_LEN:
                break

            version = self._buffer[2]
            msg_type = self._buffer[3]
            sequence = self._buffer[4] | (self._buffer[5] << 8)
            length = self._buffer[6] | (self._buffer[7] << 8)

            if version != PROTOCOL_VERSION:
                self.version_errors += 1
                self.framing_errors += 1
                del self._buffer[0]
                continue
            if length > self._max_payload:
                self.length_errors += 1
                self.framing_errors += 1
                del self._buffer[0]
                continue

            total = HEADER_LEN + length + CRC_LEN
            if len(self._buffer) < total:
                break

            body = self._buffer[2 : HEADER_LEN + length]
            received_crc = self._buffer[HEADER_LEN + length] | (
                self._buffer[HEADER_LEN + length + 1] << 8
            )
            calculated_crc = crc16_ccitt_false(body)
            if received_crc != calculated_crc:
                self.crc_errors += 1
                self.framing_errors += 1
                # Drop only the first marker byte so a real marker inside the
                # corrupt frame can still be found.
                del self._buffer[0]
                continue

            payload = bytes(self._buffer[HEADER_LEN : HEADER_LEN + length])
            frames.append(Frame(version, msg_type, sequence, payload))
            self.frames_ok += 1
            del self._buffer[:total]
        return frames

    def feed_iter(self, chunks: Iterable[Union[bytes, bytearray, memoryview]]) -> List[Frame]:
        result: List[Frame] = []
        for chunk in chunks:
            result.extend(self.feed(chunk))
        return result
