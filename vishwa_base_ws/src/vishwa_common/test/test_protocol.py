import pytest

from vishwa_common.protocol import (
    MAX_PAYLOAD,
    PROTOCOL_VERSION,
    FrameParser,
    crc16_ccitt_false,
    encode_frame,
)


def test_crc_known_vector():
    assert crc16_ccitt_false(b"123456789") == 0x29B1


def test_frame_roundtrip_and_wire_layout():
    frame = encode_frame(1, 0x1234, bytes([1, 2, 3, 4]), version=PROTOCOL_VERSION)
    assert frame[:2] == b"\xaa\x55"
    assert frame[2] == PROTOCOL_VERSION
    assert frame[3] == 1
    assert frame[4:6] == bytes([0x34, 0x12])
    assert frame[6:8] == bytes([4, 0])
    assert frame[8:12] == bytes([1, 2, 3, 4])
    crc = crc16_ccitt_false(frame[2:12])
    assert frame[12:14] == bytes([crc & 0xFF, crc >> 8])

    parser = FrameParser()
    parsed = parser.feed(frame)
    assert len(parsed) == 1
    assert parsed[0].msg_type == 1
    assert parsed[0].sequence == 0x1234
    assert parsed[0].payload == bytes([1, 2, 3, 4])
    assert parser.frames_ok == 1
    assert parser.buffered_bytes == 0


def test_byte_by_byte_and_split_markers():
    parser = FrameParser()
    data = encode_frame(2, 1, b"abc") + encode_frame(3, 2, b"") + encode_frame(4, 3, b"xyz")
    frames = []
    for byte in data:
        frames.extend(parser.feed(bytes([byte])))
    assert [(f.msg_type, f.sequence, f.payload) for f in frames] == [
        (2, 1, b"abc"),
        (3, 2, b""),
        (4, 3, b"xyz"),
    ]
    assert parser.crc_errors == 0


def test_garbage_and_resync_inside_corrupt_frame():
    good = encode_frame(5, 9, b"hello")
    corrupt = bytearray(encode_frame(5, 8, b"world" + bytes([0xAA, 0x55, 1, 5, 0, 0, 1, 0, 0x00])))
    corrupt[10] ^= 0xFF  # break the CRC of the first frame
    parser = FrameParser()
    frames = parser.feed(b"\x00\x01\x02garbage" + bytes(corrupt) + b"\xaa" + good)
    assert any(f.payload == b"hello" and f.sequence == 9 for f in frames)
    assert parser.crc_errors >= 1
    assert parser.bytes_discarded > 0


def test_invalid_length_version_and_bad_crc_are_rejected():
    parser = FrameParser()
    # Unsupported version
    bad_version = bytearray(encode_frame(1, 0, b"x"))
    bad_version[2] = 9
    # Claimed length > MAX_PAYLOAD
    bad_length = b"\xaa\x55\x01\x01\x00\x00\xff\xff" + b"payload"
    # Flipped payload bit => CRC error
    bad_crc = bytearray(encode_frame(1, 1, b"abcd"))
    bad_crc[9] ^= 0x01
    assert parser.feed(bytes(bad_version)) == []
    assert parser.feed(bad_length) == []
    assert parser.feed(bytes(bad_crc)) == []
    assert parser.version_errors == 1
    assert parser.length_errors == 1
    assert parser.crc_errors == 1
    # A good frame afterwards must still parse.
    frames = parser.feed(encode_frame(7, 42, b"ok"))
    assert len(frames) == 1 and frames[0].sequence == 42


def test_encode_validation():
    with pytest.raises(ValueError):
        encode_frame(1, 70000, b"")
    with pytest.raises(ValueError):
        encode_frame(1, 0, b"x" * (MAX_PAYLOAD + 1))
    with pytest.raises(ValueError):
        encode_frame(256, 0, b"")


def test_max_payload_roundtrip():
    payload = bytes(range(MAX_PAYLOAD))
    parser = FrameParser()
    frames = parser.feed(encode_frame(7, 0xFFFF, payload))
    assert len(frames) == 1
    assert frames[0].payload == payload
