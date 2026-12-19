import struct

import pytest

from vishwa_teleop.joystick_device import (
    JS_EVENT_AXIS,
    JS_EVENT_BUTTON,
    JS_EVENT_INIT,
    JsEvent,
    JsEventParser,
    open_joystick,
)


def pack(ts, value, event_type, number, initial=False):
    raw_type = event_type | (JS_EVENT_INIT if initial else 0)
    return struct.pack("<IhBB", ts, value, raw_type, number)


def test_parser_decodes_buttons_axes_and_initial_flag():
    parser = JsEventParser()
    data = (
        pack(1000, 1, JS_EVENT_BUTTON, 6)
        + pack(1001, 0, JS_EVENT_BUTTON, 0, initial=True)
        + pack(1002, -32767, JS_EVENT_AXIS, 1, initial=True)
        + pack(1003, 32767, JS_EVENT_AXIS, 2)
    )
    events = parser.feed(data)
    assert events == [
        JsEvent(1000, 1, JS_EVENT_BUTTON, 6, False),
        JsEvent(1001, 0, JS_EVENT_BUTTON, 0, True),
        JsEvent(1002, -32767, JS_EVENT_AXIS, 1, True),
        JsEvent(1003, 32767, JS_EVENT_AXIS, 2, False),
    ]
    assert [e.is_button for e in events] == [True, True, False, False]
    assert [e.is_axis for e in events] == [False, False, True, True]
    assert parser.buffered_bytes == 0


def test_parser_handles_arbitrary_fragmentation_and_partial_trailer():
    parser = JsEventParser()
    stream = pack(1, 1, JS_EVENT_BUTTON, 0) + pack(2, -123, JS_EVENT_AXIS, 1) + b"\x01\x02\x03"
    events = []
    for index in range(len(stream)):
        events.extend(parser.feed(stream[index : index + 1]))
    assert [e.value for e in events] == [1, -123]
    assert parser.buffered_bytes == 3


def test_parser_empty_feed_is_noop():
    parser = JsEventParser()
    assert parser.feed(b"") == []
    assert parser.buffered_bytes == 0


def test_open_joystick_reports_missing_devices():
    with pytest.raises(Exception) as excinfo:
        open_joystick("/dev/input/definitely-not-a-joystick", "/dev/input/also-missing")
    message = str(excinfo.value)
    assert "definitely-not-a-joystick" in message
    with pytest.raises(Exception):
        open_joystick("", "")
