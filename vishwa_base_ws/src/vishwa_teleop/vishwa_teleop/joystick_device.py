"""Pure-Python Linux joystick API (``/dev/input/js*``) backend.

No third-party packages are required. The joystick API reports 15-bit signed
axis values (-32767..32767) and button values 0/1 in fixed 8-byte events.
"""

from __future__ import annotations

import errno
import fcntl
import os
import struct
from dataclasses import dataclass
from typing import List

JS_EVENT_BUTTON = 0x01
JS_EVENT_AXIS = 0x02
JS_EVENT_INIT = 0x80

_EVENT = struct.Struct("<IhBB")

# Linux ioctl encodings from <linux/joystick.h>.
_JSIOCGNAME_128 = 0x80806A13  # _IOC(_IOC_READ, 'j', 0x13, 128)
_JSIOCGAXES = 0x80016A11      # _IOR('j', 0x11, uint8)
_JSIOCGBUTTONS = 0x80016A12   # _IOR('j', 0x12, uint8)


class JoystickDeviceError(RuntimeError):
    """Device could not be opened, disconnected, or failed to read."""


@dataclass(frozen=True)
class JsEvent:
    time_ms: int
    value: int
    type: int
    number: int
    initial: bool

    @property
    def is_axis(self) -> bool:
        return (self.type & ~JS_EVENT_INIT) == JS_EVENT_AXIS

    @property
    def is_button(self) -> bool:
        return (self.type & ~JS_EVENT_INIT) == JS_EVENT_BUTTON


class JsEventParser:
    """Incremental parser for 8-byte ``struct js_event`` records."""

    def __init__(self) -> None:
        self._buffer = bytearray()

    def feed(self, data: bytes) -> List[JsEvent]:
        if data:
            self._buffer.extend(data)
        events: List[JsEvent] = []
        while len(self._buffer) >= _EVENT.size:
            timestamp, value, raw_type, number = _EVENT.unpack_from(self._buffer, 0)
            del self._buffer[: _EVENT.size]
            events.append(
                JsEvent(
                    time_ms=int(timestamp),
                    value=int(value),
                    type=int(raw_type & ~JS_EVENT_INIT),
                    number=int(number),
                    initial=bool(raw_type & JS_EVENT_INIT),
                )
            )
        return events

    @property
    def buffered_bytes(self) -> int:
        return len(self._buffer)


class LinuxJoystick:
    """Non-blocking reader for one Linux joystick device."""

    def __init__(self, path: str) -> None:
        self.path = path
        try:
            self._fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
        except OSError as exc:
            raise JoystickDeviceError(f"cannot open joystick {path}: {exc}") from exc
        self._parser = JsEventParser()
        self.name = ""
        self.axis_count = 0
        self.button_count = 0
        self._query_identity()

    def _query_identity(self) -> None:
        try:
            name_buffer = bytearray(128)
            fcntl.ioctl(self._fd, _JSIOCGNAME_128, name_buffer)
            self.name = bytes(name_buffer).split(b"\0", 1)[0].decode("utf-8", "replace")
        except OSError:
            self.name = os.path.basename(self.path)
        for attribute, request in (("axis_count", _JSIOCGAXES), ("button_count", _JSIOCGBUTTONS)):
            try:
                buffer = bytearray(1)
                fcntl.ioctl(self._fd, request, buffer)
                setattr(self, attribute, int(buffer[0]))
            except OSError:
                pass

    def fileno(self) -> int:
        return self._fd

    def read_events(self) -> List[JsEvent]:
        events: List[JsEvent] = []
        while True:
            try:
                data = os.read(self._fd, 4096)
            except BlockingIOError:
                break
            except OSError as exc:
                if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                    break
                raise JoystickDeviceError(f"joystick read failed: {exc}") from exc
            if not data:
                raise JoystickDeviceError("joystick device closed (EOF)")
            events.extend(self._parser.feed(data))
            if len(data) < 4096:
                # All currently queued data has been consumed; one more read
                # would return EAGAIN on the non-blocking descriptor.
                break
        return events

    def close(self) -> None:
        if self._fd >= 0:
            try:
                os.close(self._fd)
            except OSError:
                pass
            self._fd = -1


def open_joystick(primary: str, fallback: str = "") -> LinuxJoystick:
    """Open ``primary`` (e.g. a stable by-id path), falling back to ``fallback``."""
    errors: List[str] = []
    candidates: List[str] = []
    for candidate in (primary, fallback):
        candidate = (candidate or "").strip()
        if candidate and candidate not in candidates:
            candidates.append(candidate)
    for candidate in candidates:
        try:
            return LinuxJoystick(candidate)
        except JoystickDeviceError as exc:
            errors.append(str(exc))
    raise JoystickDeviceError("; ".join(errors) if errors else "no joystick device path configured")
