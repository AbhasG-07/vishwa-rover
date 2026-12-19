"""Keyboard/UI backends for VISHWA base-station teleoperation."""

from __future__ import annotations

import os
import select
import termios
import time
import tty
from dataclasses import dataclass
from typing import List, Optional, Tuple


class BackendError(RuntimeError):
    pass


@dataclass(frozen=True)
class InputEvent:
    kind: str  # press | release | focus_lost | quit
    key: str = ""


class TtyUI:
    """ANSI live terminal interface written directly to the controlling TTY."""

    def __init__(self, read_write: bool = False) -> None:
        self.fd: Optional[int] = None
        self.owns_fd = True
        self._active = False
        flags = (os.O_RDWR if read_write else os.O_WRONLY) | os.O_NOCTTY
        try:
            self.fd = os.open("/dev/tty", flags)
        except OSError:
            self.fd = None

    @property
    def available(self) -> bool:
        return self.fd is not None

    def enter(self) -> None:
        if self.fd is None:
            return
        self._active = True
        self._write("\x1b[?1049h\x1b[?25l\x1b[2J\x1b[H")

    def _write(self, text: str) -> None:
        if self.fd is None or not self._active:
            return
        try:
            os.write(self.fd, text.encode("utf-8", errors="replace"))
        except OSError:
            pass

    def render(self, lines: List[str]) -> None:
        if self.fd is None or not self._active:
            return
        body = "\x1b[H" + "\r\n".join(f"{line}\x1b[K" for line in lines) + "\x1b[J"
        self._write(body)

    def leave(self) -> None:
        if self.fd is not None and self._active:
            self._write("\x1b[0m\x1b[?25h\x1b[?1049l")
            self._active = False

    def close(self) -> None:
        self.leave()
        if self.fd is not None and self.owns_fd:
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = None


class TerminalBackend:
    """Portable fallback using the TTY in cbreak mode (no key-up events)."""

    name = "terminal"
    supports_keyup = False

    def __init__(self, ui: TtyUI) -> None:
        if ui.fd is None:
            raise BackendError("No controlling terminal (/dev/tty) available for terminal backend")
        self.ui = ui
        self.fd = ui.fd
        try:
            self._old_attrs = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)
            os.set_blocking(self.fd, False)
        except (OSError, termios.error) as exc:
            raise BackendError(f"Cannot configure terminal: {exc}") from exc

    def enter(self) -> None:
        self.ui.enter()

    def get_modifiers(self) -> Tuple[bool, bool]:
        return False, False

    def poll(self, timeout: float) -> List[InputEvent]:
        try:
            ready, _, _ = select.select([self.fd], [], [], max(0.0, timeout))
        except (OSError, ValueError):
            return []
        if not ready:
            return []
        try:
            data = os.read(self.fd, 64)
        except (BlockingIOError, InterruptedError):
            return []
        except OSError:
            return []
        if not data:
            return []
        # A lone ESC may be the start of an escape sequence split across reads.
        if data == b"\x1b":
            try:
                more, _, _ = select.select([self.fd], [], [], 0.01)
            except (OSError, ValueError):
                more = []
            if more:
                try:
                    data += os.read(self.fd, 16)
                except OSError:
                    pass
        keys: List[str] = []
        i = 0
        while i < len(data):
            byte = data[i]
            if byte == 0x1B:
                if i + 1 < len(data) and data[i + 1] in (ord("["), ord("O")):
                    # CSI/SS3 sequence (arrows, function keys): ignore entirely.
                    j = i + 2
                    while j < len(data) and not (0x40 <= data[j] <= 0x7E):
                        j += 1
                    i = j + 1
                    continue
                keys.append("escape")
                i += 1
                continue
            if byte == 0x20:
                keys.append("space")
            elif 0x21 <= byte <= 0x7E:
                keys.append(chr(byte))
            # Other control bytes are ignored (Ctrl-C is delivered as SIGINT).
            i += 1
        return [InputEvent("press", key) for key in keys]

    def close(self) -> None:
        try:
            os.set_blocking(self.fd, True)
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self._old_attrs)
        except (OSError, termios.error):
            pass
        self.ui.leave()


class PygameBackend:
    """Windowed keyboard backend with true key-down/key-up and modifier state."""

    name = "pygame"
    supports_keyup = True

    HELP_LINES = (
        "VISHWA teleoperation keyboard capture",
        "",
        "W/S forward/reverse   A/D turn left/right   Q/E rotate CCW/CW",
        "SPACE stop   SHIFT slow   CTRL normal speed   ESC stop + exit",
        "1-9 servo presets (1-3 servo 1, 4-6 servo 2, 7-9 servo 3)",
        "Z X C V B toggle pumps 1-5   F all pumps OFF   R R reset science",
        "",
        "Live status is shown in the terminal UI. Keep this window focused.",
    )

    def __init__(self) -> None:
        try:
            os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
            import pygame  # type: ignore
        except Exception as exc:
            raise BackendError(f"pygame is not available: {exc}") from exc
        self.pygame = pygame
        if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY") or os.environ.get("SDL_VIDEODRIVER")):
            raise BackendError("No display server (DISPLAY/WAYLAND_DISPLAY) for pygame backend")
        try:
            pygame.display.init()
            pygame.font.init()
            self.screen = pygame.display.set_mode((860, 300))
            pygame.display.set_caption("VISHWA Teleop - keyboard capture (status in terminal)")
            self._draw_help()
            self._focus_lost = False
        except Exception as exc:
            raise BackendError(f"pygame display initialisation failed: {exc}") from exc

    def _draw_help(self) -> None:
        pygame = self.pygame
        self.screen.fill((18, 22, 30))
        try:
            font = pygame.font.SysFont("dejavusansmono,monospace", 16)
        except Exception:
            font = pygame.font.Font(None, 18)
        y = 14
        for line in self.HELP_LINES:
            surface = font.render(line, True, (225, 232, 240))
            self.screen.blit(surface, (16, y))
            y += 26
        pygame.display.flip()

    def enter(self) -> None:
        pass

    def _name(self, event) -> str:
        pygame = self.pygame
        if event.key == pygame.K_ESCAPE:
            return "escape"
        if event.key == pygame.K_SPACE:
            return "space"
        try:
            return pygame.key.name(event.key).lower()
        except Exception:
            return ""

    def get_modifiers(self) -> Tuple[bool, bool]:
        pygame = self.pygame
        mods = pygame.key.get_mods()
        shift = bool(mods & pygame.KMOD_SHIFT)
        ctrl = bool(mods & pygame.KMOD_CTRL)
        return shift, ctrl

    def poll(self, timeout: float) -> List[InputEvent]:
        pygame = self.pygame
        # pygame.event.get blocks only if we wait; use wait with bounded timeout.
        try:
            pygame.event.pump()
            events = pygame.event.get()
        except Exception:
            return []
        result: List[InputEvent] = []
        for event in events:
            if event.type == pygame.QUIT:
                result.append(InputEvent("quit"))
            elif event.type == pygame.KEYDOWN:
                if getattr(event, "repeat", False):
                    continue
                key = self._name(event)
                if key:
                    result.append(InputEvent("press", key))
            elif event.type == pygame.KEYUP:
                key = self._name(event)
                if key:
                    result.append(InputEvent("release", key))
            elif event.type == getattr(pygame, "WINDOWFOCUSLOST", -1):
                result.append(InputEvent("focus_lost"))
            elif event.type == pygame.ACTIVEEVENT and getattr(event, "gain", 1) == 0:
                result.append(InputEvent("focus_lost"))
        if timeout > 0.0:
            # Keep CPU usage reasonable without delaying input; events are
            # already drained above. This is a small cooperative pause only.
            time.sleep(min(timeout, 0.005))
        return result

    def close(self) -> None:
        try:
            self.pygame.display.quit()
            self.pygame.quit()
        except Exception:
            pass


def create_backend(mode: str = "auto") -> Tuple[object, TtyUI]:
    """Create the requested backend. Returns (backend, ui)."""
    mode = mode.lower()
    if mode not in ("auto", "pygame", "terminal"):
        raise BackendError(f"Unknown teleop backend '{mode}' (use auto, pygame or terminal)")
    last_error = ""
    if mode in ("auto", "pygame"):
        try:
            backend = PygameBackend()
            ui = TtyUI(read_write=False)
            return backend, ui
        except BackendError as exc:
            last_error = str(exc)
            if mode == "pygame":
                raise
    ui = TtyUI(read_write=True)
    try:
        backend = TerminalBackend(ui)
        return backend, ui
    except BackendError as exc:
        ui.close()
        raise BackendError(
            f"No usable teleoperation backend. pygame: {last_error or 'not attempted'}; terminal: {exc}"
        ) from exc
