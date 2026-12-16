"""Read-only terminal console for RT-21 azimuth and elevation channels."""

from __future__ import annotations

import argparse
import curses
import ipaddress
import math
import os
import queue
import re
import socket
import sys
import threading
import time
from collections import deque
from collections.abc import Sequence
from concurrent.futures import Future, ThreadPoolExecutor
from contextlib import ExitStack, closing
from dataclasses import dataclass
from datetime import datetime
from textwrap import wrap
from urllib.parse import urlsplit

from .client import Client
from .protocol import FirmwareProfile, RT21Error, StatusReply, firmware_profile
from .transport import TCP, Serial
from .watchdog import MovementWatchdog, MoveState

_POLL_SECONDS = 1.0
_POLL_RANGE = (0.1, 60.0)
_HELP = (
    "model (R11;)    Read model and firmware",
    "heading (BI1;)  Read controller heading",
    "watch az|el TARGET TIMEOUT TOLERANCE  Observe only (deg, s, deg)",
    "watch az|el off  Cancel a watch, not the movement",
    "connect         Reconnect offline axes after an error",
    "debug [on|off]  Show SEND/RECV bytes as hex",
    "timestamps / ts [on|off]  Show log timestamps",
    "poll [SECONDS]  Show or set the polling interval",
    "clear / cls     Clear the scrollback",
    "help / quit (q) Show commands / exit; Ctrl-D exits",
    "Up/Down recall commands; Ctrl-C exits.",
)
_DEBUG_ON = "Debug on: SEND/RECV bytes are shown as hex."


class _Transcript:
    """Log lines stamped on arrival, so timestamps can be toggled retroactively."""

    def __init__(self, lines: Sequence[str] = (), maxlen: int = 200) -> None:
        self._items: deque[tuple[datetime, str]] = deque(maxlen=maxlen)
        self.extend(lines)

    def append(self, text: str) -> None:
        self._items.append((datetime.now(), text))

    def extend(self, lines: Sequence[str]) -> None:
        for text in lines:
            self.append(text)

    def clear(self) -> None:
        self._items.clear()

    def lines(self, timestamps: bool) -> list[str]:
        if not timestamps:
            return [text for _, text in self._items]
        return [f"{at:%H:%M:%S}.{at.microsecond // 1000:03d} {text}" for at, text in self._items]


def _parse_poll(value: str) -> float:
    try:
        seconds = float(value)
    except ValueError:
        seconds = math.nan
    low, high = _POLL_RANGE
    if not low <= seconds <= high:
        raise ValueError(f"poll interval must be {low:g} to {high:g} seconds")
    return seconds


def _format_trace(axis: str, direction: str, data: bytes) -> str:
    text = "".join(chr(value) if 32 <= value <= 126 else "." for value in data)
    return f"{axis.upper()} {direction} {data.hex(' ')} |{text}|"


def _format_controller_status(
    profile: FirmwareProfile, code: int, *, debug: bool = False, compact: bool = False
) -> str:
    state = profile.status_label(code)
    if compact:
        state = "Error" if state.startswith("Error") else state
        return f"{state} 0x{code:02x}" if debug else state
    status = f"Controller: {state}"
    return f"{status} (0x{code:02x})" if debug else status


def _draw(
    screen: curses.window,
    transcript: Sequence[str],
    entry: str,
    cursor: int,
    status: Sequence[str],
    *,
    debug: bool,
) -> None:
    rows, cols = screen.getmaxyx()
    width = cols - 1
    screen.erase()
    prompt_row = rows - len(status) - 1
    min_rows = len(status) + 4
    if rows < min_rows or cols < 32:
        if width > 0:
            screen.addnstr(0, 0, f"Resize to at least 32 x {min_rows}", width)
        screen.refresh()
        return

    title = "RT-21 READ-ONLY | DEBUG | help" if debug else "RT-21 READ-ONLY CONSOLE  |  help"
    screen.addnstr(0, 0, title, width, curses.A_BOLD)
    lines = [line for message in transcript for line in wrap(message, width)]
    visible = lines[-(prompt_row - 1):]
    for row, line in enumerate(visible, start=prompt_row - len(visible)):
        screen.addstr(row, 0, line)

    prompt = "rt21> "
    available = width - len(prompt)
    offset = max(0, cursor - available)
    screen.addnstr(prompt_row, 0, prompt + entry[offset:], width)
    for row, line in enumerate(status, start=prompt_row + 1):
        screen.addnstr(row, 0, line[:width].ljust(width), width, curses.A_REVERSE)
    screen.move(prompt_row, len(prompt) + cursor - offset)
    screen.refresh()


@dataclass
class _Axis:
    name: str
    client: Client
    model: str | None = None
    heading: float | None = None
    status_code: int | None = None
    position_changed: bool = False
    error: str | None = None
    poll_s: float = _POLL_SECONDS
    sampled_at: float = 0.0
    next_poll: float = 0.0
    action: str | None = None
    pending: str | None = "connect"
    future: Future[str | float | StatusReply] | None = None
    watch: MovementWatchdog | None = None

    def request(self, action: str) -> str | float | StatusReply:
        if action == "connect":
            self.client.connect()
        if action in ("connect", "model"):
            return self.client.read_model()
        if action == "poll" and firmware_profile(self.model) is not FirmwareProfile.UNKNOWN:
            return self.client.read_status()
        return self.client.read_heading()

    def _observe(self, heading: float, now: float, transcript: _Transcript) -> None:
        self.position_changed = self.heading is not None and self.heading != heading
        self.heading, self.sampled_at = heading, now
        if self.watch is None:
            return
        label = self.name.upper()
        previous = self.watch.state
        try:
            state = self.watch.observe(heading, now=now)
        except ValueError as exc:
            transcript.append(f"{label}: Watch canceled: {exc}.")
            self.watch = None
            return
        if state != previous:
            transcript.append(f"{label}: Watch: {state.value} at {heading:.1f} deg.")
        if state is MoveState.ARRIVED:
            self.watch = None

    def advance(
        self, now: float, worker: ThreadPoolExecutor, transcript: _Transcript, ready: bool
    ) -> None:
        label = self.name.upper()
        if self.future is not None and ready:
            try:
                result = self.future.result()
            except (RT21Error, OSError) as exc:
                self.error = str(exc)
                if isinstance(exc, RT21Error) and exc.code == "unsolicited_input":
                    transcript.append(
                        f"{label}: Unexpected data. Polling stopped and connection closed. "
                        "Confirm exclusive access before typing connect."
                    )
                else:
                    transcript.append(f"{label}: Error: {self.error}. Type connect to retry.")
                self.model = self.heading = None
                self.status_code = None
                self.position_changed = False
                if self.watch is not None:
                    transcript.append(f"{label}: Watch canceled: feedback unavailable.")
                    self.watch = None
                if self.pending is not None:
                    transcript.append(f"{label}: Canceled {self.pending}: disconnected.")
                    self.pending = None
            else:
                if isinstance(result, str):
                    if self.model != result:
                        self.status_code = None
                        if self.watch is not None:
                            transcript.append(f"{label}: Watch canceled: model changed.")
                            self.watch = None
                    self.model = result
                    if self.action == "connect":
                        self.error = None
                        transcript.append(f"{label}: Connected: {result}")
                        self.next_poll = now
                    else:
                        transcript.append(f"{label}: Model: {result}")
                else:
                    profile = firmware_profile(self.model)
                    if isinstance(result, StatusReply):
                        if self.status_code != result.raw_status_code:
                            self.status_code = result.raw_status_code
                            transcript.append(
                                f"{label}: {_format_controller_status(profile, result.raw_status_code)}"
                            )
                        heading = result.raw_heading_deg
                    else:
                        heading = result
                    # Modern AzEl's explicit BI1 reply may wrap a signed R21 elevation.
                    if self.action != "heading" or profile is not FirmwareProfile.MODERN_AZEL:
                        self._observe(heading, now, transcript)
                        self.next_poll = now + self.poll_s
                    if self.action == "heading":
                        transcript.append(f"{label}: Heading: {heading:.1f} deg")
            self.future = None

        if self.future is None:
            self.action, self.pending = self.pending, None
            if self.action is None and self.model is not None and now >= self.next_poll:
                self.action = "poll"
            if self.action is not None:
                self.future = worker.submit(self.request, self.action)

    def enqueue(self, command: str, transcript: _Transcript) -> None:
        label = self.name.upper()
        if command == "connect":
            if self.model is not None or self.future is not None:
                transcript.append(f"{label}: Already connected or connecting.")
            else:
                self.pending = command
        elif self.model is None:
            transcript.append(f"{label}: Not connected. Type connect to retry.")
        elif self.pending is not None:
            transcript.append(f"{label}: A command is already queued. Try again after its reply.")
        else:
            self.pending = command

    def status(self, now: float, width: int, *, debug: bool) -> tuple[str, str]:
        if self.future is not None and self.action == "connect":
            link = "Connecting..."
        elif self.model is not None:
            link = "Connected"
        else:
            link = "Offline"
        label = self.name.upper()
        transport = "TCP" if isinstance(self.client.endpoint, TCP) else "Serial"
        profile = firmware_profile(self.model)
        state = (
            "Motor: Unknown" if self.status_code is None
            else _format_controller_status(profile, self.status_code, debug=debug)
        )
        detail = self.model or (self.error if link == "Offline" else None)
        header = " | ".join(part for part in (label, transport, link, detail, state) if part)
        if len(header) > width:
            if self.status_code is not None:
                state = _format_controller_status(profile, self.status_code, debug=debug, compact=True)
            compact_detail = self.model or link
            available = width - len(label) - len(state) - len("  | ")
            if len(compact_detail) > available:
                compact_detail = compact_detail[:max(0, available - 3)] + "..."
            header = f"{label} {compact_detail} | {state}"

        if self.heading is None:
            return header, "Heading: unavailable"
        degrees = f"{self.heading:.1f} deg"
        position = f"Heading: {degrees}"
        if debug:
            position += f" ({now - self.sampled_at:.1f}s ago)"
        if self.watch is not None or self.position_changed:
            note = f" | {self.watch.state.value}" if self.watch else " | Position changing"
            position = (position if len(position + note) <= width else degrees) + note
        return header, position


def _watch_command(command: str, axes: Sequence[_Axis], transcript: _Transcript) -> None:
    parts = command.split()
    if len(parts) not in (3, 5) or (len(parts) == 3 and parts[2] != "off"):
        raise ValueError("use watch az|el TARGET TIMEOUT TOLERANCE or watch az|el off")
    name = parts[1]
    if name not in ("az", "el"):
        raise ValueError("axis must be az or el")
    axis = next((item for item in axes if item.name == name), None)
    label = name.upper()
    if axis is None:
        raise ValueError(f"{label} is not configured")
    if parts[2:] == ["off"]:
        axis.watch = None
        transcript.append(f"{label}: Watch off.")
        return
    if axis.model is None:
        raise ValueError(f"{label} is not connected")
    try:
        target, timeout, tolerance = map(float, parts[2:])
    except ValueError as exc:
        raise ValueError("target, timeout and tolerance must be numbers") from exc
    axis.watch = MovementWatchdog(
        axis=name, target_deg=target, timeout_s=timeout, tolerance_deg=tolerance
    )
    transcript.append(
        f"{label}: Watching for {target:g} deg within {tolerance:g} deg, "
        f"timeout {timeout:g}s. No movement command sent."
    )


def _run(
    screen: curses.window,
    clients: dict[str, Client],
    worker: ThreadPoolExecutor,
    debug: bool = False,
    *,
    timestamps: bool = False,
    poll_s: float = _POLL_SECONDS,
) -> None:
    debugging = threading.Event()
    if debug:
        debugging.set()
    traces: queue.SimpleQueue[tuple[str, str, bytes]] = queue.SimpleQueue()

    def install_trace(name: str, client: Client) -> None:
        def trace(direction: str, data: bytes) -> None:
            if debugging.is_set():
                traces.put((name, direction, data))

        client.trace = trace

    axes = [_Axis(name, client, poll_s=poll_s) for name, client in clients.items()]
    for axis in axes:
        install_trace(axis.name, axis.client)
    transcript = _Transcript(["Type help for read-only commands."])
    if debug:
        transcript.append(_DEBUG_ON)
    history: deque[str] = deque(maxlen=50)
    entry = draft = ""
    cursor = recalled = 0
    screen.timeout(100)

    while True:
        now = time.monotonic()
        completed = [axis.future is not None and axis.future.done() for axis in axes]
        while not traces.empty():
            transcript.append(_format_trace(*traces.get_nowait()))
        status = []
        debug = debugging.is_set()
        width = screen.getmaxyx()[1] - 1
        for axis, ready in zip(axes, completed):
            axis.advance(now, worker, transcript, ready)
            status.extend(axis.status(now, width, debug=debug))
        _draw(screen, transcript.lines(timestamps), entry, cursor, status, debug=debug)

        key = screen.getch()
        if key == 4:
            return
        if key in (10, 13, curses.KEY_ENTER):
            typed = entry.strip()
            entry = draft = ""
            cursor = recalled = 0
            if not typed:
                continue
            transcript.append(f"rt21> {typed}")
            history.append(typed)
            name, space, args = typed.lower().partition(" ")
            command = {
                "r11;": "model", "bi1;": "heading", "cls": "clear", "ts": "timestamps",
            }.get(name, name) + space + args
            if command in ("quit", "q"):
                return
            if command == "help":
                transcript.extend(_HELP)
            elif command == "clear":
                transcript.clear()
            elif name == "watch":
                try:
                    _watch_command(command, axes, transcript)
                except ValueError as exc:
                    transcript.append(f"Error: {exc}.")
            elif command in ("debug", "debug on", "debug off"):
                if command == "debug on" or (command == "debug" and not debugging.is_set()):
                    debugging.set()
                    transcript.append(_DEBUG_ON)
                else:
                    debugging.clear()
                    transcript.append("Debug off.")
            elif command in ("timestamps", "timestamps on", "timestamps off"):
                timestamps = command == "timestamps on" or (
                    command == "timestamps" and not timestamps
                )
                transcript.append(f"Timestamps {'on' if timestamps else 'off'}.")
            elif command == "poll":
                transcript.append(f"Polling every {axes[0].poll_s:g}s.")
            elif command.startswith("poll "):
                try:
                    seconds = _parse_poll(command.removeprefix("poll ").strip())
                except ValueError as exc:
                    transcript.append(f"Error: {exc}.")
                else:
                    for axis in axes:
                        axis.poll_s = seconds
                        axis.next_poll = min(axis.next_poll, now + seconds)
                    transcript.append(f"Polling every {seconds:g}s.")
            elif command in ("connect", "model", "heading"):
                for axis in axes:
                    axis.enqueue(command, transcript)
            else:
                transcript.append("Unsupported command. Type help for read-only commands.")
        elif key in (curses.KEY_UP, curses.KEY_DOWN):
            if recalled == 0:
                draft = entry
            recalled = max(0, min(len(history), recalled + (1 if key == curses.KEY_UP else -1)))
            entry = history[-recalled] if recalled else draft
            cursor = len(entry)
        elif key == curses.KEY_LEFT:
            cursor = max(0, cursor - 1)
        elif key == curses.KEY_RIGHT:
            cursor = min(len(entry), cursor + 1)
        elif key == curses.KEY_HOME:
            cursor = 0
        elif key == curses.KEY_END:
            cursor = len(entry)
        elif key in (curses.KEY_BACKSPACE, 8, 127) and cursor > 0:
            entry = entry[:cursor - 1] + entry[cursor:]
            cursor -= 1
        elif key == curses.KEY_DC:
            entry = entry[:cursor] + entry[cursor + 1:]
        elif 32 <= key <= 126 and len(entry) < 80:
            entry = entry[:cursor] + chr(key) + entry[cursor:]
            cursor += 1


def _parse_endpoint(value: str, baud: int) -> TCP | Serial:
    if re.fullmatch(r"COM[0-9]+", value, re.IGNORECASE):
        raise ValueError("COM ports require native Windows serial, which is not supported")
    if value.startswith("/dev/"):
        return Serial(value, baud)
    if not value.startswith("tcp://") or any(char.isspace() for char in value):
        raise ValueError("expected tcp://SERVER:PORT or a serial device path")

    url = urlsplit(value)
    host, port = url.hostname, url.port
    if (
        not host or port is None or port == 0 or url.username is not None
        or url.path or "?" in value or "#" in value
        or (":" in host and not url.netloc.startswith("["))
        or (url.netloc.startswith("[") and "]:" not in url.netloc)
    ):
        raise ValueError("expected tcp://SERVER:PORT (use brackets for IPv6)")
    try:
        address = str(ipaddress.ip_address(host))
    except ValueError:
        try:
            addresses = socket.getaddrinfo(host, port, type=socket.SOCK_STREAM)
        except socket.gaierror as exc:
            raise ValueError(f"cannot resolve {host}: {exc}") from exc
        address = addresses[0][4][0]
    return TCP(address, port)


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--az", metavar="ENDPOINT", help="azimuth: tcp://SERVER:PORT or /dev/tty*")
    parser.add_argument("--el", metavar="ENDPOINT", help="elevation: tcp://SERVER:PORT or /dev/tty*")
    parser.add_argument(
        "--baud", type=int, choices=(4800, 9600), help="baud rate for serial endpoints (default: 4800)"
    )
    parser.add_argument(
        "--debug", action="store_true", help="show SEND/RECV bytes as hex from startup"
    )
    parser.add_argument(
        "--timestamps", action="store_true", help="show a timestamp on each log line"
    )
    parser.add_argument(
        "--poll",
        metavar="SECONDS",
        default=str(_POLL_SECONDS),
        help=f"polling interval, {_POLL_RANGE[0]:g} to {_POLL_RANGE[1]:g} (default: 1)",
    )
    args = parser.parse_args(argv)
    try:
        poll_s = _parse_poll(args.poll)
    except ValueError as exc:
        parser.error(f"--poll: {exc}")
    endpoints: dict[str, TCP | Serial] = {}
    for axis, value in (("az", args.az), ("el", args.el)):
        if value is not None:
            try:
                endpoints[axis] = _parse_endpoint(value, args.baud or 4800)
            except ValueError as exc:
                parser.error(f"--{axis}: {exc}")
    if not endpoints:
        parser.error("specify at least one of --az and --el")
    if args.baud is not None and not any(isinstance(item, Serial) for item in endpoints.values()):
        parser.error("--baud requires a serial endpoint")
    az, el = endpoints.get("az"), endpoints.get("el")
    if az is not None and el is not None and (
        az == el or (
            isinstance(az, Serial) and isinstance(el, Serial)
            and os.path.realpath(az.device) == os.path.realpath(el.device)
        )
    ):
        parser.error("--az and --el must use distinct endpoints")
    if not sys.stdin.isatty() or not sys.stdout.isatty():
        parser.error("an interactive terminal is required")

    try:
        with ExitStack() as stack:
            clients = {
                axis: stack.enter_context(closing(Client(endpoint)))
                for axis, endpoint in endpoints.items()
            }
            worker = stack.enter_context(ThreadPoolExecutor(max_workers=len(clients)))
            curses.wrapper(
                _run, clients, worker, args.debug, timestamps=args.timestamps, poll_s=poll_s
            )
    except KeyboardInterrupt:
        return 130
    except curses.error as exc:
        print(f"RT-21 terminal error: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
