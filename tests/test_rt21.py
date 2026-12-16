import curses
import errno
import json
import math
import os
import re
import select
import socket
import threading
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from contextlib import closing, contextmanager
from pathlib import Path

import pytest

from rt21 import (
    TCP,
    Client,
    MotionClient,
    MovementWatchdog,
    MoveState,
    Options,
    RT21Error,
    Serial,
    parse_status,
)
from rt21.console import _Axis, _parse_endpoint, _run, _Transcript, _watch_command, main
from rt21.protocol import FrameDecoder, parse_heading, parse_model, read_command, stage_command
from rt21.transport import ByteStream, query

FIXTURE = Path(__file__).parent / "fixtures/azel-2.013-stopped.json"


def test_watchdog_uses_time_since_last_change_and_recovers():
    watch = MovementWatchdog(axis="az", target_deg=0.2, timeout_s=5, tolerance_deg=0.1)
    assert watch.observe(358, now=10) is MoveState.WAITING
    assert watch.observe(359, now=14) is MoveState.APPROACHING
    assert watch.observe(359, now=18.99) is MoveState.WAITING
    assert watch.observe(359, now=19) is MoveState.SUSPECTED_STALL
    assert watch.observe(358, now=20) is MoveState.MOVING_AWAY
    assert watch.observe(0, now=21) is MoveState.APPROACHING
    assert watch.observe(0.3, now=22) is MoveState.ARRIVED
    assert watch.observe(1, now=40) is MoveState.ARRIVED


def test_watchdog_only_wraps_azimuth_and_validates_samples():
    az = MovementWatchdog(axis="az", target_deg=0, timeout_s=1, tolerance_deg=0.1)
    assert az.observe(359.9) is MoveState.ARRIVED
    el = MovementWatchdog(axis="el", target_deg=-5, timeout_s=1, tolerance_deg=0)
    assert el.observe(355, now=1) is MoveState.WAITING
    with pytest.raises(ValueError):
        el.observe(-5, now=0)
    with pytest.raises(ValueError):
        el.observe(math.nan, now=2)
    assert el.observe(355, now=2) is MoveState.SUSPECTED_STALL
    assert el.observe(-5, now=3) is MoveState.ARRIVED


@pytest.mark.parametrize("args", ["-1 5 1", "10 0 1", "10 nan 1", "10 5 -1", "10 5", "10"])
def test_invalid_watch_command_preserves_active_watch(args):
    axis = _Axis("az", Client(TCP("127.0.0.1", 10001)), model="AzEl 2.013")
    transcript = _Transcript()
    _watch_command("watch az 10 5 1", [axis], transcript)
    original = axis.watch
    with pytest.raises(ValueError):
        _watch_command(f"watch az {args}", [axis], transcript)
    assert axis.watch is original
    _watch_command("watch az off", [axis], transcript)
    assert axis.watch is None


def test_console_watch_uses_existing_polls_only_and_cancels_on_disconnect():
    responses = [
        (b"R21;", b"\x010\x01> 1.0;"),
        (b"R21;", b"\x010\x00> 1.0;"),
        (b"R21;", b"\x010\x00> 1.0;"),
        (b"R21;", b"\x010\x01> 2.0;"),
        (b"R21;", b"bad;"),
    ]
    with (
        endpoint_server("tcp", responses) as (endpoint, commands),
        Client(endpoint) as client,
        ThreadPoolExecutor(max_workers=1) as worker,
    ):
        axis = _Axis("el", client, model="AzEl 2.013", pending=None)
        transcript = _Transcript()
        _watch_command("watch el 2 1 0", [axis], transcript)
        for now in range(5):
            axis.advance(now, worker, transcript, False)
            assert axis.future is not None
            if now == 4:
                with pytest.raises(RT21Error):
                    axis.future.result(timeout=3)
            else:
                axis.future.result(timeout=3)
            axis.advance(now, worker, transcript, True)
            if now in (1, 2):
                assert "Suspected stall" in axis.status(now, 31, debug=False)[1]
            if now == 3:
                assert axis.watch is None
                _watch_command("watch el 3 1 0", [axis], transcript)
        assert axis.watch is None
        log = transcript.lines(False)
        assert log.count("EL: Watch: Suspected stall at 1.0 deg.") == 1
        assert "EL: Watch: Within tolerance at 2.0 deg." in log
        assert "EL: Watch canceled: feedback unavailable." in log
        assert commands == [b"R21;"] * 5


def test_observed_fixtures_and_all_fragment_boundaries():
    fixture = json.loads(FIXTURE.read_text())
    for item in fixture["examples"]:
        frame = bytes.fromhex(item["rx_hex"])
        assert frame == item["rx_escaped"].encode("ascii")
        for boundary in range(len(frame) + 1):
            decoder = FrameDecoder()
            assert decoder.feed(frame[:boundary]) + decoder.feed(frame[boundary:]) == (frame,)
        if item["query_ascii"] == "R11;":
            assert parse_model(frame) == item["model_version"]
        elif item["query_ascii"] == "BI1;":
            assert parse_heading(frame) == item["heading_degrees"]
        else:
            reply = parse_status(frame)
            assert reply.raw_frame == frame
            assert (
                reply.raw_heading_deg
                == fixture["operator_confirmed_headings_degrees"][item["axis"]]
            )
            assert reply.raw_status_code == (0 if item["axis"] == "azimuth" else 1)
            with pytest.raises(RT21Error):
                parse_heading(frame)


def test_status_transition_capture_and_fragmentation():
    fixture = Path(__file__).parent / "fixtures/azel-2.013-azimuth-transition.json"
    expected = {
        ("elevation", 37): (0.0, 1),
        ("elevation", 38): (0.0, 0),
        ("azimuth", 65): (184.0, 0),
        ("azimuth", 66): (184.0, 1),
        ("azimuth", 76): (184.2, 1),
        ("azimuth", 85): (186.1, 0),
    }
    for item in json.loads(fixture.read_text())["observations"]:
        frame = bytes.fromhex(item["rx_hex"])
        heading, status = expected[(item["axis"], item["sample"])]
        for boundary in range(len(frame) + 1):
            decoder = FrameDecoder()
            frames = decoder.feed(frame[:boundary]) + decoder.feed(frame[boundary:])
            assert frames == (frame,)
            reply = parse_status(frames[0])
            assert reply.raw_frame == frame
            assert reply.raw_heading_deg == heading
            assert reply.raw_status_code == status


@pytest.mark.parametrize("status", [0, 1, 2, 3, 4, 5, 6, 10, 49, 255])
def test_status_preserves_fault_unknown_and_control_bytes(status):
    frame = b"\x010" + bytes([status]) + b">359.9;"
    reply = parse_status(frame)
    assert reply.raw_frame == frame
    assert reply.raw_heading_deg == 359.9
    assert reply.raw_status_code == status


@pytest.mark.parametrize(
    "frame,code",
    [
        (b"", "invalid_status_reply"),
        (b"\x010", "invalid_status_reply"),
        (b"0\x01>180.0;", "invalid_status_reply"),
        (b"\x011\x01>180.0;", "invalid_status_reply"),
        (b"\x010\x01\x00>180.0;", "invalid_status_reply"),
        (b"\x010;>180.0;", "invalid_status_reply"),
        (b"\x010\x01>180;", "invalid_status_reply"),
        (b"\x010\x01>180.00;", "invalid_status_reply"),
        (b"\x010\x01>  0.0;", "invalid_status_reply"),
        (b"\x010\x01>-1.0;", "invalid_status_reply"),
        (b"\x010\x01>nan;", "invalid_status_reply"),
        (b"\x010\x01>180.0;\r\n", "invalid_status_reply"),
        (b"\x010\x01>180.0;\x010\x00>180.0;", "invalid_status_reply"),
        (b"\x010\x01>360.0;", "heading_out_of_range"),
    ],
)
def test_status_rejects_unqualified_shapes_and_headings(frame, code):
    with pytest.raises(RT21Error) as error:
        parse_status(frame)
    assert error.value.code == code


@pytest.mark.parametrize(
    "frame,value",
    [
        (b"\x01045.5;", 45.5),
        (b" 0.0;", 0),
        (b"180.0;", 180),
        (b"359.9;", 359.9),
        (b" 45.5;", 45.5),
    ],
)
def test_heading_variants(frame, value):
    assert parse_heading(frame) == value


@pytest.mark.parametrize(
    "frame",
    [
        b"180;",
        b"\x01180;",
        b"360.0;",
        b"\x01360.0;",
        b"-01.0;",
        b"  0.0;",
        b"\t0.0;",
        b"180.00;",
        b"180.0;\r",
        b"\x00180.0;",
    ],
)
def test_invalid_headings_are_not_coerced(frame):
    with pytest.raises(RT21Error):
        parse_heading(frame)


def test_model_formats():
    assert parse_model(b"\x01RT-21 Version 3.08;") == "RT-21 Version 3.08"
    assert parse_model(b"1\x01AzEl 2.013;") == "AzEl 2.013"
    for frame in (
        b"1\x01Other 2.013;",
        b"1\x01RT-21 4.13.2.1;",
        b"\x01AzEl 2.013;",
        b"AzEl 2.013;",
        b"2\x01AzEl 2.013;",
        b'1\x01"AzEl 2.013";',
    ):
        with pytest.raises(RT21Error):
            parse_model(frame)


@pytest.mark.parametrize(
    "model,frame",
    [
        ("AzEl/RT-21 1.04", b"\x010\x00>-5.0;"),
        ("AzEl 2.014", b"\x010\x00>-5.0;"),
        ("AzEl 2.013", b"\x010\x00>-99.1;"),
        ("AzEl 2.013", b"\x010\x00>-0.0;"),
        ("AzEl 2.013", b"\x0112\x00>180.0;"),
        ("RT-21 4.13.2", b"\x0165536\x00>180.0;"),
        ("RT-21 4.13.2", b"\x010\x00>-5.0;"),
    ],
)
def test_status_variant_grammar_is_model_specific(model, frame):
    with pytest.raises(RT21Error):
        parse_status(frame, model=model)


def test_standard_status_does_not_consume_a_digit_or_delimiter_as_part_of_prefix():
    for code in (ord("0"), ord(">")):
        frame = b"\x0112" + bytes([code]) + b"> 5.0;"
        reply = parse_status(frame, model="RT-21 4.13.2")
        assert (reply.raw_frame, reply.raw_heading_deg, reply.raw_status_code) == (frame, 5.0, code)


def test_frame_bounds_and_multiple_frames():
    decoder = FrameDecoder(7)
    assert decoder.feed(b"180.0; 0.0;\x01") == (b"180.0;", b" 0.0;")
    assert decoder.buffer == b"\x01"
    with pytest.raises(RT21Error, match="frame_too_large"):
        decoder.feed(b"x" * 7)


@contextmanager
def endpoint_server(transport, responses):
    stop = threading.Event()
    errors = []
    commands = []
    if transport == "tcp":
        listener = socket.socket()
        listener.bind(("127.0.0.1", 0))
        listener.listen()
        listener.settimeout(2)
        endpoint = TCP("127.0.0.1", listener.getsockname()[1])
        master = None
    else:
        import pty

        master, slave = pty.openpty()
        endpoint = Serial(os.ttyname(slave))
        os.close(slave)
        listener = None

    def serve():
        connection = None
        try:
            if listener is not None:
                connection, _ = listener.accept()
                fd = connection.fileno()
            else:
                fd = master
            for expected, response in responses:
                command = b""
                while not command.endswith(b";"):
                    if stop.is_set():
                        return
                    if not select.select([fd], [], [], 0.1)[0]:
                        continue
                    try:
                        chunk = os.read(fd, 1)
                    except OSError as exc:
                        if connection is None and exc.errno == errno.EIO:
                            stop.wait(0.01)
                            continue
                        raise
                    if not chunk:
                        return
                    command += chunk
                commands.append(command)
                assert command == expected
                for byte in response or b"":
                    os.write(fd, bytes([byte]))
        except Exception as exc:
            errors.append(exc)
        finally:
            if connection is not None:
                connection.close()

    thread = threading.Thread(target=serve)
    thread.start()
    try:
        yield endpoint, commands
    finally:
        stop.set()
        thread.join(3)
        if listener is not None:
            listener.close()
        if master is not None:
            os.close(master)
        assert not thread.is_alive()
        assert not errors


@pytest.mark.parametrize("transport", ["tcp", "serial"])
@pytest.mark.parametrize("axis", ["azimuth", "elevation"])
def test_client_observed_replies_over_both_transports(transport, axis):
    samples = json.loads(FIXTURE.read_text())["examples"]
    responses = [
        (sample["query_ascii"].encode("ascii"), bytes.fromhex(sample["rx_hex"]))
        for sample in samples
        if sample["axis"] == axis
    ]
    with endpoint_server(transport, responses) as (endpoint, commands):
        with Client(endpoint) as client:
            assert client.read_model() == "AzEl 2.013"
            assert client.read_heading() == (180 if axis == "azimuth" else 0)
            status = client.read_status()
            assert status.raw_heading_deg == (180 if axis == "azimuth" else 0)
            assert status.raw_status_code == (0 if axis == "azimuth" else 1)
        assert commands == [b"R11;", b"BI1;", b"R21;"]
        with pytest.raises(RT21Error, match="not_connected"):
            client.read_heading()


@pytest.mark.parametrize("transport", ["tcp", "serial"])
def test_console_polls_displays_history_and_disables_queries_on_failure(transport):
    class ScriptedTerminal:
        def __init__(self):
            self.lines = {}
            self.keys = deque()
            self.deadline = time.monotonic() + 5
            self.steps = deque([
                (17, "Heading: 181.0 deg", "debug\nAM1;\n"),
                (None, "Unsupported command.", "debug off\n"),
                (None, "Debug off.", "debug on\nr11;\n"),
                (None, "AZ: Model: AzEl 2.013", [curses.KEY_UP]),
                (15, "rt21> r11;", "\b\b\b\bBI1;\n"),
                (17, "Heading: unavailable", "heading\n"),
                (None, "AZ: Not connected.", "q\n"),
            ])

        def timeout(self, milliseconds):
            self.wait_s = milliseconds / 1000

        def getmaxyx(self):
            return 18, 80

        def erase(self):
            self.lines.clear()

        def addstr(self, row, column, text):
            self.lines[row] = text

        def addnstr(self, row, column, text, count, attribute=0):
            self.addstr(row, column, text[:count])

        def move(self, row, column):
            pass

        def refresh(self):
            pass

        def getch(self):
            assert time.monotonic() < self.deadline, list(self.lines.values())
            if self.steps and not self.keys:
                row, text, keys = self.steps[0]
                lines = [self.lines.get(row, "")] if row is not None else [
                    self.lines.get(index, "") for index in range(1, 15)
                ]
                if any(line.startswith(text) for line in lines):
                    if text in ("Heading: 181.0 deg", "Debug off."):
                        assert self.lines[16].rstrip().endswith("Controller: Busy")
                        assert self.lines[17].rstrip() == "Heading: 181.0 deg | Position changing"
                    if text == "Unsupported command.":
                        assert self.lines[16].rstrip().endswith("Controller: Busy (0x01)")
                        assert re.fullmatch(
                            r"Heading: 181\.0 deg \(\d+\.\ds ago\) \| Position changing",
                            self.lines[17].rstrip(),
                        )
                    if text == "Heading: unavailable":
                        assert "Offline | RT-21 unsolicited_input | Motor: Unknown" in self.lines[16]
                        assert "DEBUG" in self.lines[0]
                        visible_transcript = " ".join(
                            " ".join(self.lines.get(index, "") for index in range(1, 15)).split()
                        )
                        assert "AZ SEND 42 49 31 3b |BI1;|" in visible_transcript
                        noise = re.search(r"AZ RECV (?:[0-9a-f]{2} )*6e", visible_transcript)
                        assert noise is not None
                        assert noise.start() < visible_transcript.index("Unexpected data.")
                        assert (
                            "Confirm exclusive access before typing connect."
                            in visible_transcript
                        )
                    self.steps.popleft()
                    self.keys.extend(map(ord, keys) if isinstance(keys, str) else keys)
            if self.keys:
                return self.keys.popleft()
            time.sleep(self.wait_s)
            return -1

    responses = [
        (b"R11;", b"1\x01AzEl 2.013;"),
        (b"R21;", b"\x010\x00>180.0;"),
        (b"R21;", b"\x010\x01>181.0;"),
        (b"R11;", b"1\x01AzEl 2.013;"),
        (b"BI1;", b"180.0;noise;"),
    ]
    terminal = ScriptedTerminal()
    with endpoint_server(transport, responses) as (endpoint, commands):
        client = Client(endpoint)
        try:
            with ThreadPoolExecutor(max_workers=1) as worker:
                _run(terminal, {"az": client}, worker)
        finally:
            client.close()
        assert commands == [command for command, _ in responses]
    assert not terminal.steps


@pytest.mark.parametrize(
    "model,command,frame,heading,label",
    [
        ("AzEl/RT-21 1.03", b"R21;", b"\x010\x01>355.0;", 355.0, "Controller: Busy"),
        ("AzEl/RT-21 1.04", b"R21;", b"\x010\x04>355.0;", 355.0, "Controller: Unknown"),
        (
            "AzEl 2.013", b"R21;", b"\x010\x09>-5.0;", -5.0,
            "Controller: Busy (auto-calibration)",
        ),
        (
            "RT-21 4.13.2", b"R21;", b"\x0112\x04>355.0;", 355.0,
            "Controller: Error: Pot out of range",
        ),
        ("RT-21 4.13.3", b"BI1;", b"355.0;", 355.0, "Motor: Unknown"),
    ],
)
def test_console_uses_firmware_profile(model, command, frame, heading, label):
    responses = [(b"R11;", f"1\x01{model};".encode()), (command, frame)]
    if heading < 0:
        responses.append((b"BI1;", b"355.0;"))
    with (
        endpoint_server("tcp", responses) as (endpoint, commands),
        closing(Client(endpoint)) as client,
        ThreadPoolExecutor(max_workers=1) as worker,
    ):
        axis = _Axis("el", client)
        transcript = _Transcript()
        axis.advance(0.0, worker, transcript, False)
        assert axis.future is not None
        axis.future.result(timeout=3)
        axis.advance(0.0, worker, transcript, True)
        assert axis.future is not None
        axis.future.result(timeout=3)
        axis.advance(0.0, worker, transcript, True)
        if heading < 0:
            axis.enqueue("heading", transcript)
            axis.advance(0.1, worker, transcript, False)
            assert axis.future is not None
            axis.future.result(timeout=3)
            axis.advance(0.1, worker, transcript, True)
            assert "EL: Heading: 355.0 deg" in transcript.lines(False)
        header, reading = axis.status(0.1, 100, debug=False)
        assert model in header and header.endswith(label)
        assert reading == f"Heading: {heading:.1f} deg"
        assert commands == [request for request, _ in responses]


@pytest.mark.parametrize("keys", [[ord("q"), 10], [4]])
def test_console_quit_shortcuts(monkeypatch, keys):
    class Terminal:
        def getmaxyx(self):
            return 18, 80

        def timeout(self, milliseconds):
            pass

        def getch(self):
            return keys.pop(0)

    class StubClient:
        endpoint = TCP("127.0.0.1", 10001)
        trace = None

        def connect(self):
            pass

        def read_model(self):
            return "AzEl 2.013"

    monkeypatch.setattr("rt21.console._draw", lambda *args, **kwargs: None)
    with ThreadPoolExecutor(max_workers=1) as worker:
        _run(Terminal(), {"az": StubClient()}, worker)
    assert not keys


def test_console_timestamps_and_poll_interval(monkeypatch):
    class Terminal:
        def getmaxyx(self):
            return 18, 80

        def timeout(self, milliseconds):
            self.wait_s = milliseconds / 1000

        def getch(self):
            if keys:
                return keys.popleft()
            time.sleep(self.wait_s)
            return -1

    class StubClient:
        endpoint = TCP("127.0.0.1", 10001)
        trace = None

        def connect(self):
            pass

        def read_model(self):
            return "AzEl 2.013"

        def read_status(self):
            polls.append(time.monotonic())
            return parse_status(b"\x010\x00>180.0;")

    keys = deque(map(ord, "poll 0\npoll x\npoll\nts\npoll 0.1\n"))
    polls = []
    deadline = time.monotonic() + 5
    seen = []
    stamp = r"\d{2}:\d{2}:\d{2}\.\d{3} "
    stamped = False

    def draw(screen, transcript, entry, cursor, status, *, debug):
        nonlocal stamped
        assert time.monotonic() < deadline, transcript
        seen[:] = transcript
        if transcript[-1].endswith(" Timestamps on."):
            stamped = all(re.match(stamp, line) for line in transcript)
        if len(polls) >= 4 and not keys:
            keys.extend(map(ord, "ts off\nq\n"))

    monkeypatch.setattr("rt21.console._draw", draw)
    with ThreadPoolExecutor(max_workers=1) as worker:
        _run(Terminal(), {"az": StubClient()}, worker, poll_s=30)
    assert stamped
    assert "Error: poll interval must be 0.1 to 60 seconds." in seen
    assert seen.count("Error: poll interval must be 0.1 to 60 seconds.") == 2
    assert "Polling every 30s." in seen
    assert "Timestamps on." in seen and "Timestamps off." in seen
    assert "Polling every 0.1s." in seen
    assert not any(re.match(stamp, line) for line in seen)
    gaps = [later - earlier for earlier, later in zip(polls[1:], polls[2:])]
    assert gaps and all(0.09 <= gap < 1 for gap in gaps)


@pytest.mark.parametrize("command", ["clear", "cls"])
def test_console_clears_scrollback_without_clearing_command_history(monkeypatch, command):
    class Terminal:
        def getmaxyx(self):
            return 18, 80

        def timeout(self, milliseconds):
            pass

        def getch(self):
            return next(keys)

    keys = iter([*map(ord, f"help\n{command}\n"), curses.KEY_UP, curses.KEY_UP, 4])
    frames = []

    def draw(screen, transcript, entry, cursor, status, *, debug):
        frames.append((entry, transcript))

    monkeypatch.setattr("rt21.console._draw", draw)
    with ThreadPoolExecutor(max_workers=1) as worker:
        _run(Terminal(), {}, worker)
    assert "rt21> help" in frames[-4][1]
    assert frames[-3:] == [("", []), (command, []), ("help", [])]


def test_console_endpoint_formats(monkeypatch):
    def resolve(host, port, *, type):
        assert (host, port, type) == ("rotator.example", 10002, socket.SOCK_STREAM)
        return [(socket.AF_INET, type, 0, "", ("192.0.2.11", port))]

    monkeypatch.setattr(socket, "getaddrinfo", resolve)
    assert _parse_endpoint("tcp://rotator.example:10002", 4800) == TCP("192.0.2.11", 10002)
    assert _parse_endpoint("tcp://[2001:db8::1]:10001", 4800) == TCP("2001:db8::1", 10001)
    assert _parse_endpoint("/dev/ttyUSB0", 9600) == Serial("/dev/ttyUSB0", 9600)
    with pytest.raises(ValueError, match="native Windows serial"):
        _parse_endpoint("COM3", 4800)
    with pytest.raises(ValueError, match="expected tcp:"):
        _parse_endpoint("tcp://192.0.2.10:10001/path", 4800)


@pytest.mark.parametrize(
    ("args", "message"),
    [
        ([], "specify at least one"),
        (["--az", "tcp://127.0.0.1:10001", "--el", "tcp://127.0.0.1:10001"], "distinct endpoints"),
        (["--az", "tcp://127.0.0.1:10001", "--poll", "0.05"], "--poll: poll interval"),
    ],
)
def test_console_rejects_missing_or_shared_endpoint(args, message, capsys):
    with pytest.raises(SystemExit) as exc:
        main(args)
    assert exc.value.code == 2
    assert message in capsys.readouterr().err


def test_console_keeps_polling_and_logs_elevation_status_after_azimuth_failure(monkeypatch):
    class Terminal:
        def getmaxyx(self):
            return 8, 32

        def timeout(self, milliseconds):
            self.wait_s = milliseconds / 1000

        def getch(self):
            if keys:
                return keys.popleft()
            time.sleep(self.wait_s)
            return -1

    keys = deque()
    saw_position_change = False
    saw_pulse = False
    deadline = time.monotonic() + 5

    def draw(screen, transcript, entry, cursor, status, *, debug):
        nonlocal saw_position_change, saw_pulse
        assert time.monotonic() < deadline, status
        assert len(status) == 4
        assert all(len(line) <= 31 for line in status)
        if status[3].startswith("Heading: 41.0 deg"):
            assert "Position changing" not in status[3]
            if status[2] == "EL AzEl 2.013 | Busy":
                saw_pulse = True
        if status[3] == "42.0 deg | Position changing":
            assert status[2] == "EL AzEl 2.013 | Unknown"
            saw_position_change = True
        if (
            not keys and not entry and status[0] == "AZ Offline | Motor: Unknown"
            and status[1] == "Heading: unavailable"
            and status[2] == "EL AzEl 2.013 | Normal"
            and status[3].startswith("Heading: 42.0 deg")
        ):
            assert "EL: Controller: Busy" in transcript
            assert "EL: Controller: Unknown" in transcript
            assert list(transcript).count("EL: Controller: Normal") == 2
            keys.extend(map(ord, "quit\n"))

    monkeypatch.setattr("rt21.console._draw", draw)
    az_replies = [(b"R11;", b"\x01RT-21 Version 3.05;"), (b"BI1;", b"bad;")]
    el_replies = [
        (b"R11;", b"1\x01AzEl 2.013;"),
        (b"R21;", b"\x010\x00>41.0;"),
        (b"R21;", b"\x010\x01>41.0;"),
        (b"R21;", b"\x010\x06>42.0;"),
        (b"R21;", b"\x010\x00>42.0;"),
    ]
    with (
        endpoint_server("tcp", az_replies) as (az, az_commands),
        endpoint_server("serial", el_replies) as (el, el_commands),
        closing(Client(az)) as az_client, closing(Client(el)) as el_client,
        ThreadPoolExecutor(max_workers=2) as worker,
    ):
        _run(Terminal(), {"az": az_client, "el": el_client}, worker)
        assert az_commands == [b"R11;", b"BI1;"]
        assert el_commands == [b"R11;", b"R21;", b"R21;", b"R21;", b"R21;"]
        assert saw_position_change
        assert saw_pulse


@pytest.mark.parametrize("trailing", [b"", b"\x01", b"045.5;"])
def test_short_read_at_terminator_rejects_trailing_data_but_not_eof(monkeypatch, trailing):
    local, peer = socket.socketpair()
    local.setblocking(False)
    heading = b"180.0;"

    class RespondingStream(ByteStream):
        def write(self, data, deadline):
            super().write(data, deadline)
            assert peer.recv(4) == b"BI1;"
            peer.sendall(heading + trailing)
            peer.shutdown(socket.SHUT_WR)

    stream = RespondingStream(local.fileno(), local)
    read = os.read
    monkeypatch.setattr(
        "rt21.transport.os.read", lambda fd, size: read(fd, min(size, len(heading)))
    )
    try:
        if trailing:
            with pytest.raises(RT21Error, match="unsolicited_input"):
                query(stream, "BI1;", Options())
        else:
            assert query(stream, "BI1;", Options()) == heading
    finally:
        stream.close()
        peer.close()


def test_failure_closes_channel_and_never_automatically_reconnects():
    with endpoint_server("tcp", [(b"BI1;", b"180;")]) as (endpoint, commands):
        with Client(endpoint) as client:
            with pytest.raises(RT21Error, match="invalid_heading_reply"):
                client.read_heading()
            with pytest.raises(RT21Error, match="not_connected"):
                client.read_heading()
        assert commands == [b"BI1;"]


def test_explicit_reconnect_opens_without_replaying(monkeypatch):
    opened = []

    class Stream:
        def close(self):
            pass

    def open_endpoint(self, timeout):
        opened.append(timeout)
        return Stream()

    monkeypatch.setattr(TCP, "open", open_endpoint)
    client = Client(TCP("127.0.0.1", 10001))
    assert not opened
    client.connect()
    with pytest.raises(RT21Error, match="already_connected"):
        client.connect()
    client.close()
    client.connect()
    client.close()
    assert opened == [2.0, 2.0]


def test_deadlines_cover_whole_reply_and_partial_writes(monkeypatch):
    local, peer = socket.socketpair()
    stream = ByteStream(local.fileno(), local)
    clock = [0.0]
    reads = []

    def read(fd, size):
        clock[0] += 0.6
        reads.append(fd)
        return b"x"

    monkeypatch.setattr("rt21.transport.time.monotonic", lambda: clock[0])
    monkeypatch.setattr(
        "rt21.transport.select.select",
        lambda r, w, e, timeout: ([] if timeout == 0 else r, w, []),
    )
    monkeypatch.setattr("rt21.transport.os.read", read)
    try:
        with pytest.raises(RT21Error, match="read_timeout"):
            query(stream, "BI1;", Options(read_timeout_s=1))
        assert len(reads) == 2
        assert peer.recv(4) == b"BI1;"
        clock[0] = 0.0

        def write(fd, data):
            clock[0] += 0.6
            return 1

        monkeypatch.setattr("rt21.transport.os.write", write)
        with pytest.raises(RT21Error, match="write_timeout"):
            stream.write(b"BI1;", 1)
    finally:
        stream.close()
        peer.close()


def test_timeout_and_eof():
    local, peer = socket.socketpair()
    stream = ByteStream(local.fileno(), local)
    try:
        with pytest.raises(RT21Error, match="read_timeout"):
            stream.read(1, time.monotonic() + 0.01)
        peer.close()
        with pytest.raises(RT21Error, match="eof"):
            stream.read(1, time.monotonic() + 1)
    finally:
        stream.close()
        peer.close()


def test_transaction_lock_is_bounded_and_commands_are_read_only():
    client = Client(TCP("127.0.0.1", 10001), options=Options(read_timeout_s=0.01))
    client._lock.acquire()
    try:
        with pytest.raises(RT21Error, match="transaction_busy"):
            client.read_heading()
    finally:
        client._lock.release()
    for command in (";", "ST1;", "AM1;", "AP1180.0;", "W00;", "AI1;"):
        with pytest.raises(RT21Error, match="unsupported_query"):
            read_command(command)


@pytest.mark.parametrize("transport", ["tcp", "serial"])
def test_opt_in_motion_commands_share_one_channel_with_status_reads(transport):
    responses = [
        (b"R11;", b"1\x01AzEl 2.013;"),
        (b"AP1180.0;", None),
        (b"AM1;", None),
        (b"R21;", b"\x010\x01>180.0;"),
        (b"ST1;", None),
        (b"R21;", b"\x010\x00>180.0;"),
    ]
    with endpoint_server(transport, responses) as (endpoint, commands):
        with MotionClient(endpoint) as client:
            assert client.read_model() == "AzEl 2.013"
            client.stage_heading(180)
            client.start()
            assert client.read_status().raw_status_code == 1
            client.stop()
            assert client.read_status().raw_status_code == 0
        assert commands == [command for command, _ in responses]


@pytest.mark.parametrize(
    "heading,command",
    [(0, b"AP1000.0;"), (-0.0, b"AP1000.0;"), (0.1, b"AP1000.1;"), (359.9, b"AP1359.9;")],
)
def test_stage_encoding_includes_padding_and_never_immediate_cr(heading, command):
    assert stage_command(heading) == command


@pytest.mark.parametrize(
    "heading", [True, float("nan"), float("inf"), -0.1, 360, 180.05, "180", 10**1000]
)
def test_motion_target_validation_precedes_transport(heading):
    client = MotionClient(TCP("127.0.0.1", 10001))
    with pytest.raises(RT21Error, match="invalid_target"):
        client.stage_heading(heading)


def test_motion_write_failure_closes_without_reconnect_or_replay(monkeypatch):
    commands, opened = [], []

    class FailingStream:
        def pending(self):
            return False

        def write(self, data, deadline):
            commands.append(data)
            raise RT21Error("write_timeout")

        def close(self):
            pass

    def open_endpoint(endpoint, timeout):
        opened.append(endpoint)
        return FailingStream()

    monkeypatch.setattr(TCP, "open", open_endpoint)
    client = MotionClient(TCP("127.0.0.1", 10001))
    client.connect()
    with pytest.raises(RT21Error, match="write_timeout"):
        client.start()
    for command in (client.start, client.stop, client.read_status):
        with pytest.raises(RT21Error, match="not_connected"):
            command()
    assert commands == [b"AM1;"]
    assert len(opened) == 1


def test_motion_guard_rechecks_after_transaction_lock_wait():
    client = MotionClient(TCP("127.0.0.1", 10001), options=Options(read_timeout_s=1))
    local, peer = socket.socketpair()
    client._stream = ByteStream(local.fileno(), local)
    entered, errors = threading.Event(), []
    canceled = False

    def guard():
        if canceled:
            raise RT21Error("canceled")

    acquire = client._acquire

    def waiting():
        entered.set()
        acquire()

    client._acquire = waiting

    def start():
        try:
            client.start(before_write=guard)
        except RT21Error as exc:
            errors.append(exc.code)

    client._lock.acquire()
    thread = threading.Thread(target=start)
    thread.start()
    try:
        assert entered.wait(1)
        canceled = True
    finally:
        client._lock.release()
        thread.join(2)
    try:
        assert not thread.is_alive()
        assert errors == ["canceled"]
        assert peer.recv(1) == b""
        assert client._stream is None
    finally:
        client.close()
        peer.close()


def test_write_guard_rechecks_after_writable_wait_before_partial_write(monkeypatch):
    local, peer = socket.socketpair()
    stream = ByteStream(local.fileno(), local)
    writes, checks = [], []
    canceled = False

    def wait(**kwargs):
        nonlocal canceled
        canceled = bool(writes)

    def guard():
        checks.append(canceled)
        if canceled:
            raise RT21Error("canceled")

    monkeypatch.setattr(stream, "_wait", wait)
    monkeypatch.setattr("rt21.transport.os.write", lambda fd, data: writes.append(data) or 1)
    try:
        with pytest.raises(RT21Error, match="canceled"):
            stream.write(b"AM1;", time.monotonic() + 1, before_write=guard)
        assert writes == [b"AM1;"]
        assert checks == [False, True]
    finally:
        stream.close()
        peer.close()


@pytest.mark.parametrize(
    "kwargs",
    [
        {"read_timeout_s": float("nan")},
        {"connect_timeout_s": float("inf")},
        {"read_timeout_s": True},
        {"write_timeout_s": 0},
        {"max_frame_bytes": 1025},
    ],
)
def test_invalid_options(kwargs):
    with pytest.raises(ValueError):
        Options(**kwargs)


def test_invalid_endpoints():
    for construct in (
        lambda: TCP("localhost", 10001),
        lambda: TCP("127.0.0.1", 0),
        lambda: Serial("/dev/ttyUSB0", 19200),
        lambda: Serial("ttyUSB0"),
    ):
        with pytest.raises(ValueError):
            construct()
