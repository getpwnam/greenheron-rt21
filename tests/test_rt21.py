import errno
import json
import os
import select
import socket
import threading
import time
from contextlib import contextmanager
from pathlib import Path

import pytest

from rt21 import TCP, Client, MotionClient, Options, RT21Error, Serial, parse_status
from rt21.protocol import FrameDecoder, parse_heading, parse_model, read_command, stage_command
from rt21.transport import ByteStream, query

FIXTURE = Path(__file__).parent / "fixtures/azel-2.013-stopped.json"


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
            with pytest.raises(RT21Error, match="unsupported_query"):
                read_command(item["query_ascii"])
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
        b"\x01AzEl 2.013;",
        b"AzEl 2.013;",
        b"2\x01AzEl 2.013;",
        b'1\x01"AzEl 2.013";',
    ):
        with pytest.raises(RT21Error):
            parse_model(frame)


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
        if sample["axis"] == axis and sample["query_ascii"] != "R21;"
    ]
    with endpoint_server(transport, responses) as (endpoint, commands):
        with Client(endpoint) as client:
            assert client.read_model() == "AzEl 2.013"
            assert client.read_heading() == (180 if axis == "azimuth" else 0)
        assert commands == [b"R11;", b"BI1;"]
        with pytest.raises(RT21Error, match="not_connected"):
            client.read_heading()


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
    for command in (";", "ST1;", "R21;", "AM1;", "AP1180.0;", "W00;", "AI1;"):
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
