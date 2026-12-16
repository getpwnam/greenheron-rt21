"""Small POSIX byte stream, shared by serial and transparent TCP."""

from __future__ import annotations

import ipaddress
import math
import os
import select
import socket
import time
from collections.abc import Callable
from dataclasses import dataclass

from .protocol import FrameDecoder, RT21Error, read_command

Trace = Callable[[str, bytes], None]


@dataclass(frozen=True)
class Options:
    connect_timeout_s: float = 2.0
    write_timeout_s: float = 1.0
    read_timeout_s: float = 2.0
    max_frame_bytes: int = 128

    def __post_init__(self) -> None:
        for value in (self.connect_timeout_s, self.write_timeout_s, self.read_timeout_s):
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or not 0 < value <= 30
            ):
                raise ValueError("timeouts must be finite numbers greater than 0 and at most 30")
        if type(self.max_frame_bytes) is not int or not 32 <= self.max_frame_bytes <= 1024:
            raise ValueError("max_frame_bytes must be an integer from 32 through 1024")


class ByteStream:
    def __init__(self, fd: int, connection: socket.socket | None = None) -> None:
        self.fd = fd
        self.connection = connection
        self.trace: Trace | None = None

    def close(self) -> None:
        if self.connection is not None:
            self.connection.close()
        else:
            import fcntl
            import termios

            try:
                fcntl.ioctl(self.fd, termios.TIOCNXCL)
            finally:
                os.close(self.fd)

    def _wait(self, *, write: bool, deadline: float) -> None:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise RT21Error("write_timeout" if write else "read_timeout")
        readable, writable, _ = select.select(
            [] if write else [self.fd], [self.fd] if write else [], [], remaining
        )
        if not (writable if write else readable):
            raise RT21Error("write_timeout" if write else "read_timeout")

    def pending(self) -> bool:
        return bool(select.select([self.fd], [], [], 0)[0])

    def write(
        self, data: bytes, deadline: float, *, before_write: Callable[[], None] | None = None
    ) -> None:
        offset = 0
        try:
            while offset < len(data):
                self._wait(write=True, deadline=deadline)
                if before_write is not None:
                    before_write()
                    if time.monotonic() >= deadline:
                        raise RT21Error("write_timeout")
                try:
                    count = os.write(self.fd, data[offset:])
                except BlockingIOError:
                    continue
                if count == 0:
                    raise RT21Error("eof")
                offset += count
        finally:
            if self.trace is not None and offset:
                self.trace("SEND", bytes(data[:offset]))

    def read(self, size: int, deadline: float) -> bytes:
        while True:
            self._wait(write=False, deadline=deadline)
            try:
                data = os.read(self.fd, size)
            except BlockingIOError:
                continue
            if not data:
                raise RT21Error("eof")
            return data


@dataclass(frozen=True)
class TCP:
    host: str
    port: int

    def __post_init__(self) -> None:
        ipaddress.ip_address(self.host)
        if type(self.port) is not int or not 1 <= self.port <= 65535:
            raise ValueError("port must be an integer from 1 through 65535")

    def open(self, timeout: float) -> ByteStream:
        address = ipaddress.ip_address(self.host)
        connection = socket.socket(socket.AF_INET6 if address.version == 6 else socket.AF_INET)
        try:
            connection.settimeout(timeout)
            connection.connect((str(address), self.port))
            connection.setblocking(False)
        except BaseException:
            connection.close()
            raise
        return ByteStream(connection.fileno(), connection)


@dataclass(frozen=True)
class Serial:
    device: str
    baud: int = 4800

    def __post_init__(self) -> None:
        if not isinstance(self.device, str) or not self.device.startswith("/dev/"):
            raise ValueError("device must be an absolute /dev/ path")
        if len(self.device) <= 5 or any(character.isspace() for character in self.device):
            raise ValueError("device must name a non-whitespace /dev/ path")
        if type(self.baud) is not int or self.baud not in (4800, 9600):
            raise ValueError("baud must be 4800 or 9600")

    def open(self, timeout: float) -> ByteStream:
        import fcntl
        import termios

        started = time.monotonic()
        fd = os.open(self.device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        exclusive = False
        try:
            fcntl.ioctl(fd, termios.TIOCEXCL)
            exclusive = True
            attributes = termios.tcgetattr(fd)
            attributes[0] = 0
            attributes[1] = 0
            attributes[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attributes[3] = 0
            baud = termios.B9600 if self.baud == 9600 else termios.B4800
            attributes[4] = baud
            attributes[5] = baud
            attributes[6][termios.VMIN] = 1
            attributes[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, attributes)
            if time.monotonic() - started >= timeout:
                raise RT21Error("connect_timeout")
        except BaseException:
            try:
                if exclusive:
                    fcntl.ioctl(fd, termios.TIOCNXCL)
            finally:
                os.close(fd)
            raise
        return ByteStream(fd)


def query(stream: ByteStream, command: str, options: Options) -> bytes:
    return _query(stream, read_command(command), options)


def _query(stream: ByteStream, data: bytes, options: Options) -> bytes:
    received = bytearray()

    def read(deadline: float) -> bytes:
        chunk = stream.read(options.max_frame_bytes + 1, deadline)
        received.extend(chunk)
        return chunk

    try:
        if stream.pending():
            read(time.monotonic() + options.read_timeout_s)
            raise RT21Error("unsolicited_input")
        stream.write(data, time.monotonic() + options.write_timeout_s)
        deadline = time.monotonic() + options.read_timeout_s
        decoder = FrameDecoder(options.max_frame_bytes)
        while True:
            frames = decoder.feed(read(deadline))
            if frames:
                if len(frames) != 1 or decoder.buffer:
                    raise RT21Error("unsolicited_input")
                if stream.pending():
                    try:
                        read(deadline)
                    except RT21Error as exc:
                        if exc.code != "eof":
                            raise
                    else:
                        raise RT21Error("unsolicited_input")
                return frames[0]
    finally:
        if stream.trace is not None and received:
            stream.trace("RECV", bytes(received))
