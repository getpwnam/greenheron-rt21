"""Explicit connection lifetime and serialized read-only controller queries."""

from __future__ import annotations

import threading
import time
from collections.abc import Callable
from typing import TypeVar

from .protocol import (
    RT21Error,
    StatusReply,
    parse_heading,
    parse_model,
    parse_status,
    stage_command,
)
from .transport import TCP, ByteStream, Options, Serial, Trace, query

T = TypeVar("T")


class Client:
    """One physical channel. Construction performs no I/O."""

    def __init__(
        self,
        endpoint: TCP | Serial,
        *,
        options: Options | None = None,
        trace: Trace | None = None,
    ) -> None:
        self.endpoint = endpoint
        self.options = Options() if options is None else options
        self.trace = trace
        self._stream: ByteStream | None = None
        self._model: str | None = None
        self._lock = threading.Lock()

    def _acquire(self) -> None:
        if not self._lock.acquire(timeout=self.options.read_timeout_s):
            raise RT21Error("transaction_busy")

    def connect(self) -> None:
        """Explicitly open or reopen a channel, without sending any command."""
        self._acquire()
        try:
            if self._stream is not None:
                raise RT21Error("already_connected")
            try:
                self._stream = self.endpoint.open(self.options.connect_timeout_s)
            except TimeoutError as exc:
                raise RT21Error("connect_timeout") from exc
            except OSError as exc:
                raise RT21Error("transport_error") from exc
            self._stream.trace = self.trace
        finally:
            self._lock.release()

    def _close(self) -> None:
        stream, self._stream = self._stream, None
        self._model = None
        if stream is not None:
            stream.close()

    def close(self) -> None:
        self._acquire()
        try:
            self._close()
        finally:
            self._lock.release()

    def _read(self, command: str, parser: Callable[[bytes], T]) -> T:
        return self._transaction(lambda stream: parser(query(stream, command, self.options)))

    def _transaction(self, callback: Callable[[ByteStream], T]) -> T:
        self._acquire()
        try:
            if self._stream is None:
                raise RT21Error("not_connected")
            try:
                return callback(self._stream)
            except BaseException:
                self._close()
                raise
        finally:
            self._lock.release()

    def read_model(self) -> str:
        """Read the identity and select the status reply format for this connection."""
        def remember_model(frame: bytes) -> str:
            self._model = parse_model(frame)
            return self._model

        return self._read("R11;", remember_model)

    def read_heading(self) -> float:
        return self._read("BI1;", parse_heading)

    def read_status(self) -> StatusReply:
        """Read heading and raw status; call read_model first for variant-specific framing."""
        return self._read("R21;", lambda frame: parse_status(frame, model=self._model))

    def __enter__(self) -> Client:
        self.connect()
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()


class MotionClient(Client):
    """Explicit opt-in command transport; writes are not device acknowledgements."""

    def __enter__(self) -> MotionClient:
        super().__enter__()
        return self

    def _write(self, data: bytes, *, before_write: Callable[[], None] | None = None) -> None:
        def send(stream: ByteStream) -> None:
            if stream.pending():
                raise RT21Error("unsolicited_input")
            deadline = time.monotonic() + self.options.write_timeout_s
            if before_write is None:
                stream.write(data, deadline)
            else:
                before_write()
                stream.write(data, deadline, before_write=before_write)

        self._transaction(send)

    def stage_heading(
        self, heading_deg: float, *, before_write: Callable[[], None] | None = None
    ) -> None:
        """Stage once, without starting. Mechanical limits are the caller's responsibility."""
        self._write(stage_command(heading_deg), before_write=before_write)

    def start(self, *, before_write: Callable[[], None] | None = None) -> None:
        """Start the staged target once. Never use as a heartbeat."""
        self._write(b"AM1;", before_write=before_write)

    def stop(self) -> None:
        """Request short-ramp stopping once, not proof of physical stopping."""
        self._write(b"ST1;")
