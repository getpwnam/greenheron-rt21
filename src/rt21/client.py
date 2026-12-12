"""Explicit connection lifetime and serialized read-only controller queries."""

from __future__ import annotations

import threading
from collections.abc import Callable
from typing import TypeVar

from .protocol import RT21Error, parse_heading, parse_model
from .transport import TCP, ByteStream, Options, Serial, query

T = TypeVar("T")


class Client:
    """One physical channel. Construction performs no I/O."""

    def __init__(self, endpoint: TCP | Serial, *, options: Options | None = None) -> None:
        self.endpoint = endpoint
        self.options = Options() if options is None else options
        self._stream: ByteStream | None = None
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
        finally:
            self._lock.release()

    def _close(self) -> None:
        stream, self._stream = self._stream, None
        if stream is not None:
            stream.close()

    def close(self) -> None:
        self._acquire()
        try:
            self._close()
        finally:
            self._lock.release()

    def _read(self, command: str, parser: Callable[[bytes], T]) -> T:
        self._acquire()
        try:
            if self._stream is None:
                raise RT21Error("not_connected")
            try:
                return parser(query(self._stream, command, self.options))
            except BaseException:
                self._close()
                raise
        finally:
            self._lock.release()

    def read_model(self) -> str:
        return self._read("R11;", parse_model)

    def read_heading(self) -> float:
        return self._read("BI1;", parse_heading)

    def __enter__(self) -> Client:
        self.connect()
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()
