"""Strict, binary-safe RT-21 read-only framing and parsing."""

from __future__ import annotations

import re


class RT21Error(Exception):
    """Classified error; excludes endpoint addresses and raw response data."""

    def __init__(self, code: str) -> None:
        self.code = code
        super().__init__(f"RT-21 {code}")


class FrameDecoder:
    def __init__(self, maximum: int = 128) -> None:
        if type(maximum) is not int or not 1 <= maximum <= 1024:
            raise ValueError("maximum must be an integer from 1 through 1024")
        self.maximum = maximum
        self.buffer = bytearray()

    def feed(self, data: bytes) -> tuple[bytes, ...]:
        frames = []
        for value in data:
            self.buffer.append(value)
            if len(self.buffer) > self.maximum:
                raise RT21Error("frame_too_large")
            if value == 0x3B:
                frames.append(bytes(self.buffer))
                self.buffer.clear()
        return tuple(frames)


def read_command(query: str) -> bytes:
    if query not in {"R11;", "BI1;"}:
        raise RT21Error("unsupported_query")
    return query.encode("ascii")


def parse_heading(frame: bytes) -> float:
    """Return raw controller degrees, never physical position/settling assurance."""
    if re.fullmatch(rb"(?:\x01[0-9]{3}| ?[0-9]{1,3})\.[0-9];", frame) is None:
        raise RT21Error("invalid_heading_reply")
    value = float(frame.removeprefix(b"\x01")[:-1])
    if value > 359.9:
        raise RT21Error("heading_out_of_range")
    return value


def parse_model(frame: bytes) -> str:
    if re.fullmatch(rb"1\x01AzEl [0-9]+\.[0-9]+;", frame) is not None:
        return frame[2:-1].decode("ascii")
    if re.fullmatch(rb"\x01RT-21 Version [0-9]+\.[0-9]+;", frame) is None:
        raise RT21Error("invalid_model_reply")
    return frame[1:-1].decode("ascii")
