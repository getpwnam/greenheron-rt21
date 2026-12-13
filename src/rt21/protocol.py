"""Strict, binary-safe RT-21 read-only framing and parsing."""

from __future__ import annotations

import math
import re
from dataclasses import dataclass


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


def stage_command(heading_deg: float) -> bytes:
    """Encode a tenths-grid target without the immediate-start CR variant."""
    if (
        type(heading_deg) not in (int, float)
        or not 0 <= heading_deg <= 359.9
        or not math.isfinite(heading_deg)
        or abs(heading_deg * 10 - round(heading_deg * 10)) > 1e-9
    ):
        raise RT21Error("invalid_target")
    return f"AP1{round(heading_deg * 10) / 10:05.1f};".encode("ascii")


def parse_heading(frame: bytes) -> float:
    """Return raw controller degrees, never physical position/settling assurance."""
    if re.fullmatch(rb"(?:\x01[0-9]{3}| ?[0-9]{1,3})\.[0-9];", frame) is None:
        raise RT21Error("invalid_heading_reply")
    value = float(frame.removeprefix(b"\x01")[:-1])
    if value > 359.9:
        raise RT21Error("heading_out_of_range")
    return value


@dataclass(frozen=True)
class StatusReply:
    """Observed AzEl reply with opaque status, not physical motor-state assurance."""

    raw_frame: bytes
    raw_heading_deg: float
    raw_status_code: int


def parse_status(frame: bytes) -> StatusReply:
    """Parse only the captured binary AzEl family; never infer running/stopped."""
    if re.fullmatch(rb"\x010[^;]> ?[0-9]{1,3}\.[0-9];", frame) is None:
        raise RT21Error("invalid_status_reply")
    return StatusReply(
        raw_frame=bytes(frame),
        raw_heading_deg=parse_heading(frame[4:]),
        raw_status_code=frame[2],
    )


def parse_model(frame: bytes) -> str:
    if re.fullmatch(rb"1\x01AzEl [0-9]+\.[0-9]+;", frame) is not None:
        return frame[2:-1].decode("ascii")
    if re.fullmatch(rb"\x01RT-21 Version [0-9]+\.[0-9]+;", frame) is None:
        raise RT21Error("invalid_model_reply")
    return frame[1:-1].decode("ascii")
