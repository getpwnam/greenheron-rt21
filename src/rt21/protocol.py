"""Strict, binary-safe RT-21 read-only framing and parsing."""

from __future__ import annotations

import math
import re
from dataclasses import dataclass
from enum import Enum, auto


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
    if query not in {"R11;", "BI1;", "R21;"}:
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
    """Controller reply with raw degrees and status, not physical motor-state assurance."""

    raw_frame: bytes
    raw_heading_deg: float
    raw_status_code: int


class FirmwareProfile(Enum):
    UNKNOWN = auto()
    LEGACY_AZEL = auto()
    MODERN_AZEL = auto()
    STANDARD = auto()

    def status_label(self, code: int) -> str:
        if self is not FirmwareProfile.UNKNOWN:
            if code == 0:
                return "Normal"
            if code == 1:
                return "Busy"
        if self is FirmwareProfile.MODERN_AZEL and code == 9:
            return "Busy (auto-calibration)"
        if self is FirmwareProfile.STANDARD:
            return {
                2: "Error: No motion",
                3: "Error: Pot calibration",
                4: "Error: Pot out of range",
                5: "Error: Counter range",
            }.get(code, "Unknown")
        return "Unknown"


_FIRMWARE_PROFILES = {
    "AzEl/RT-21 1.03": FirmwareProfile.LEGACY_AZEL,
    "AzEl/RT-21 1.04": FirmwareProfile.LEGACY_AZEL,
    "AzEl 2.013": FirmwareProfile.MODERN_AZEL,
    "RT-21 4.13.2": FirmwareProfile.STANDARD,
}


def firmware_profile(model: str | None) -> FirmwareProfile:
    if model is not None:
        return _FIRMWARE_PROFILES.get(model, FirmwareProfile.UNKNOWN)
    return FirmwareProfile.UNKNOWN


def parse_status(frame: bytes, *, model: str | None = None) -> StatusReply:
    """Parse the selected firmware's R21 reply, defaulting to unsigned SOH/0 framing."""
    profile = firmware_profile(model)
    prefix = rb"(0|[1-9][0-9]{0,4})" if profile is FirmwareProfile.STANDARD else rb"(0)"
    heading = rb" ?[0-9]{1,3}"
    if profile is FirmwareProfile.MODERN_AZEL:
        heading = rb"(?: ?[0-9]{1,3}|-[1-9]?[0-9])"
    match = re.fullmatch(rb"\x01" + prefix + rb"([^;])>(" + heading + rb"\.[0-9];)", frame)
    if match is None or int(match[1]) > 65535:
        raise RT21Error("invalid_status_reply")
    field = match[3]
    if field.startswith(b"-"):
        degrees = float(field[:-1])
        # AzEl 2.013 wraps whole degrees above 260, so 261.0 becomes -99.0.
        if not -99.0 <= degrees < 0:
            raise RT21Error("heading_out_of_range")
    else:
        degrees = parse_heading(field)
    return StatusReply(
        raw_frame=bytes(frame),
        raw_heading_deg=degrees,
        raw_status_code=match[2][0],
    )


def parse_model(frame: bytes) -> str:
    if re.fullmatch(
        rb"1\x01(?:AzEl(?:/RT-21)? [0-9]+\.[0-9]+|RT-21 [0-9]+(?:\.[0-9]+){1,2});",
        frame,
    ) is not None:
        return frame[2:-1].decode("ascii")
    if re.fullmatch(rb"\x01RT-21 Version [0-9]+\.[0-9]+;", frame) is None:
        raise RT21Error("invalid_model_reply")
    return frame[1:-1].decode("ascii")
