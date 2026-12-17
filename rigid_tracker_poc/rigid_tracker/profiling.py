"""Opt-in, thread-local timing instrumentation for the single-camera audit.

The production path is unchanged when no frame is active. Measurements use a
monotonic clock and sum repeated calls (for example several LM candidates)
within one frame stage.
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass, field


@dataclass
class FrameProfile:
    frame_id: int
    started_ns: int
    ended_ns: int | None = None
    stages_ns: dict[str, int] = field(default_factory=dict)
    calls: dict[str, int] = field(default_factory=dict)

    def add(self, name: str, duration_ns: int) -> None:
        self.stages_ns[name] = self.stages_ns.get(name, 0) + max(0, int(duration_ns))
        self.calls[name] = self.calls.get(name, 0) + 1


_local = threading.local()


def begin_frame(frame_id: int, started_ns: int | None = None) -> FrameProfile:
    profile = FrameProfile(int(frame_id), time.perf_counter_ns() if started_ns is None else int(started_ns))
    _local.frame_profile = profile
    return profile


def end_frame() -> FrameProfile | None:
    profile: FrameProfile | None = getattr(_local, "frame_profile", None)
    if profile is not None:
        profile.ended_ns = time.perf_counter_ns()
        del _local.frame_profile
    return profile


class measure:
    """Context manager; two clock reads are skipped when profiling is inactive."""

    __slots__ = ("name", "start_ns", "profile")

    def __init__(self, name: str) -> None:
        self.name = name
        self.start_ns = 0
        self.profile: FrameProfile | None = None

    def __enter__(self) -> None:
        profile: FrameProfile | None = getattr(_local, "frame_profile", None)
        if profile is not None:
            self.profile = profile
            self.start_ns = time.perf_counter_ns()

    def __exit__(self, *_: object) -> None:
        if self.profile is not None:
            self.profile.add(self.name, time.perf_counter_ns() - self.start_ns)

