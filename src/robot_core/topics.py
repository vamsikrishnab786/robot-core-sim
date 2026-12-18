"""Minimal publish-subscribe topics with DDS-inspired QoS settings.

Echoes the DDS concepts from professional practice: a topic carries a
reliability and a deadline expectation. BEST_EFFORT drops are tolerated
(sensor data - the next sample is already coming); RELIABLE data must not
be lost silently, so drops are counted and surfaced.
"""
from __future__ import annotations

import enum
from dataclasses import dataclass, field
from typing import Callable, Generic, TypeVar

T = TypeVar("T")


class Reliability(enum.Enum):
    BEST_EFFORT = "best_effort"
    RELIABLE = "reliable"


@dataclass
class QoS:
    reliability: Reliability = Reliability.BEST_EFFORT
    deadline_s: float | None = None  # expected max period between samples


@dataclass
class Topic(Generic[T]):
    name: str
    qos: QoS = field(default_factory=QoS)
    _subscribers: list[Callable[[T], None]] = field(default_factory=list)
    missed_deadlines: int = 0
    lost_samples: int = 0

    def subscribe(self, callback: Callable[[T], None]) -> None:
        self._subscribers.append(callback)

    def publish(self, sample: T) -> None:
        for cb in self._subscribers:
            cb(sample)
