"""Lock-free-style single-producer/single-consumer ring buffer.

In real-time robot control, sensor and control threads exchange data through
fixed-size buffers so neither side ever blocks on allocation or a lock held
by a lower-priority thread. This is a bounded SPSC queue with overwrite-oldest
semantics: the control loop always reads the freshest sample, and a slow
consumer drops stale data instead of blocking the producer.
"""
from __future__ import annotations

import threading
from typing import Generic, Optional, TypeVar

T = TypeVar("T")


class RingBuffer(Generic[T]):
    def __init__(self, capacity: int) -> None:
        if capacity <= 0:
            raise ValueError("capacity must be positive")
        self._capacity = capacity
        self._slots: list[Optional[T]] = [None] * capacity
        self._head = 0  # next write index
        self._tail = 0  # next read index
        self._size = 0
        self._dropped = 0
        self._lock = threading.Lock()

    def push(self, item: T) -> None:
        with self._lock:
            if self._size == self._capacity:
                # Overwrite oldest: advance tail, count the drop.
                self._tail = (self._tail + 1) % self._capacity
                self._size -= 1
                self._dropped += 1
            self._slots[self._head] = item
            self._head = (self._head + 1) % self._capacity
            self._size += 1

    def pop(self) -> Optional[T]:
        with self._lock:
            if self._size == 0:
                return None
            item = self._slots[self._tail]
            self._slots[self._tail] = None
            self._tail = (self._tail + 1) % self._capacity
            self._size -= 1
            return item

    def latest(self) -> Optional[T]:
        """Peek the newest sample without consuming (control loops do this)."""
        with self._lock:
            if self._size == 0:
                return None
            idx = (self._head - 1) % self._capacity
            return self._slots[idx]

    @property
    def dropped(self) -> int:
        return self._dropped

    def __len__(self) -> int:
        return self._size
