import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from robot_core.ring_buffer import RingBuffer


def test_fifo_order():
    buf: RingBuffer[int] = RingBuffer(4)
    for i in range(3):
        buf.push(i)
    assert [buf.pop(), buf.pop(), buf.pop()] == [0, 1, 2]


def test_overwrite_oldest_and_drop_count():
    buf: RingBuffer[int] = RingBuffer(2)
    buf.push(1)
    buf.push(2)
    buf.push(3)  # overwrites 1
    assert buf.dropped == 1
    assert buf.pop() == 2
    assert buf.latest() == 3


def test_empty_pop_returns_none():
    buf: RingBuffer[int] = RingBuffer(2)
    assert buf.pop() is None
    assert buf.latest() is None
