"""A single image worker with a one-frame pending buffer. All clocks are in simulation ns."""

import csv
import math
from collections import defaultdict, deque
from itertools import cycle
from pathlib import Path


def costs_by_phase(path, leg):
    data = defaultdict(list)
    with Path(path).open(newline="") as f:
        for row in csv.DictReader(f):
            if row["leg"] == leg and row["process"] == "True":
                cost = int(row["vision_insns"])
                if cost <= 0:
                    raise ValueError("Expected positive ARM instruction counts")
                data[row["phase"]].append(cost)
                data["all"].append(cost)
    if not data:
        raise ValueError(f"Missing measured detector costs for {leg}")
    return {key: cycle(values) for key, values in data.items()}


class Worker:
    """Trace-driven timing sensitivity. A throughput assumption is not a measured Pi speed."""

    def __init__(self, delay_ms, costs=None, mips=None):
        if not 0 <= delay_ms <= 150:
            raise ValueError("Transport delay must be 0 to 150 ms")
        if (costs is None) != (mips is None) or (mips is not None and not 0 < mips < math.inf):
            raise ValueError("Supply measured costs and a finite instruction rate together")
        self.delay = delay_ms * 1_000_000
        self.costs = costs
        self.mips = mips
        self.busy = self.pending = self.ready = None
        self.last_ns = -1
        self.dropped = 0
        self.incoming = deque()

    def _start(self, item, now):
        stamp, frame, phase = item
        cost = 0
        if self.costs is not None:
            cost = next(self.costs.get(phase, self.costs["all"]))
        work_ns = math.ceil(1000 * cost / self.mips) if cost else 0
        self.busy = now + work_ns, stamp, frame, work_ns

    def _advance(self, now):
        while self.busy is not None and self.busy[0] <= now:
            end, stamp, frame, work_ns = self.busy
            self.busy = None
            if self.ready is not None:
                self.dropped += 1
            self.ready = stamp, frame, work_ns
            if self.pending is not None:
                self._start(self.pending, end)
                self.pending = None

    def submit(self, stamp, frame, phase):
        if stamp <= self.last_ns:
            raise ValueError("Out-of-order shutter timestamp")
        self.last_ns = stamp
        self.incoming.append((stamp, frame, phase))

    def _admit(self, stamp, frame, phase):
        self._advance(stamp)
        if self.busy is None:
            self._start((stamp, frame, phase), stamp)
        else:
            if self.pending is not None:
                self.dropped += 1
            self.pending = stamp, frame, phase

    def take(self, now):
        """Transport is a constant pipeline offset, independent of the CPU."""
        while self.incoming and self.incoming[0][0] <= now - self.delay:
            self._admit(*self.incoming.popleft())
        self._advance(now - self.delay)
        result, self.ready = self.ready, None
        return result
