"""Measure camera and controller clock sensitivity with the rover's own preflight gate."""

import argparse
import math
import sys
from pathlib import Path

from study import DATA, DIST, csv_rows, write

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "ros_ws/src/sae/payload"))
from payload.permission import DriveFrames  # noqa: E402

SECOND = 1_000_000_000


def arrivals(costs, rate, mips, delay_ms):
    """One core, one worker, one replaceable pending frame. Preserve cost order."""
    start = SECOND
    t = start
    n = 0
    for instructions in costs:
        index = max(n, (t - start) * rate // SECOND)
        stamp = start + round(index * SECOND / rate)
        t = max(t, stamp) + math.ceil(instructions * 1000 / mips)
        yield t + delay_ms * 1_000_000, stamp
        n = index + 1


def sample(packets, offset_ms):
    """Count time spent with a stream fit to start, independent of tag visibility."""
    frames = DriveFrames()
    last = count = peak = i = eligible = polls = 0
    now = SECOND + offset_ms * 1_000_000
    end = packets[-1][0] + 100_000_000
    while now < end:
        while i < len(packets) and packets[i][0] <= now:
            arrived, stamp = packets[i]
            frames.observe(stamp, arrived / SECOND, (arrived - stamp) / SECOND)
            i += 1
        t = now / SECOND
        frames.poll(t)
        if now >= 3 * SECOND:
            polls += 1
            eligible += frames.ready(t)
            if frames.usable.frames:
                stamp = frames.usable.frames[-1][0]
                if stamp > last:
                    count += 1
                    last = stamp
            peak = max(peak, now - (last or SECOND))
        now += 100_000_000
    return count * 10 / polls, peak / 1e6, eligible == polls


def collect():
    for path in sorted((DIST / "cpu").glob("*-arm/ticks.csv")):
        rows = csv_rows(path)
        fields = ("leg", "phase", "process", "vision_insns", "pilot_insns")
        name = path.parent.name.removesuffix("-arm")
        write(f"{name}-cost.csv", ({k: r[k] for k in fields} for r in rows))


def sweep():
    for path in sorted(DATA.glob("*-cost.csv")):
        costs = [
            int(r["vision_insns"]) + int(r["pilot_insns"])
            for r in csv_rows(path)
            if r["process"] == "True"
        ]
        mean = math.fsum(costs) / len(costs)
        p95 = sorted(costs)[math.ceil(0.95 * len(costs)) - 1]
        for speed in (500, 750, 1000, 1500):
            for fps in (5, 8, 10, 12, 15, 20, 25, 30):
                packets = list(arrivals(costs, fps, speed, 15))
                trials = [sample(packets, i) for i in range(0, 100, 5)]
                yield dict(
                    recorded=path.stem.removesuffix("-cost"),
                    fps=fps,
                    mips=speed,
                    delay_ms=15,
                    offsets=len(trials),
                    mean_spare_percent=round(100 * (1 - fps * mean / (speed * 1e6)), 2),
                    p95_spare_ms=round(1000 / fps - p95 / (speed * 1e3), 3),
                    sustained=sum(t[2] for t in trials),
                    min_usable_hz=round(min(t[0] for t in trials), 2),
                    worst_source_age_ms=round(max(t[1] for t in trials), 1),
                )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--collect", action="store_true", help="Import local ARM instruction traces first"
    )
    if parser.parse_args().collect:
        DATA.mkdir(exist_ok=True)
        collect()
    write("schedule.csv", sweep())
    for row in csv_rows(DATA / "schedule.csv"):
        if row["sustained"] == row["offsets"] and float(row["worst_source_age_ms"]) <= 260:
            print(
                row["recorded"],
                row["mips"],
                row["fps"],
                row["min_usable_hz"],
                row["worst_source_age_ms"],
            )
