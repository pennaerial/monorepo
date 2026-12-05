"""Record BetterThanBous prunesweep traces as the replay fixtures of test_prunesweep.py.

Each plan() call stores its inputs (drone cells, paused flags, looks, mine mask) and its
outputs (jobs, done, result). Run with BetterThanBous at 90d93b3 and its own venv:
    python3 record_prunesweep.py <BetterThanBous dir> <out dir>
"""

import json
import sys
import time
from pathlib import Path

import numpy as np

repo, out = Path(sys.argv[1]), Path(sys.argv[2])
sys.path.insert(0, str(repo))
import prunesweep  # noqa: E402
from algs import BEST_SETTINGS  # noqa: E402
from Sim import ARTIFACT_SENSING, Simulation  # noqa: E402

CASES = [  # name, seed, height, sensing
    ("perfect_s0", 0, 150, None),
    ("perfect_s1", 1, 150, None),
    ("perfect_s2_h75", 2, 75, None),
    ("artifact_s0", 0, 150, ARTIFACT_SENSING),
]

frames = []
orig_plan = prunesweep.PruneSweep.plan


def recording_plan(self, tick=0):
    g = self.grid
    looks = np.array([[c.looks for c in row] for row in g.cells], dtype=np.int16)
    mines = self.mine_mask()
    drones = [
        {"index": d.index, "pos": list(d.position), "paused": bool(d.paused)} for d in self.drones
    ]
    orig_plan(self, tick)
    frames.append(
        {
            "drones": drones,
            "looks": looks,
            "mines": mines,
            "jobs": {
                str(i): {
                    "lane": j["lane"],
                    "entry": list(j["entry"]),
                    "end": list(j["end"]),
                    "scan": j["scan"],
                }
                for i, j in sorted(self.jobs.items())
            },
            "done": self.done,
            "result": None
            if not self.result
            else {
                "width": self.result["width"],
                "path": [list(p) for p in self.result["path"] or []],
            },
        }
    )


prunesweep.PruneSweep.plan = recording_plan
out.mkdir(parents=True, exist_ok=True)
t0 = time.time()
for n, (name, seed, height, sensing) in enumerate(CASES, 1):
    frames.clear()
    sim = Simulation(
        alg="prunesweep",
        seed=seed,
        algSettings=BEST_SETTINGS["prunesweep"],
        sensing=sensing,
        height=height,
    )
    while sim.step():
        pass
    s = sim.sensing
    meta = {
        "name": name,
        "seed": seed,
        "width": sim.liveMap.width,
        "height": height,
        "ticks": sim.tick,
        "settings": BEST_SETTINGS["prunesweep"],
        "maxClearance": sim.planner.maxClearance,
        "passesNeeded": s["passesNeeded"],
        "scanSlow": s["scanSlow"],
        "eightWay": s["eightWay"],
        "sight": s["sight"],
        "frames": [{k: f[k] for k in ("drones", "jobs", "done", "result")} for f in frames],
    }
    np.savez_compressed(
        out / f"{name}.npz",
        looks=np.stack([f["looks"] for f in frames]).astype(np.int8),
        mines=np.stack([f["mines"] for f in frames]),
        meta=np.array(json.dumps(meta)),
    )
    r = sim.planner.result
    print(
        f"{n}/{len(CASES)} {name}: {len(frames)} plan calls, {sim.tick} ticks, width {r['width']}, "
        f"path {len(r['path'] or [])} cells | {time.time() - t0:.1f}s elapsed",
        flush=True,
    )
