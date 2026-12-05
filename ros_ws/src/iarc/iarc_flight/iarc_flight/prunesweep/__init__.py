"""PruneSweep search planner, ported from PennAiR's BetterThanBous grid simulator; no ROS imports.

- `clearance`: path width on the cell grid (distance maps, widest/shortest paths, bands).
- `solver`: the PruneSweep policy (lane segments that skip cells which cannot change the answer).
- `field`: the competition field as a 40 x 150 grid of 2 ft cells, with ENU/NED conversion.
- `coverage`: which cells a camera frame read, counted once per pass, and known mines as cells.
"""

from iarc_flight.prunesweep.coverage import Coverage, footprint_radii, mine_cells
from iarc_flight.prunesweep.field import FieldGrid
from iarc_flight.prunesweep.solver import Job, PruneSweep, PruneSweepConfig

__all__ = [
    "Coverage",
    "FieldGrid",
    "Job",
    "PruneSweep",
    "PruneSweepConfig",
    "footprint_radii",
    "mine_cells",
]
