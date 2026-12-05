"""The competition field as a grid of 2 ft cells, and conversion to Gazebo ENU and local NED.

Row 0 is the far (finish) edge and row height - 1 the start edge, as in BetterThanBous,
so the walker starts at the bottom-centre cell and walks towards row 0. Columns run east.
"""

import math
from dataclasses import dataclass

Cell = tuple[int, int]


@dataclass(frozen=True)
class FieldGrid:
    east: tuple[float, float] = (-12.192, 12.192)  # Gazebo ENU x range of the field, m.
    north: tuple[float, float] = (5.0, 96.44)  # Gazebo ENU y range; the start edge is north[0].
    cell: float = 0.6096  # 2 ft.
    origin_enu: tuple[float, float, float] = (0.0, 0.0, 0.0)  # World ENU location of NED origin.

    @property
    def width(self) -> int:
        return round((self.east[1] - self.east[0]) / self.cell)

    @property
    def height(self) -> int:
        return round((self.north[1] - self.north[0]) / self.cell)

    def cell_of_enu(self, east: float, north: float, clamp: bool = False) -> Cell | None:
        """The cell containing a world ENU point; None outside the field unless clamped."""
        col = math.floor((east - self.east[0]) / self.cell)
        row = self.height - 1 - math.floor((north - self.north[0]) / self.cell)
        if clamp:
            return min(max(col, 0), self.width - 1), min(max(row, 0), self.height - 1)
        if 0 <= col < self.width and 0 <= row < self.height:
            return col, row
        return None

    def centre_enu(self, cell: Cell) -> tuple[float, float]:
        """World ENU (east, north) of a cell's centre."""
        col, row = cell
        return (
            self.east[0] + (col + 0.5) * self.cell,
            self.north[0] + (self.height - 1 - row + 0.5) * self.cell,
        )

    def ned_to_enu(self, point) -> tuple[float, float]:
        """World ENU (east, north) of a local NED point."""
        return point[1] + self.origin_enu[0], point[0] + self.origin_enu[1]

    def cell_of_ned(self, point, clamp: bool = False) -> Cell | None:
        return self.cell_of_enu(*self.ned_to_enu(point), clamp=clamp)

    def centre_ned(self, cell: Cell) -> tuple[float, float]:
        """Local NED (north, east) of a cell's centre."""
        east, north = self.centre_enu(cell)
        return north - self.origin_enu[1], east - self.origin_enu[0]
