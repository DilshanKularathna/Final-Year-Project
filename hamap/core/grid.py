"""Metric square-grid utilities implementing the spatial definition in Section 3."""

from dataclasses import dataclass
from typing import Tuple

import numpy as np


@dataclass(frozen=True)
class Grid:
    """Square grid with a lower-left metric origin and ``(row, col)`` indexing."""

    rows: int
    cols: int
    cell_size: float = 0.5
    origin: Tuple[float, float] = (0.0, 0.0)

    def __post_init__(self) -> None:
        if self.rows < 1 or self.cols < 1 or self.cell_size <= 0:
            raise ValueError("grid dimensions and cell_size must be positive")

    @property
    def shape(self) -> Tuple[int, int]:
        return self.rows, self.cols

    def cell_center(self, row: int, col: int) -> Tuple[float, float]:
        if not (0 <= row < self.rows and 0 <= col < self.cols):
            raise IndexError((row, col))
        return (self.origin[0] + (col + 0.5) * self.cell_size,
                self.origin[1] + (row + 0.5) * self.cell_size)

    def world_to_cell(self, x: float, y: float) -> Tuple[int, int]:
        col = int(np.floor((x - self.origin[0]) / self.cell_size))
        row = int(np.floor((y - self.origin[1]) / self.cell_size))
        if not (0 <= row < self.rows and 0 <= col < self.cols):
            raise IndexError((x, y))
        return row, col

    def centers(self) -> np.ndarray:
        """Return an ``(rows, cols, 2)`` array of cell-center map coordinates."""
        xs = self.origin[0] + (np.arange(self.cols) + 0.5) * self.cell_size
        ys = self.origin[1] + (np.arange(self.rows) + 0.5) * self.cell_size
        xx, yy = np.meshgrid(xs, ys)
        return np.stack((xx, yy), axis=-1)
