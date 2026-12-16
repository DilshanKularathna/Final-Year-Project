"""Text-map warehouse layouts for the planar simulator."""

from dataclasses import dataclass

import numpy as np

from hamap.core.grid import Grid


LAYOUT_CELL_M = 0.5  # metric size of one character in the text maps below

LAYOUTS = {
    "open": [
        "################################",
        "#..............................#",
        "#..............................#",
        "#..............................#",
        "#..............................#",
        "#..............................#",
        "#..............................#",
        "#..............................#",
        "#..............................#",
        "#..............................#",
        "#..............................#",
        "#..............................#",
        "#..............................#",
        "#..............................#",
        "#..............................#",
        "#..............................#",
        "#..............................#",
        "################################",
    ],
    "aisles": [
        "################################",
        "#...####....####....####.......#",
        "#...####....####....####.......#",
        "#..............................#",
        "#...####....####....####.......#",
        "#...####....####....####.......#",
        "#..............................#",
        "#...####....####....####.......#",
        "#...####....####....####.......#",
        "#..............................#",
        "#...####....####....####.......#",
        "#...####....####....####.......#",
        "#..............................#",
        "#...####....####....####.......#",
        "#...####....####....####.......#",
        "#..............................#",
        "#..............................#",
        "################################",
    ],
    "dense": [
        "################################",
        "#..#####..#####..#####..#####..#",
        "#..#####..#####..#####..#####..#",
        "#..............................#",
        "#..#####..#####..#####..#####..#",
        "#..#####..#####..#####..#####..#",
        "#..............................#",
        "#..#####..#####..#####..#####..#",
        "#..#####..#####..#####..#####..#",
        "#..............................#",
        "#..#####..#####..#####..#####..#",
        "#..#####..#####..#####..#####..#",
        "#..............................#",
        "#..#####..#####..#####..#####..#",
        "#..#####..#####..#####..#####..#",
        "#..............................#",
        "#..............................#",
        "################################",
    ],
}


@dataclass
class Warehouse:
    grid: Grid
    free: np.ndarray
    packing: tuple[tuple[int, int], ...]
    dock: tuple[tuple[int, int], ...]
    charging: tuple[tuple[int, int], ...]

    @classmethod
    def from_layout(cls, name: str = "aisles", cell_size: float = 0.5) -> "Warehouse":
        """Build a layout with fixed metric size; ``cell_size`` only changes resolution.

        Text maps are authored at ``LAYOUT_CELL_M`` per character, so every layout
        is 16 m x 9 m regardless of ``cell_size``. A resampled cell is free only if
        every authored cell it overlaps is free (conservative for coarse grids).
        """
        if name not in LAYOUTS:
            raise ValueError(f"unknown layout {name!r}")
        if cell_size <= 0:
            raise ValueError("cell_size must be positive")
        base = np.asarray([[ch != "#" for ch in line] for line in LAYOUTS[name]], dtype=bool)
        base_rows, base_cols = base.shape
        rows = max(1, int(round(base_rows * LAYOUT_CELL_M / cell_size)))
        cols = max(1, int(round(base_cols * LAYOUT_CELL_M / cell_size)))
        grid = Grid(rows, cols, cell_size)

        def span(index: int, limit: int) -> slice:
            lo = int(np.floor(index * cell_size / LAYOUT_CELL_M + 1e-9))
            hi = int(np.ceil((index + 1) * cell_size / LAYOUT_CELL_M - 1e-9))
            return slice(min(lo, limit - 1), max(min(hi, limit), min(lo, limit - 1) + 1))

        free = np.zeros((rows, cols), dtype=bool)
        for r in range(rows):
            rs = span(r, base_rows)
            for c in range(cols):
                free[r, c] = bool(base[rs, span(c, base_cols)].all())

        def resample(cells) -> tuple[tuple[int, int], ...]:
            out: list[tuple[int, int]] = []
            for br, bc in cells:
                x, y = (bc + 0.5) * LAYOUT_CELL_M, (br + 0.5) * LAYOUT_CELL_M
                cell = grid.world_to_cell(x, y)
                if free[cell] and cell not in out:
                    out.append(cell)
            return tuple(out)

        packing = resample((r, c) for r in range(2, base_rows - 2)
                           for c in (2, 3) if base[r, c])
        dock = resample((r, c) for r in range(2, base_rows - 2)
                        for c in (base_cols - 3, base_cols - 4) if base[r, c])
        charging = resample((r, c) for r, c in ((2, 2), (2, base_cols - 3)) if base[r, c])
        _require_connected(name, cell_size, free, packing + dock + charging)
        return cls(grid, free, packing, dock, charging)


def _require_connected(name: str, cell_size: float, free: np.ndarray,
                       zones: tuple[tuple[int, int], ...]) -> None:
    """Reject resolutions too coarse to represent the layout's aisles."""
    if not zones:
        raise ValueError(f"layout {name!r} has no free zone cells at cell_size={cell_size}")
    seen = {zones[0]}
    stack = [zones[0]]
    while stack:
        r, c = stack.pop()
        for nr, nc in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)):
            if (0 <= nr < free.shape[0] and 0 <= nc < free.shape[1] and free[nr, nc]
                    and (nr, nc) not in seen):
                seen.add((nr, nc))
                stack.append((nr, nc))
    if any(z not in seen for z in zones):
        raise ValueError(f"layout {name!r} is disconnected at cell_size={cell_size}; "
                         "its 0.5 m aisles need cell_size <= 0.5")

