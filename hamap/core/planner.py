"""8-connected risk-weighted A* with the octile heuristic (Section 8)."""

import heapq
import math
from typing import Optional

import numpy as np


def octile_distance(a: tuple[int, int], b: tuple[int, int], cell_size: float = 1.0) -> float:
    dr, dc = abs(a[0] - b[0]), abs(a[1] - b[1])
    diagonal = min(dr, dc)
    straight = max(dr, dc) - diagonal
    return cell_size * (straight + math.sqrt(2.0) * diagonal)


def _search(free: np.ndarray, risk: np.ndarray, start: tuple[int, int],
            goal: tuple[int, int], cell_size: float, risk_weight: float,
            keepout: Optional[np.ndarray], heuristic: bool) -> tuple[list[tuple[int, int]], float]:
    rows, cols = free.shape
    if risk.shape != free.shape or (keepout is not None and keepout.shape != free.shape):
        raise ValueError("free, risk, and keepout masks must have equal shape")
    for point in (start, goal):
        if not (0 <= point[0] < rows and 0 <= point[1] < cols) or not free[point]:
            return [], math.inf
    if risk_weight < 0 or cell_size <= 0 or np.any(risk < 0):
        raise ValueError("risk weights, values, and cell size must be nonnegative/positive")
    dist = {start: 0.0}
    parent: dict[tuple[int, int], tuple[int, int]] = {}
    queue = [(octile_distance(start, goal, cell_size) if heuristic else 0.0, 0.0, start)]
    closed = set()
    while queue:
        _, cost, node = heapq.heappop(queue)
        if node in closed or cost > dist.get(node, math.inf):
            continue
        if node == goal:
            path = [node]
            while node in parent:
                node = parent[node]
                path.append(node)
            return list(reversed(path)), cost
        closed.add(node)
        r, c = node
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                if dr == dc == 0:
                    continue
                nr, nc = r + dr, c + dc
                nxt = (nr, nc)
                if not (0 <= nr < rows and 0 <= nc < cols and free[nxt]):
                    continue
                if keepout is not None and keepout[nxt]:
                    continue
                if dr and dc and (not free[r + dr, c] or not free[r, c + dc]):
                    continue
                length = cell_size * (math.sqrt(2.0) if dr and dc else 1.0)
                edge = length * (1 + risk_weight * (risk[node] + risk[nxt]) / 2)
                alt = cost + edge
                if alt + 1e-12 < dist.get(nxt, math.inf):
                    dist[nxt] = alt
                    parent[nxt] = node
                    h = octile_distance(nxt, goal, cell_size) if heuristic else 0.0
                    heapq.heappush(queue, (alt + h, alt, nxt))
    return [], math.inf


def astar(free: np.ndarray, risk: np.ndarray, start: tuple[int, int],
          goal: tuple[int, int], cell_size: float = 0.5, risk_weight: float = 4.0,
          keepout: Optional[np.ndarray] = None) -> tuple[list[tuple[int, int]], float]:
    """Return minimum-cost path and cost; keep-out edges are removed."""
    return _search(np.asarray(free, bool), np.asarray(risk, float), start, goal,
                   cell_size, risk_weight, None if keepout is None else np.asarray(keepout, bool), True)


def dijkstra(free: np.ndarray, risk: np.ndarray, start: tuple[int, int],
             goal: tuple[int, int], cell_size: float = 0.5, risk_weight: float = 4.0,
             keepout: Optional[np.ndarray] = None) -> tuple[list[tuple[int, int]], float]:
    """Reference shortest-path search used to verify A* optimality."""
    return _search(np.asarray(free, bool), np.asarray(risk, float), start, goal,
                   cell_size, risk_weight, None if keepout is None else np.asarray(keepout, bool), False)

