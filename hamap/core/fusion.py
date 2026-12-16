"""Map-frame detection filtering and deterministic multi-robot association (Section 4)."""

from dataclasses import dataclass
from typing import Iterable, Optional, Sequence

import numpy as np


@dataclass(frozen=True)
class Detection:
    x: float
    y: float
    timestamp: float
    confidence: float
    robot_id: int
    heading: float = 0.0
    speed: float = 0.0
    local_track_id: Optional[int] = None


@dataclass(frozen=True)
class FusedDetection:
    x: float
    y: float
    timestamp: float
    confidence: float
    members: tuple[Detection, ...]


def _pair_assignment(a: Sequence[Detection], b: Sequence[Detection],
                     tau: float, gate_distance: float) -> list[tuple[int, int]]:
    """Maximum-cardinality, minimum-distance one-to-one assignment for a robot pair."""
    # Unit-capacity min-cost flow. Augment until no gated match remains, which
    # first maximizes match cardinality and then minimizes total gate distance.
    n_a, n_b = len(a), len(b)
    source, a0, b0, sink = 0, 1, 1 + n_a, 1 + n_a + n_b
    graph: list[list[list[float | int]]] = [[] for _ in range(sink + 1)]

    def edge(u: int, v: int, capacity: int, cost: float) -> None:
        graph[u].append([v, len(graph[v]), capacity, cost])
        graph[v].append([u, len(graph[u]) - 1, 0, -cost])

    for i in range(n_a):
        edge(source, a0 + i, 1, 0.0)
    for j in range(n_b):
        edge(b0 + j, sink, 1, 0.0)
    candidate_edges: dict[tuple[int, int], list[float | int]] = {}
    for i, da in enumerate(a):
        for j, db in enumerate(b):
            dt = abs(da.timestamp - db.timestamp)
            dist = float(np.hypot(da.x - db.x, da.y - db.y))
            if dt <= tau and dist <= gate_distance:
                edge(a0 + i, b0 + j, 1, dist + dt * 1e-9)
                candidate_edges[(i, j)] = graph[a0 + i][-1]
    while True:
        distance = [float("inf")] * len(graph)
        previous: list[tuple[int, int] | None] = [None] * len(graph)
        distance[source] = 0.0
        # Bellman-Ford handles negative reverse edges after earlier matches.
        for _ in range(len(graph) - 1):
            changed = False
            for u, edges in enumerate(graph):
                if not np.isfinite(distance[u]):
                    continue
                for ei, e in enumerate(edges):
                    v, _, capacity, cost = e
                    if capacity and distance[u] + float(cost) < distance[int(v)] - 1e-12:
                        distance[int(v)] = distance[u] + float(cost)
                        previous[int(v)] = (u, ei)
                        changed = True
            if not changed:
                break
        if previous[sink] is None:
            break
        node = sink
        while node != source:
            u, ei = previous[node]  # type: ignore[misc]
            e = graph[u][ei]
            e[2] = int(e[2]) - 1
            reverse = int(e[1])
            graph[node][reverse][2] = int(graph[node][reverse][2]) + 1
            node = u
    return sorted(pair for pair, e in candidate_edges.items() if int(e[2]) == 0)


def fuse_detections(detections: Iterable[Detection], *, confidence_min: float = 0.5,
                    tau_g: float = 0.3, d0: float = 0.5,
                    sigma_loc: float = 0.0, k_sigma: float = 1.0
                    ) -> list[FusedDetection]:
    """Filter and associate reports using the paper's temporal/spatial gates.

    Pair assignments are solved globally for each pair of robots. Consistent
    pair matches are merged only when clusters contain at most one report per
    robot. Cell/bin indicators remain the final duplicate-safety layer.
    """
    if min(confidence_min, tau_g, d0, sigma_loc, k_sigma) < 0:
        raise ValueError("fusion thresholds and uncertainties must be nonnegative")
    reports = sorted((d for d in detections if d.confidence >= confidence_min),
                     key=lambda d: (d.robot_id, d.timestamp,
                                    -1 if d.local_track_id is None else d.local_track_id,
                                    d.x, d.y))
    gate = d0 + k_sigma * sigma_loc
    parent = list(range(len(reports)))
    robot_sets = [{d.robot_id} for d in reports]

    def root(i: int) -> int:
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    robot_ids = sorted({d.robot_id for d in reports})
    for ai, rid_a in enumerate(robot_ids):
        idx_a = [i for i, d in enumerate(reports) if d.robot_id == rid_a]
        for rid_b in robot_ids[ai + 1:]:
            idx_b = [i for i, d in enumerate(reports) if d.robot_id == rid_b]
            pairs = _pair_assignment([reports[i] for i in idx_a],
                                     [reports[i] for i in idx_b], tau_g, gate)
            for ia, ib in pairs:
                ra, rb = root(idx_a[ia]), root(idx_b[ib])
                if ra != rb and robot_sets[ra].isdisjoint(robot_sets[rb]):
                    parent[rb] = ra
                    robot_sets[ra] |= robot_sets[rb]
    groups: dict[int, list[Detection]] = {}
    for i, report in enumerate(reports):
        groups.setdefault(root(i), []).append(report)
    fused = []
    for members in groups.values():
        weights = np.asarray([m.confidence for m in members], dtype=float)
        positions = np.asarray([(m.x, m.y) for m in members], dtype=float)
        x, y = np.average(positions, axis=0, weights=weights)
        fused.append(FusedDetection(float(x), float(y), max(m.timestamp for m in members),
                                    float(np.mean(weights)), tuple(members)))
    return sorted(fused, key=lambda d: (d.timestamp, d.x, d.y))

