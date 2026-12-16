"""Hierarchical occupancy probability, recency, and risk equations (Sections 5–7)."""

from dataclasses import dataclass
import math
from typing import Optional

import numpy as np


@dataclass(frozen=True)
class RiskConfig:
    alpha: float = 0.3
    beta: float = 0.7
    p0: float = 0.05
    m0: float = 600.0
    m: float = 600.0
    half_life_recency: float = 30.0
    sigma: float = 0.75

    def __post_init__(self) -> None:
        if not (0 < self.alpha < 1 and 0 < self.beta < 1 and
                math.isclose(self.alpha + self.beta, 1.0, abs_tol=1e-10)):
            raise ValueError("alpha and beta must be positive and sum to one")
        if not 0 < self.p0 < 1 or self.m0 <= 0 or self.m <= 0:
            raise ValueError("prior probability and strengths are invalid")
        if self.half_life_recency <= 0 or self.sigma <= 0:
            raise ValueError("recency half-life and sigma must be positive")


def spread_risk(raw: np.ndarray, cell_size: float, sigma: float,
                radius: Optional[float] = None) -> np.ndarray:
    """Apply max-Gaussian spread from Equation (spatial spread)."""
    values = np.asarray(raw, dtype=float)
    if values.ndim != 2 or cell_size <= 0 or sigma <= 0:
        raise ValueError("raw must be 2-D and metric parameters positive")
    radius = 3 * sigma if radius is None else radius
    if radius < 0:
        raise ValueError("radius must be nonnegative")
    cells = int(math.floor(radius / cell_size))
    result = np.zeros_like(values)
    rows, cols = values.shape
    for dr in range(-cells, cells + 1):
        for dc in range(-cells, cells + 1):
            distance = math.hypot(dr, dc) * cell_size
            if distance > radius:
                continue
            weight = math.exp(-(distance ** 2) / (2 * sigma ** 2))
            src_r0, src_r1 = max(0, -dr), min(rows, rows - dr)
            src_c0, src_c1 = max(0, -dc), min(cols, cols - dc)
            dst_r0, dst_r1 = src_r0 + dr, src_r1 + dr
            dst_c0, dst_c1 = src_c0 + dc, src_c1 + dc
            np.maximum(result[dst_r0:dst_r1, dst_c0:dst_c1],
                       values[src_r0:src_r1, src_c0:src_c1] * weight,
                       out=result[dst_r0:dst_r1, dst_c0:dst_c1])
    return result


def risk_layers(ndet_eff: np.ndarray, nobs_eff: np.ndarray, slot: int,
                timestamp: float, has_seen: np.ndarray, last_seen: np.ndarray,
                config: RiskConfig = RiskConfig(), cell_size: float = 0.5,
                spread: bool = True) -> dict[str, np.ndarray]:
    """Compute Pbar, P, f, g, Rraw, and R from the paper's equations.

    Inputs have shape ``(rows, cols, slots)`` for counters and ``(rows, cols)``
    for recency state. ``nobs_eff`` is exposed for the future UCB method.
    """
    det, obs = np.asarray(ndet_eff, float), np.asarray(nobs_eff, float)
    seen, tlast = np.asarray(has_seen, bool), np.asarray(last_seen, float)
    if det.shape != obs.shape or det.ndim != 3:
        raise ValueError("counter arrays must have equal (rows, cols, slots) shapes")
    if not 0 <= slot < det.shape[2] or np.any(det < -1e-12) or np.any(det > obs + 1e-10):
        raise ValueError("invalid slot or counters violate 0 <= ndet <= nobs")
    if seen.shape != det.shape[:2] or tlast.shape != seen.shape:
        raise ValueError("recency arrays must match grid shape")
    total_det, total_obs = det.sum(axis=2), obs.sum(axis=2)
    pbar = (total_det + config.m0 * config.p0) / (total_obs + config.m0)
    probability = (det[:, :, slot] + config.m * pbar) / (obs[:, :, slot] + config.m)
    long_term = config.alpha * probability
    dt = np.maximum(0.0, timestamp - np.nan_to_num(tlast, nan=timestamp))
    recency = np.where(seen, config.beta * np.exp2(-dt / config.half_life_recency), 0.0)
    raw = long_term + recency
    risk = spread_risk(raw, cell_size, config.sigma) if spread else raw.copy()
    return {"nobs_eff": obs, "pbar": pbar, "probability": probability,
            "f": long_term, "g": recency, "raw": raw, "risk": risk}


def upper_confidence_risk(mean: np.ndarray, nobs_eff: np.ndarray,
                          z: float = 1.96) -> np.ndarray:
    """TODO: conservative Beta posterior UCB; current hook exposes evidence.

    Per-second occupancy bins from a standing person are correlated, so the
    effective sample size is smaller than ``nobs_eff``. This placeholder
    deliberately does not claim a calibrated confidence bound.
    """
    raise NotImplementedError("calibrated UCB awaits an effective-sample-size model")

