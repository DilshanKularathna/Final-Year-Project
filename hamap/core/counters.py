"""Duplicate-safe per-bin counters and lazy exponential decay (Sections 4.1–4.2)."""

from dataclasses import dataclass
from typing import Dict, Optional

import numpy as np


@dataclass
class _PendingBin:
    timestamp: float
    slot: int
    observed: np.ndarray
    detected: np.ndarray


class CounterStore:
    """Store detection/observation evidence with one count per cell and bin.

    ``add_reports`` OR-fuses any number of robot reports for a bin. Call
    ``finalize_bin`` once the server has collected that bin's reports. The two
    counters always share the decay factor from Equations (effective counters).
    """

    def __init__(self, shape: tuple[int, int], slots: int = 24,
                 half_life_seconds: float = 14 * 86400.0):
        if min(*shape, slots) < 1 or half_life_seconds <= 0:
            raise ValueError("shape, slots and half-life must be positive")
        self.shape = shape
        self.slots = slots
        self.half_life_seconds = float(half_life_seconds)
        self.ndet = np.zeros((*shape, slots), dtype=np.float64)
        self.nobs = np.zeros_like(self.ndet)
        self.last_update = np.full_like(self.ndet, np.nan)
        self._pending: Dict[int, _PendingBin] = {}
        self._finalized: set[int] = set()

    def add_reports(self, bin_id: int, timestamp: float, slot: int,
                    observed: np.ndarray, detected: np.ndarray) -> None:
        """Merge reports into bin indicators O and D; enforce D implies O."""
        if not 0 <= slot < self.slots:
            raise ValueError("slot outside configured range")
        o = np.asarray(observed, dtype=bool)
        d = np.asarray(detected, dtype=bool)
        if o.shape != self.shape or d.shape != self.shape:
            raise ValueError("indicator masks must match grid shape")
        o = o | d
        if bin_id in self._finalized:
            raise ValueError("cannot add reports to a finalized bin")
        pending = self._pending.get(bin_id)
        if pending is None:
            self._pending[bin_id] = _PendingBin(float(timestamp), slot, o.copy(), d.copy())
        else:
            if pending.slot != slot:
                raise ValueError("a bin cannot span multiple time slots")
            pending.timestamp = max(pending.timestamp, float(timestamp))
            np.logical_or(pending.observed, o, out=pending.observed)
            np.logical_or(pending.detected, d, out=pending.detected)
            np.logical_or(pending.observed, pending.detected, out=pending.observed)

    def finalize_bin(self, bin_id: int) -> None:
        """Apply one bin's OR indicators to its slot's decayed counters."""
        if bin_id in self._finalized:
            return
        pending = self._pending.pop(bin_id, None)
        if pending is None:
            self._finalized.add(bin_id)
            return
        o, d, slot, now = pending.observed, pending.detected, pending.slot, pending.timestamp
        touched = o | d
        old_u = self.last_update[:, :, slot]
        valid = touched & np.isfinite(old_u)
        factors = np.ones(self.shape, dtype=np.float64)
        factors[valid] = np.exp2(-np.maximum(0.0, now - old_u[valid]) /
                                  self.half_life_seconds)
        self.ndet[:, :, slot] *= factors
        self.nobs[:, :, slot] *= factors
        self.ndet[:, :, slot] += d
        self.nobs[:, :, slot] += o
        old_u[touched] = np.maximum(np.where(np.isfinite(old_u[touched]), old_u[touched], now), now)
        self._finalized.add(bin_id)

    def finalize_through(self, bin_id: int) -> None:
        """Finalize currently buffered bins up to and including ``bin_id``."""
        for pending_id in sorted(k for k in self._pending if k <= bin_id):
            self.finalize_bin(pending_id)

    def effective(self, timestamp: float) -> tuple[np.ndarray, np.ndarray]:
        """Return lazy-decayed counters at ``timestamp`` without mutating storage."""
        elapsed = np.maximum(0.0, timestamp - np.nan_to_num(self.last_update, nan=timestamp))
        factor = np.exp2(-elapsed / self.half_life_seconds)
        return self.ndet * factor, self.nobs * factor

    def assert_invariants(self) -> None:
        """Raise if counter invariant ``0 <= ndet <= nobs`` is violated."""
        if np.any(self.ndet < -1e-12) or np.any(self.ndet > self.nobs + 1e-12):
            raise AssertionError("counter invariant 0 <= ndet <= nobs failed")

