import math

import numpy as np
import pytest

from hamap.core import CounterStore, Detection, Grid, RiskConfig, astar, dijkstra, risk_layers
from hamap.core.fusion import fuse_detections
from hamap.core.keepout import keepout_mask
from hamap.core.planner import octile_distance
from hamap.core.risk import spread_risk
from hamap.core.slots import SlotConfig, bin_index, time_slot


def test_grid_and_time_slots_wrap_at_day_boundary():
    grid = Grid(4, 5, 0.5, (2.0, 3.0))
    assert grid.world_to_cell(*grid.cell_center(2, 3)) == (2, 3)
    config = SlotConfig(slots_per_day=24, bin_seconds=1)
    assert time_slot(86399, config) == 23
    assert time_slot(86400, config) == 0
    assert bin_index(2.9, config) == 2


def test_duplicate_reports_count_once_and_detection_implies_observation():
    store = CounterStore((2, 3), slots=2, half_life_seconds=20)
    obs = np.zeros((2, 3), bool)
    det = np.zeros_like(obs)
    det[1, 2] = True
    for i in range(50):
        store.add_reports(5, 5.0, 1, obs, det)
    store.finalize_bin(5)
    assert store.ndet[1, 2, 1] == 1
    assert store.nobs[1, 2, 1] == 1
    store.assert_invariants()


def test_lazy_decay_matches_periodic_decay():
    half_life = 10.0
    store = CounterStore((1, 1), slots=1, half_life_seconds=half_life)
    o = np.ones((1, 1), bool)
    d = o.copy()
    store.add_reports(0, 0.0, 0, o, d)
    store.finalize_bin(0)
    for step in range(1, 6):
        store.add_reports(step, float(step), 0, o, d)
        store.finalize_bin(step)
    det, obs = store.effective(9.0)
    periodic = sum(2 ** (-(9 - t) / half_life) for t in range(6))
    assert det[0, 0, 0] == pytest.approx(periodic)
    assert obs[0, 0, 0] == pytest.approx(periodic)


def test_out_of_order_bin_does_not_move_last_update_backwards():
    store = CounterStore((1, 1), slots=1, half_life_seconds=100)
    mask = np.ones((1, 1), bool)
    store.add_reports(10, 10.0, 0, mask, mask)
    store.finalize_bin(10)
    store.add_reports(9, 9.0, 0, mask, mask)
    store.finalize_bin(9)
    assert store.last_update[0, 0, 0] == 10.0
    assert store.ndet[0, 0, 0] == pytest.approx(2.0)


def test_risk_bounds_smoothing_and_recency_values():
    config = RiskConfig()
    det = np.zeros((3, 4, 24))
    obs = np.zeros_like(det)
    seen = np.zeros((3, 4), bool)
    last = np.full((3, 4), np.nan)
    layers = risk_layers(det, obs, 0, 0, seen, last, config, spread=False)
    assert np.all(layers["pbar"] == pytest.approx(config.p0))
    assert np.all(layers["probability"] == pytest.approx(config.p0))
    assert np.all(layers["g"] == 0)
    assert np.all((layers["probability"] > 0) & (layers["probability"] < 1))
    assert np.all((layers["raw"] > 0) & (layers["raw"] < 1))

    seen[0, 0] = True
    last[0, 0] = 10.0
    now = risk_layers(det, obs, 0, 10, seen, last, config, spread=False)
    half = risk_layers(det, obs, 0, 40, seen, last, config, spread=False)
    future = risk_layers(det, obs, 0, 5, seen, last, config, spread=False)
    assert now["g"][0, 0] == pytest.approx(config.beta)
    assert half["g"][0, 0] == pytest.approx(config.beta / 2)
    assert future["g"][0, 0] == pytest.approx(config.beta)
    assert half["g"][1, 1] == 0


def test_empty_slot_uses_cell_average_and_extreme_counts_stay_bounded():
    det = np.zeros((1, 1, 2))
    obs = np.zeros_like(det)
    det[0, 0, 1] = 900
    obs[0, 0, 1] = 1000
    layers = risk_layers(det, obs, 0, 0, np.zeros((1, 1), bool),
                         np.full((1, 1), np.nan), spread=False)
    expected_avg = (900 + 600 * 0.05) / (1000 + 600)
    assert layers["pbar"][0, 0] == pytest.approx(expected_avg)
    assert layers["probability"][0, 0] == pytest.approx(expected_avg)
    assert 0 < layers["f"][0, 0] < RiskConfig().alpha


def test_risk_bounds_for_random_valid_counters():
    rng = np.random.default_rng(812)
    for _ in range(40):
        obs = rng.uniform(0, 1e6, size=(5, 6, 24))
        det = obs * rng.uniform(0, 1, size=obs.shape)
        seen = rng.random((5, 6)) < 0.4
        last = np.where(seen, rng.uniform(-100, 100, (5, 6)), np.nan)
        result = risk_layers(det, obs, int(rng.integers(24)), 20.0,
                             seen, last, cell_size=0.5)
        for key in ("pbar", "probability"):
            assert np.all((result[key] > 0) & (result[key] < 1))
        assert np.all((result["f"] > 0) & (result["f"] < 0.3))
        assert np.all((result["g"] >= 0) & (result["g"] <= 0.7))
        assert np.all((result["raw"] > 0) & (result["raw"] < 1))
        assert np.all((result["risk"] >= result["raw"] - 1e-12) & (result["risk"] < 1))


def test_spread_is_local_gaussian_max():
    raw = np.zeros((9, 9))
    raw[4, 4] = 0.8
    result = spread_risk(raw, 0.5, 0.75, radius=1.5)
    assert result[4, 4] == pytest.approx(0.8)
    assert result[4, 5] == pytest.approx(0.8 * math.exp(-0.25 / (2 * 0.75**2)))
    assert result[0, 0] == 0


def test_fusion_confidence_and_duplicate_reports():
    reports = [Detection(1.0 + i * 0.01, 2.0, 10.0, 0.8, i, local_track_id=i)
               for i in range(1, 5)]
    reports += [Detection(8, 8, 10, 0.1, 5)]
    fused = fuse_detections(reports)
    assert len(fused) == 1
    assert len(fused[0].members) == 4
    assert fused[0].timestamp == 10
    assert fused[0].x == pytest.approx(1.025)


def test_fusion_leaves_spatially_or_temporally_separated_reports_separate():
    result = fuse_detections([Detection(0, 0, 0, 0.9, 1),
                              Detection(2, 0, 0.1, 0.9, 2),
                              Detection(0.1, 0, 1, 0.9, 3)])
    assert len(result) == 3


def test_fusion_global_assignment_handles_more_than_twenty_robots():
    reports = [Detection(1.0 + robot * 1e-4, 1.0, 5.0, 0.9, robot)
               for robot in range(25)]
    fused = fuse_detections(reports, d0=1.0, tau_g=0.1)
    assert len(fused) == 1
    assert len(fused[0].members) == 25


def test_astar_matches_dijkstra_and_octile_bound_on_random_grids():
    rng = np.random.default_rng(29)
    for _ in range(30):
        free = rng.random((8, 9)) > 0.2
        free[0, 0] = free[-1, -1] = True
        risk = rng.random(free.shape)
        pa, ca = astar(free, risk, (0, 0), (7, 8), 0.5, 7)
        pd, cd = dijkstra(free, risk, (0, 0), (7, 8), 0.5, 7)
        assert ca == pytest.approx(cd)
        if pa:
            assert ca >= octile_distance((0, 0), (7, 8), 0.5)
            assert ca == pytest.approx(sum(
                math.hypot(b[0] - a[0], b[1] - a[1]) * 0.5 *
                (1 + 7 * (risk[a] + risk[b]) / 2)
                for a, b in zip(pa, pa[1:])))


def test_astar_honors_keepout_and_no_corner_cutting():
    free = np.ones((3, 3), bool)
    risk = np.zeros((3, 3))
    blocked = np.zeros((3, 3), bool)
    blocked[1, 1] = True
    path, _ = astar(free, risk, (0, 0), (2, 2), keepout=blocked)
    assert (1, 1) not in path
    blocked[0, 0] = True
    exit_path, _ = astar(free, risk, (0, 0), (0, 1), keepout=blocked)
    assert exit_path == [(0, 0), (0, 1)]
    blocked[0, 0] = False
    free[0, 1] = free[1, 0] = False
    path, cost = astar(free, risk, (0, 0), (1, 1))
    assert path == [] and math.isinf(cost)


def test_keepout_recent_detection_and_seeded_determinism():
    centers = Grid(5, 5, 1.0).centers()
    mask = keepout_mask(centers, [(2.5, 2.5, 9.0)], now=10, tau_visible=1, radius=1.0)
    assert mask.sum() == 5
    a = np.random.default_rng(7).normal(size=20)
    b = np.random.default_rng(7).normal(size=20)
    assert a.tobytes() == b.tobytes()


def test_invalid_risk_weights_rejected():
    with pytest.raises(ValueError):
        RiskConfig(alpha=0.6, beta=0.3)
