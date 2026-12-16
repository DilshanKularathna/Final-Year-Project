"""Named planner variants used for controlled ablations."""

BASELINES = {
    "shortest": "distance-only path",
    "static": "obstacle-inflation costmap, no human information",
    "visible_human": "current detected-human cost",
    "single_slot": "single all-day occupancy map with a one-day counter half-life",
    "proposed_f": "long-term term only",
    "proposed_g": "recency term only",
    "proposed_full": "time slots with f+g and spatial spread",
    "proposed_no_spread": "time slots with f+g, no spatial spread",
}


def validate_baseline(name: str) -> str:
    if name not in BASELINES:
        raise ValueError(f"unknown planner {name!r}; choose from {', '.join(BASELINES)}")
    return name

