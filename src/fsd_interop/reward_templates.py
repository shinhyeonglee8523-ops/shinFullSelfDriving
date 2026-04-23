from dataclasses import dataclass, field
from typing import Dict, Optional


@dataclass(frozen=True)
class RewardWeights:
    progress: float = 1.0
    collision: float = -10.0
    ttc: float = -2.0
    legality: float = -4.0
    comfort: float = -0.5


@dataclass(frozen=True)
class RewardContext:
    progress_delta_m: float
    collided: bool
    min_ttc_s: Optional[float]
    lane_departure: bool
    speed_limit_violation_mps: float
    jerk_mps3: float


@dataclass(frozen=True)
class RewardBreakdown:
    total: float
    terms: Dict[str, float] = field(default_factory=dict)


def compute_seed_reward(
    context: RewardContext,
    weights: Optional[RewardWeights] = None,
    ttc_floor_s: float = 3.0,
) -> RewardBreakdown:
    weights = weights or RewardWeights()

    progress_term = weights.progress * context.progress_delta_m
    collision_term = weights.collision if context.collided else 0.0

    ttc_penalty_ratio = 0.0
    if context.min_ttc_s is not None and context.min_ttc_s < ttc_floor_s:
        ttc_penalty_ratio = (ttc_floor_s - context.min_ttc_s) / ttc_floor_s
    ttc_term = weights.ttc * max(0.0, ttc_penalty_ratio)

    legality_events = float(context.lane_departure) + max(0.0, context.speed_limit_violation_mps)
    legality_term = weights.legality * legality_events

    comfort_term = weights.comfort * abs(context.jerk_mps3)

    terms = {
        "progress": progress_term,
        "collision": collision_term,
        "ttc": ttc_term,
        "legality": legality_term,
        "comfort": comfort_term,
    }
    total = sum(terms.values())
    return RewardBreakdown(total=total, terms=terms)
