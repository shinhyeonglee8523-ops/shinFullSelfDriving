"""Sampling-based local planner in the Frenet frame of a reference path.

Samples a 2D grid of `(lateral_offset, target_speed)` candidates, scores each
with a cost model (progress, lateral smoothness, speed tracking, collision),
and returns the argmin candidate as a short-horizon world-frame trajectory.

Collision checks use circular obstacle approximations, propagated forward
with each obstacle's reported constant velocity across the candidate's
traversal time. A time-invariant check would miss any crossing actor that
is safe at t=0 but intercepts the ego a second later.

Two clearance thresholds are still tracked per candidate for diagnostics:

- envelope clearance: obstacle radius + `collision_inflation_m`. A violation
  flags `collides=True` and is the authoritative blocking test for the
  restored Cycle 12 baseline.
- body clearance: the object's optional `body_radius_m` plus
  `body_safety_buffer_m`. A violation flags `body_collides=True` and remains
  available in artifacts, but it does not create an intermediate
  "proceed while colliding" policy.

Tier hierarchy for the restored Cycle 12 baseline:

    1. narrow envelope-safe
    2. wide envelope-safe
    3. colliding least-bad fallback -> downstream brake / stop
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import List, Optional, Sequence, Tuple

from .reference_path import ReferencePath, ReferencePoint


@dataclass(frozen=True)
class Obstacle:
    x_m: float
    y_m: float
    radius_m: float = 1.5
    vx_mps: float = 0.0
    vy_mps: float = 0.0
    type_id: str = ""
    body_radius_m: Optional[float] = None


@dataclass(frozen=True)
class FrenetPlannerConfig:
    horizon_s: float = 3.0
    dt_s: float = 0.2
    lateral_offsets_m: Sequence[float] = (-3.0, -2.0, -1.0, 0.0, 1.0, 2.0, 3.0)
    speed_scales: Sequence[float] = (0.6, 0.8, 1.0)
    w_progress: float = 1.0
    w_lateral_smoothness: float = 0.8
    w_speed_tracking: float = 0.4
    w_collision: float = 50.0
    collision_inflation_m: float = 0.8
    step_resolution_m: float = 0.5
    body_safety_buffer_m: float = 0.3


@dataclass
class FrenetCandidate:
    lateral_offset_m: float
    target_speed_mps: float
    trajectory_xy: List[Tuple[float, float]]
    speed_profile_mps: List[float]
    cost: float
    cost_breakdown: dict = field(default_factory=dict)
    collides: bool = False
    body_collides: bool = False
    nudgeable: bool = False
    nudge_active: bool = False
    min_envelope_clearance_m: float = float("inf")
    min_body_clearance_m: float = float("inf")


class FrenetPlanner:
    def __init__(self, config: FrenetPlannerConfig = FrenetPlannerConfig()):
        self.config = config

    def plan(
        self,
        *,
        reference: ReferencePath,
        ego_x_m: float,
        ego_y_m: float,
        ego_speed_mps: float,
        target_speed_mps: float,
        obstacles: Sequence[Obstacle] = (),
    ) -> FrenetCandidate:
        cfg = self.config
        s0, current_lateral, _ = reference.project(ego_x_m, ego_y_m)

        horizon_m = max(cfg.step_resolution_m * 2.0, target_speed_mps * cfg.horizon_s)
        horizon_m = min(horizon_m, reference.total_length_m - s0)
        samples = reference.slice_ahead(s0, horizon_m, step_m=cfg.step_resolution_m)
        if not samples:
            return _fallback_hold_position(ego_x_m, ego_y_m, target_speed_mps)

        narrow_offsets = tuple(
            float(offset) for offset in cfg.lateral_offsets_m if abs(float(offset)) <= 1.5
        )
        if not narrow_offsets:
            narrow_offsets = tuple(float(offset) for offset in cfg.lateral_offsets_m)
        wide_offsets = tuple(
            float(offset) for offset in cfg.lateral_offsets_m if abs(float(offset)) > 1.5
        )

        narrow = self._build_candidates_for_offsets(
            samples=samples,
            current_lateral=current_lateral,
            ego_speed_mps=ego_speed_mps,
            target_speed_mps=target_speed_mps,
            obstacles=obstacles,
            lateral_offsets_m=narrow_offsets,
        )
        narrow_safe = [c for c in narrow if not c.collides]
        if narrow_safe:
            narrow_safe.sort(key=lambda c: c.cost)
            return narrow_safe[0]

        if wide_offsets:
            wide = self._build_candidates_for_offsets(
                samples=samples,
                current_lateral=current_lateral,
                ego_speed_mps=ego_speed_mps,
                target_speed_mps=target_speed_mps,
                obstacles=obstacles,
                lateral_offsets_m=wide_offsets,
            )
            wide_safe = [c for c in wide if not c.collides]
            if wide_safe:
                wide_safe.sort(key=lambda c: c.cost)
                return wide_safe[0]
        else:
            wide = []

        return _select_least_bad(narrow + wide)

    def _build_candidates_for_offsets(
        self,
        *,
        samples: List[ReferencePoint],
        current_lateral: float,
        ego_speed_mps: float,
        target_speed_mps: float,
        obstacles: Sequence[Obstacle],
        lateral_offsets_m: Sequence[float],
    ) -> List[FrenetCandidate]:
        candidates: List[FrenetCandidate] = []
        for lateral_target in lateral_offsets_m:
            for speed_scale in self.config.speed_scales:
                v_target = max(0.0, target_speed_mps * speed_scale)
                candidates.append(
                    self._build_candidate(
                        samples=samples,
                        current_lateral=current_lateral,
                        lateral_target=float(lateral_target),
                        ego_speed=ego_speed_mps,
                        v_target=v_target,
                        obstacles=obstacles,
                    )
                )
        return candidates

    def _build_candidate(
        self,
        *,
        samples: List[ReferencePoint],
        current_lateral: float,
        lateral_target: float,
        ego_speed: float,
        v_target: float,
        obstacles: Sequence[Obstacle],
    ) -> FrenetCandidate:
        cfg = self.config
        if not samples:
            raise ValueError("FrenetPlanner needs at least one reference sample.")

        s_total = samples[-1].s_m - samples[0].s_m
        s_total = max(s_total, cfg.step_resolution_m)

        trajectory_xy: List[Tuple[float, float]] = []
        speed_profile: List[float] = []
        v = max(0.0, ego_speed)
        t_traversal_s = 0.0
        prev_x: float | None = None
        prev_y: float | None = None
        min_envelope_clearance_m = float("inf")
        min_body_clearance_m = float("inf")

        for ref_pt in samples:
            local_s = ref_pt.s_m - samples[0].s_m
            t = min(1.0, local_s / s_total)
            lat = current_lateral + (lateral_target - current_lateral) * _smoothstep(t)
            cos_h = math.cos(ref_pt.heading_rad)
            sin_h = math.sin(ref_pt.heading_rad)
            x = ref_pt.x_m - sin_h * lat
            y = ref_pt.y_m + cos_h * lat
            trajectory_xy.append((x, y))

            if prev_x is not None:
                seg_m = math.hypot(x - prev_x, y - prev_y)
                t_traversal_s += seg_m / max(0.5, v)
            prev_x, prev_y = x, y

            a_feasible = 2.5
            dv_step = a_feasible * cfg.dt_s
            if v < v_target:
                v = min(v_target, v + dv_step)
            else:
                v = max(v_target, v - dv_step)
            speed_profile.append(v)

            for obs in obstacles:
                obs_x_t = obs.x_m + obs.vx_mps * t_traversal_s
                obs_y_t = obs.y_m + obs.vy_mps * t_traversal_s
                dist = math.hypot(x - obs_x_t, y - obs_y_t)
                envelope_clearance = dist - (obs.radius_m + cfg.collision_inflation_m)
                body_radius = obs.body_radius_m if obs.body_radius_m is not None else obs.radius_m
                body_clearance = dist - (body_radius + cfg.body_safety_buffer_m)
                if envelope_clearance < min_envelope_clearance_m:
                    min_envelope_clearance_m = envelope_clearance
                if body_clearance < min_body_clearance_m:
                    min_body_clearance_m = body_clearance

        collides = min_envelope_clearance_m < 0.0
        body_collides = min_body_clearance_m < 0.0
        progress = samples[-1].s_m - samples[0].s_m
        lateral_change = abs(lateral_target - current_lateral)
        speed_err = abs(v_target - max(0.0, ego_speed))

        breakdown = {
            "progress_m": float(progress),
            "lateral_change_m": float(lateral_change),
            "speed_err_mps": float(speed_err),
            "collision": 1.0 if collides else 0.0,
            "body_collision": 1.0 if body_collides else 0.0,
            "min_envelope_clearance_m": float(min_envelope_clearance_m),
            "min_body_clearance_m": float(min_body_clearance_m),
            "nudgeable": 0.0,
        }
        cost = (
            -cfg.w_progress * progress
            + cfg.w_lateral_smoothness * lateral_change
            + cfg.w_speed_tracking * speed_err
            + (cfg.w_collision if collides else 0.0)
        )

        return FrenetCandidate(
            lateral_offset_m=float(lateral_target),
            target_speed_mps=float(v_target),
            trajectory_xy=trajectory_xy,
            speed_profile_mps=speed_profile,
            cost=float(cost),
            cost_breakdown=breakdown,
            collides=collides,
            body_collides=body_collides,
            nudgeable=False,
            nudge_active=False,
            min_envelope_clearance_m=float(min_envelope_clearance_m),
            min_body_clearance_m=float(min_body_clearance_m),
        )


def _smoothstep(t: float) -> float:
    t = max(0.0, min(1.0, t))
    return t * t * (3.0 - 2.0 * t)


def _select_least_bad(candidates: List[FrenetCandidate]) -> FrenetCandidate:
    return max(
        candidates,
        key=lambda c: (c.min_envelope_clearance_m, -c.cost),
    )


def _fallback_hold_position(x: float, y: float, target_speed: float) -> FrenetCandidate:
    return FrenetCandidate(
        lateral_offset_m=0.0,
        target_speed_mps=0.0,
        trajectory_xy=[(x, y)],
        speed_profile_mps=[0.0],
        cost=0.0,
        cost_breakdown={"fallback_hold": 1.0},
        collides=False,
    )
