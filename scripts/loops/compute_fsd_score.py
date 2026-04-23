"""Compute a capability-axis FSD score from a closed-loop run.

Usage:
    python scripts/loops/compute_fsd_score.py <eval_json> <episodes_dir>

Axes (0-100 each, equal-weight composite):
 - Perception: diversity of obstacle type-prefixes reaching metadata and the
   share of ticks where non-vehicle physical obstacles are seen
 - Prediction: share of non-ego obstacles with nonzero velocity in metadata
 - Planning: mean route_completion across recorded routes
 - Control: mean score_penalty (reflects smooth legal driving under the
   Bench2Drive infraction model)
 - Observability: presence of diagnostic metadata keys that let a reader
   reconstruct the decision from latest_tick.json alone

Composite = arithmetic mean of the five axes. The tool is intentionally
simple and reproducible — the axes will be tightened cycle-by-cycle as we
add capabilities. The score is a tool for keeping us honest about which
axis moved, not a Bench2Drive score replacement.
"""
from __future__ import annotations

import json
import math
import statistics
import sys
from pathlib import Path
from typing import Any, Dict, Iterable, List, Mapping, Sequence, Tuple


_REQUIRED_DIAGNOSTIC_KEYS: Tuple[str, ...] = (
    "obstacles",
    "traffic_lights",
    "actor_snapshot_debug",
)
_REQUIRED_DRIVER_KEYS: Tuple[str, ...] = (
    "planner_cost_breakdown",
    "trajectory_xy",
    "selected_lateral_offset_m",
)
_PERCEPTION_TARGET_PREFIXES: Tuple[str, ...] = (
    "vehicle",
    "environment_object",
    "walker",
    "static",
)


def _load_json(path: Path) -> Any:
    with path.open("r", encoding="utf-8") as f:
        return json.load(f)


def _iter_step_records(episode_dir: Path) -> Iterable[Tuple[Path, Mapping[str, Any]]]:
    steps_paths = sorted(episode_dir.glob("RouteScenario_*/steps.jsonl"))
    if not steps_paths:
        direct = episode_dir / "steps.jsonl"
        if direct.exists():
            steps_paths = [direct]
    for steps_path in steps_paths:
        with steps_path.open("r", encoding="utf-8") as f:
            for line in f:
                line = line.strip()
                if not line:
                    continue
                try:
                    yield steps_path, json.loads(line)
                except json.JSONDecodeError:
                    continue


def _obstacle_records(rec: Mapping[str, Any]) -> List[Mapping[str, Any]]:
    meta = (rec.get("sensor_packet") or {}).get("metadata") or {}
    obs = meta.get("obstacles")
    return list(obs) if isinstance(obs, list) else []


def _score_perception(episode_dir: Path) -> Tuple[float, Dict[str, Any]]:
    prefixes_seen = set()
    ticks_with_env = 0
    ticks_with_nonvehicle_static = 0
    ticks_total = 0
    for _, rec in _iter_step_records(episode_dir):
        ticks_total += 1
        obs = _obstacle_records(rec)
        saw_env = False
        saw_static = False
        for o in obs:
            tid = str(o.get("type_id") or "")
            prefix = tid.split(".", 1)[0] if tid else ""
            if prefix:
                prefixes_seen.add(prefix)
            if tid.startswith("environment_object"):
                saw_env = True
                saw_static = True
            elif tid.startswith("static"):
                saw_static = True
        if saw_env:
            ticks_with_env += 1
        if saw_static:
            ticks_with_nonvehicle_static += 1
    if ticks_total == 0:
        return 0.0, {"ticks_total": 0}
    diversity = len(prefixes_seen & set(_PERCEPTION_TARGET_PREFIXES))
    diversity_score = 100.0 * diversity / len(_PERCEPTION_TARGET_PREFIXES)
    coverage_score = 100.0 * ticks_with_nonvehicle_static / max(1, ticks_total)
    score = 0.5 * diversity_score + 0.5 * coverage_score
    return score, {
        "prefixes_seen": sorted(prefixes_seen),
        "diversity_of_target_prefixes": diversity,
        "target_prefixes": list(_PERCEPTION_TARGET_PREFIXES),
        "ticks_with_env_obstacle": ticks_with_env,
        "ticks_with_static_obstacle": ticks_with_nonvehicle_static,
        "ticks_total": ticks_total,
        "diversity_score": diversity_score,
        "coverage_score": coverage_score,
    }


def _score_prediction(episode_dir: Path) -> Tuple[float, Dict[str, Any]]:
    total_nonego = 0
    nonzero_velocity = 0
    for _, rec in _iter_step_records(episode_dir):
        for o in _obstacle_records(rec):
            if str(o.get("type_id") or "").startswith("environment_object"):
                continue
            total_nonego += 1
            vx = float(o.get("vx_mps") or 0.0)
            vy = float(o.get("vy_mps") or 0.0)
            if math.hypot(vx, vy) > 0.1:
                nonzero_velocity += 1
    if total_nonego == 0:
        return 0.0, {"total_dynamic_candidates": 0}
    score = 100.0 * nonzero_velocity / total_nonego
    return score, {
        "total_dynamic_candidates": total_nonego,
        "nonzero_velocity": nonzero_velocity,
        "share_tracked": score / 100.0,
    }


def _score_planning(eval_doc: Mapping[str, Any]) -> Tuple[float, Dict[str, Any]]:
    records = (eval_doc.get("_checkpoint") or {}).get("records") or []
    route_completions: List[float] = []
    collisions_layout = 0
    per_route: List[Dict[str, Any]] = []
    for r in records:
        s = r.get("scores") or {}
        route = float(s.get("score_route") or 0.0)
        route_completions.append(route)
        infr = r.get("infractions") or {}
        collisions_layout += len(infr.get("collisions_layout") or [])
        per_route.append({
            "route_id": r.get("route_id"),
            "score_route": route,
            "score_composed": float(s.get("score_composed") or 0.0),
            "status": r.get("status"),
        })
    if not route_completions:
        return 0.0, {"per_route": []}
    mean_route = statistics.fmean(route_completions)
    collision_penalty = 20.0 * collisions_layout
    score = max(0.0, mean_route - collision_penalty)
    return score, {
        "mean_route_completion": mean_route,
        "collisions_layout_total": collisions_layout,
        "collision_penalty_applied": collision_penalty,
        "per_route": per_route,
    }


def _score_control(eval_doc: Mapping[str, Any]) -> Tuple[float, Dict[str, Any]]:
    records = (eval_doc.get("_checkpoint") or {}).get("records") or []
    penalties: List[float] = []
    for r in records:
        s = r.get("scores") or {}
        penalties.append(float(s.get("score_penalty") or 0.0))
    if not penalties:
        return 0.0, {"per_route_penalty": []}
    score = 100.0 * statistics.fmean(penalties)
    return score, {
        "mean_score_penalty": statistics.fmean(penalties),
        "per_route_penalty": penalties,
    }


def _score_observability(episode_dir: Path) -> Tuple[float, Dict[str, Any]]:
    total_checked = 0
    metadata_hits: Dict[str, int] = {k: 0 for k in _REQUIRED_DIAGNOSTIC_KEYS}
    driver_hits: Dict[str, int] = {k: 0 for k in _REQUIRED_DRIVER_KEYS}
    for _, rec in _iter_step_records(episode_dir):
        total_checked += 1
        meta = (rec.get("sensor_packet") or {}).get("metadata") or {}
        for k in _REQUIRED_DIAGNOSTIC_KEYS:
            if meta.get(k):
                metadata_hits[k] += 1
        action_cmd = rec.get("action_cmd") or {}
        action_meta = action_cmd.get("metadata") or {}
        driver = action_meta.get("driver") or {}
        for k in _REQUIRED_DRIVER_KEYS:
            if k in driver and driver[k] not in (None, "", [], {}):
                driver_hits[k] += 1
    if total_checked == 0:
        return 0.0, {"ticks_checked": 0}
    metadata_share = statistics.fmean(
        [metadata_hits[k] / total_checked for k in _REQUIRED_DIAGNOSTIC_KEYS]
    )
    driver_share = statistics.fmean(
        [driver_hits[k] / total_checked for k in _REQUIRED_DRIVER_KEYS]
    )
    score = 100.0 * statistics.fmean([metadata_share, driver_share])
    return score, {
        "ticks_checked": total_checked,
        "metadata_keys_seen_ratio": {
            k: metadata_hits[k] / total_checked for k in _REQUIRED_DIAGNOSTIC_KEYS
        },
        "driver_keys_seen_ratio": {
            k: driver_hits[k] / total_checked for k in _REQUIRED_DRIVER_KEYS
        },
    }


def compute_fsd_score(eval_json: Path, episodes_dir: Path) -> Dict[str, Any]:
    eval_doc = _load_json(eval_json)
    perception, perception_detail = _score_perception(episodes_dir)
    prediction, prediction_detail = _score_prediction(episodes_dir)
    planning, planning_detail = _score_planning(eval_doc)
    control, control_detail = _score_control(eval_doc)
    observability, observability_detail = _score_observability(episodes_dir)
    composite = statistics.fmean(
        [perception, prediction, planning, control, observability]
    )
    return {
        "eval_json": str(eval_json),
        "episodes_dir": str(episodes_dir),
        "axes": {
            "perception": perception,
            "prediction": prediction,
            "planning": planning,
            "control": control,
            "observability": observability,
        },
        "composite": composite,
        "detail": {
            "perception": perception_detail,
            "prediction": prediction_detail,
            "planning": planning_detail,
            "control": control_detail,
            "observability": observability_detail,
        },
    }


def main(argv: Sequence[str]) -> int:
    if len(argv) != 3:
        print(__doc__, file=sys.stderr)
        return 2
    eval_path = Path(argv[1])
    episodes_dir = Path(argv[2])
    if not eval_path.exists():
        print(f"eval json not found: {eval_path}", file=sys.stderr)
        return 1
    if not episodes_dir.exists():
        print(f"episodes dir not found: {episodes_dir}", file=sys.stderr)
        return 1
    result = compute_fsd_score(eval_path, episodes_dir)
    print(json.dumps(result, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
