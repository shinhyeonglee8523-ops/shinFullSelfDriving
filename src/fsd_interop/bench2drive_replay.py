import json
from pathlib import Path
from statistics import mean
from typing import Any, Dict, List, Optional


def _read_json(path: Path) -> Dict[str, Any]:
    return json.loads(path.read_text(encoding="utf-8"))


def _safe_mean(values: List[float]) -> Optional[float]:
    return None if not values else float(mean(values))


def list_shell_runs(base_dir: str) -> List[Path]:
    root = Path(base_dir)
    if not root.exists():
        return []
    return sorted(
        [path for path in root.iterdir() if path.is_dir() and (path / "manifest.json").exists()],
        key=lambda path: path.stat().st_mtime,
    )


def find_latest_shell_run(base_dir: str) -> Optional[Path]:
    runs = list_shell_runs(base_dir)
    return None if not runs else runs[-1]


def load_shell_run(run_dir: str) -> Dict[str, Any]:
    path = Path(run_dir)
    manifest = _read_json(path / "manifest.json")
    summary = _read_json(path / "summary.json")
    latest_tick = _read_json(path / "latest_tick.json")
    steps: List[Dict[str, Any]] = []
    steps_path = path / "steps.jsonl"
    if steps_path.exists():
        with steps_path.open("r", encoding="utf-8") as handle:
            for line in handle:
                stripped = line.strip()
                if stripped:
                    steps.append(json.loads(stripped))

    return {
        "run_dir": str(path),
        "manifest": manifest,
        "summary": summary,
        "latest_tick": latest_tick,
        "steps": steps,
    }


def summarize_shell_run(run_dir: str) -> Dict[str, Any]:
    payload = load_shell_run(run_dir)
    steps = payload["steps"]
    latest_tick = payload["latest_tick"]
    summary = payload["summary"]

    throttles = [float(step["control"]["throttle"]) for step in steps if "control" in step]
    brakes = [float(step["control"]["brake"]) for step in steps if "control" in step]
    steers = [abs(float(step["control"]["steer"])) for step in steps if "control" in step]
    target_speeds = [
        float(step["action_cmd"]["target_speed_mps"])
        for step in steps
        if step.get("action_cmd", {}).get("target_speed_mps") is not None
    ]
    modes = [
        step["action_cmd"]["mode"]
        for step in steps
        if step.get("action_cmd", {}).get("mode")
    ]

    return {
        "run_dir": payload["run_dir"],
        "agent_name": payload["manifest"]["agent_name"],
        "run_name": payload["manifest"]["run_name"],
        "steps_recorded": summary.get("steps_recorded", 0),
        "total_steps_seen": summary.get("total_steps_seen", 0),
        "last_sequence_id": summary.get("last_sequence_id"),
        "last_timestamp_s": summary.get("last_timestamp_s"),
        "latest_runtime": latest_tick.get("agent_runtime", {}),
        "latest_control": latest_tick.get("control", {}),
        "mean_throttle": _safe_mean(throttles),
        "mean_brake": _safe_mean(brakes),
        "mean_abs_steer": _safe_mean(steers),
        "mean_target_speed_mps": _safe_mean(target_speeds),
        "planner_modes": sorted(set(modes)),
    }
