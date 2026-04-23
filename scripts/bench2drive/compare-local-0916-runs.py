import argparse
import json
from pathlib import Path
from typing import Any, Dict, List, Mapping, Optional


def _load_json(path: Path) -> Dict[str, Any]:
    return json.loads(path.read_text(encoding="utf-8"))


def _eval_summary(path: Path) -> Dict[str, Any]:
    payload = _load_json(path)
    checkpoint = payload.get("_checkpoint", {})
    records = checkpoint.get("records", [])
    record = records[-1] if records else {}
    scores = record.get("scores", {}) if isinstance(record, Mapping) else {}
    return {
        "eval_file": str(path),
        "entry_status": payload.get("entry_status"),
        "progress": checkpoint.get("progress"),
        "status": record.get("status"),
        "score_route": scores.get("score_route"),
        "score_penalty": scores.get("score_penalty"),
        "score_composed": scores.get("score_composed"),
    }


def _report_summary(path: Path) -> Dict[str, Any]:
    payload = _load_json(path)
    ranked_runs = payload.get("ranked_runs", [])
    run = ranked_runs[0] if ranked_runs else {}
    planning_overlay = run.get("planning_overlay", {}) if isinstance(run, Mapping) else {}
    runtime = run.get("runtime", {}) if isinstance(run, Mapping) else {}
    failure_signals = run.get("failure_signals", {}) if isinstance(run, Mapping) else {}
    stats = run.get("stats", {}) if isinstance(run, Mapping) else {}
    leaderboard = run.get("leaderboard", {}) if isinstance(run, Mapping) else {}
    return {
        "report_file": str(path),
        "runtime_name": runtime.get("runtime_name"),
        "runtime_profile": runtime.get("runtime_profile"),
        "overlay_profile": planning_overlay.get("profile_name"),
        "overlay_speed_cap_mps": planning_overlay.get("speed_cap_mps"),
        "overlay_reasons": planning_overlay.get("reason_codes"),
        "mean_abs_steer": stats.get("mean_abs_steer"),
        "mean_throttle": stats.get("mean_throttle"),
        "mean_brake": stats.get("mean_brake"),
        "stop_ratio": failure_signals.get("stop_ratio"),
        "mean_speed_mps": failure_signals.get("mean_speed_mps"),
        "displacement_m": failure_signals.get("displacement_m"),
        "leaderboard_top_infractions": leaderboard.get("top_infractions"),
    }


def _variant_suffix(eval_path: Path) -> str:
    stem = eval_path.stem
    if not stem.startswith("eval"):
        raise ValueError(f"Unexpected eval filename: {eval_path.name}")
    return stem[4:]


def build_comparison(directory: Path) -> List[Dict[str, Any]]:
    rows: List[Dict[str, Any]] = []
    for eval_path in sorted(directory.glob("eval*.json")):
        suffix = _variant_suffix(eval_path)
        report_path = directory / f"route_replay_report{suffix}.json"
        row = {
            "variant": "baseline" if suffix == "" else suffix.lstrip("-"),
        }
        row.update(_eval_summary(eval_path))
        if report_path.exists():
            row.update(_report_summary(report_path))
        rows.append(row)

    rows.sort(
        key=lambda item: (
            item.get("entry_status") != "Finished",
            -(float(item.get("score_composed") or -1.0)),
            str(item.get("variant")),
        )
    )
    return rows


def _format_table(rows: List[Dict[str, Any]]) -> str:
    if not rows:
        return "No eval*.json files found."

    headers = [
        "variant",
        "runtime_profile",
        "overlay_profile",
        "score_composed",
        "score_route",
        "stop_ratio",
        "mean_abs_steer",
        "mean_speed_mps",
        "status",
    ]
    values = [[str(row.get(header, "")) for header in headers] for row in rows]
    widths = [
        max(len(header), *(len(row[idx]) for row in values))
        for idx, header in enumerate(headers)
    ]
    header_line = " | ".join(header.ljust(widths[idx]) for idx, header in enumerate(headers))
    divider = "-+-".join("-" * width for width in widths)
    lines = [header_line, divider]
    for row in values:
        lines.append(" | ".join(row[idx].ljust(widths[idx]) for idx in range(len(headers))))
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description="Compare local 0.9.16 eval/report variants.")
    parser.add_argument("directory", help="Directory containing eval*.json and route_replay_report*.json files.")
    parser.add_argument("--output", help="Optional JSON output path.")
    args = parser.parse_args()

    rows = build_comparison(Path(args.directory))
    if args.output:
        Path(args.output).write_text(json.dumps(rows, indent=2), encoding="utf-8")
    print(_format_table(rows))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
