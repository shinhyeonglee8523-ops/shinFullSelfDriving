"""Aggregate actor_snapshot_debug stats across a recorded episode.

Usage:
    python scripts/loops/inspect_actor_snapshot_debug.py <episode_dir>

The script walks steps.jsonl and reports:
 - per-prefix totals (seen / kept / skipped_no_bbox / skipped_distance)
 - ticks where static.* was seen but not kept
 - the first tick's raw debug block for shape inspection
"""
from __future__ import annotations

import json
import sys
from collections import defaultdict
from pathlib import Path
from typing import Dict


def main(episode_dir: str) -> None:
    root = Path(episode_dir)
    steps = sorted(root.glob("RouteScenario_*/steps.jsonl"))
    if not steps:
        steps_path = root / "steps.jsonl"
        if steps_path.exists():
            steps = [steps_path]
    if not steps:
        print(f"no steps.jsonl under {episode_dir}", file=sys.stderr)
        sys.exit(1)

    for steps_path in steps:
        print(f"=== {steps_path} ===")
        totals = defaultdict(lambda: {"seen": 0, "kept": 0, "skipped_no_bbox": 0, "skipped_distance": 0})
        count_totals = defaultdict(int)
        static_seen_but_not_kept_ticks = 0
        first_static_debug: Dict[str, object] = {}
        tick_count = 0

        with steps_path.open("r", encoding="utf-8") as f:
            for line in f:
                tick_count += 1
                rec = json.loads(line)
                meta = rec.get("sensor_packet", {}).get("metadata", {})
                debug = meta.get("actor_snapshot_debug") or rec.get("agent_runtime", {}).get("actor_snapshot_debug")
                if not debug:
                    continue
                for key, val in (debug.get("counts") or {}).items():
                    count_totals[key] += int(val)
                for prefix, bucket in (debug.get("by_prefix") or {}).items():
                    for k, v in bucket.items():
                        totals[prefix][k] = totals[prefix].get(k, 0) + int(v)
                static_bucket = (debug.get("by_prefix") or {}).get("static", {})
                if static_bucket.get("seen", 0) > 0 and static_bucket.get("kept", 0) == 0:
                    static_seen_but_not_kept_ticks += 1
                    if not first_static_debug:
                        first_static_debug = debug

        print(f"tick_count={tick_count}")
        print("counts (cumulative):")
        for k, v in sorted(count_totals.items(), key=lambda kv: kv[0]):
            print(f"  {k}: {v}")
        print("by_prefix (cumulative):")
        for prefix in sorted(totals):
            bucket = totals[prefix]
            print(f"  {prefix}: seen={bucket['seen']}, kept={bucket['kept']}, "
                  f"skipped_no_bbox={bucket['skipped_no_bbox']}, skipped_distance={bucket['skipped_distance']}")
        print(f"static_seen_but_not_kept_ticks={static_seen_but_not_kept_ticks}")
        if first_static_debug:
            print("first static-drop debug block:")
            print(json.dumps(first_static_debug, indent=2))


if __name__ == "__main__":
    if len(sys.argv) != 2:
        print(__doc__, file=sys.stderr)
        sys.exit(2)
    main(sys.argv[1])
