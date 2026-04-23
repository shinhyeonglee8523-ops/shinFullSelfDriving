from datetime import datetime, timezone
import json
from pathlib import Path
import re
from typing import Any, Dict, Mapping, Optional


def _safe_name(value: str) -> str:
    cleaned = re.sub(r"[^A-Za-z0-9._-]+", "-", value.strip())
    return cleaned.strip("-") or "run"


def _utc_now_iso() -> str:
    return datetime.now(timezone.utc).replace(microsecond=0).isoformat()


def _json_dump(path: Path, payload: Mapping[str, Any]) -> None:
    path.write_text(json.dumps(payload, indent=2, sort_keys=True), encoding="utf-8")


class Bench2DriveArtifactRecorder:
    def __init__(
        self,
        *,
        base_dir: Optional[str],
        run_name: Optional[str],
        agent_name: str,
        record_every_n_steps: int = 1,
    ) -> None:
        self.base_dir = None if not base_dir else Path(base_dir)
        self.agent_name = agent_name
        self.run_name = _safe_name(run_name or "manual-run")
        self.record_every_n_steps = max(1, int(record_every_n_steps))
        self.run_dir: Optional[Path] = None
        self._steps_path: Optional[Path] = None
        self._latest_path: Optional[Path] = None
        self._summary_path: Optional[Path] = None
        self._manifest_path: Optional[Path] = None
        self.summary: Dict[str, Any] = {
            "agent_name": self.agent_name,
            "run_name": self.run_name,
            "record_every_n_steps": self.record_every_n_steps,
            "created_at_utc": _utc_now_iso(),
            "total_steps_seen": 0,
            "steps_recorded": 0,
            "last_step_index": None,
            "last_sequence_id": None,
            "last_timestamp_s": None,
        }
        if self.base_dir is not None:
            self._initialize()

    @property
    def enabled(self) -> bool:
        return self.run_dir is not None

    def _initialize(self) -> None:
        base_dir = self.base_dir
        if base_dir is None:
            return

        base_dir.mkdir(parents=True, exist_ok=True)
        candidate = base_dir / self.run_name
        suffix = 1
        while candidate.exists():
            candidate = base_dir / "{0}-{1:02d}".format(self.run_name, suffix)
            suffix += 1

        candidate.mkdir(parents=True, exist_ok=False)
        self.run_dir = candidate
        self._steps_path = self.run_dir / "steps.jsonl"
        self._latest_path = self.run_dir / "latest_tick.json"
        self._summary_path = self.run_dir / "summary.json"
        self._manifest_path = self.run_dir / "manifest.json"

        _json_dump(
            self._manifest_path,
            {
                "agent_name": self.agent_name,
                "run_name": self.run_name,
                "created_at_utc": self.summary["created_at_utc"],
                "record_every_n_steps": self.record_every_n_steps,
                "files": {
                    "steps": "steps.jsonl",
                    "latest_tick": "latest_tick.json",
                    "summary": "summary.json",
                },
            },
        )
        self._flush_summary()

    def record_step(self, *, step_index: int, tick_payload: Mapping[str, Any]) -> None:
        sequence_id = (
            tick_payload.get("observation", {}).get("sequence_id")
            if isinstance(tick_payload.get("observation"), Mapping)
            else None
        )
        timestamp_s = (
            tick_payload.get("observation", {}).get("timestamp_s")
            if isinstance(tick_payload.get("observation"), Mapping)
            else None
        )

        self.summary["total_steps_seen"] = int(step_index) + 1
        self.summary["last_step_index"] = int(step_index)
        self.summary["last_sequence_id"] = sequence_id
        self.summary["last_timestamp_s"] = timestamp_s

        if not self.enabled:
            return

        event = dict(tick_payload)
        event["step_index"] = int(step_index)
        event["recorded_at_utc"] = _utc_now_iso()

        if self._latest_path is not None:
            _json_dump(self._latest_path, event)

        if int(step_index) % self.record_every_n_steps != 0:
            self._flush_summary()
            return

        if self._steps_path is not None:
            with self._steps_path.open("a", encoding="utf-8") as handle:
                handle.write(json.dumps(event, sort_keys=True))
                handle.write("\n")

        self.summary["steps_recorded"] = int(self.summary["steps_recorded"]) + 1
        self._flush_summary()

    def _flush_summary(self) -> None:
        if self._summary_path is None:
            return
        _json_dump(self._summary_path, self.summary)

    def close(self) -> None:
        self.summary["closed_at_utc"] = _utc_now_iso()
        self._flush_summary()
