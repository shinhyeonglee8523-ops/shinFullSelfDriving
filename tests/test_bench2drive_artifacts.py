import json
from pathlib import Path
import shutil
from uuid import uuid4

from fsd_interop.bench2drive_artifacts import Bench2DriveArtifactRecorder
from fsd_interop.bench2drive_shell import parse_shell_agent_config


def test_parse_shell_agent_config_defaults_to_driver():
    config = parse_shell_agent_config(None)

    assert config.runtime_name == "driver"
    assert config.save_name is None


def test_parse_shell_agent_config_supports_save_name():
    config = parse_shell_agent_config("driver+dev10-run")

    assert config.runtime_name == "driver"
    assert config.save_name == "dev10-run"


def test_artifact_recorder_writes_episode_files():
    tick_payload = {
        "observation": {
            "sequence_id": "b2d-step-000000-frame-000101",
            "timestamp_s": 4.0,
            "metadata": {"source": "bench2drive_shell", "step_index": 0},
        },
        "sensor_packet": {"sequence_id": "b2d-step-000000-frame-000101"},
        "action_cmd": {"mode": "lane_follow", "target_speed_mps": 7.0,
                       "throttle": 0.3, "brake": 0.0, "steer": 0.0},
        "control": {"throttle": 0.3, "brake": 0.0, "steer": 0.0,
                    "hand_brake": False, "reverse": False},
        "hero_state": {"speed_mps": 5.0},
    }

    base_dir = Path("artifacts") / ("fsd-artifacts-" + uuid4().hex)
    base_dir.mkdir(parents=True, exist_ok=False)
    try:
        recorder = Bench2DriveArtifactRecorder(
            base_dir=str(base_dir),
            run_name="dev10-run",
            agent_name="interop_driver_agent",
        )
        recorder.record_step(step_index=0, tick_payload=tick_payload)
        recorder.close()

        run_dir = next(base_dir.iterdir())
        manifest = json.loads((run_dir / "manifest.json").read_text(encoding="utf-8"))
        summary = json.loads((run_dir / "summary.json").read_text(encoding="utf-8"))
        latest = json.loads((run_dir / "latest_tick.json").read_text(encoding="utf-8"))
        steps_lines = (run_dir / "steps.jsonl").read_text(encoding="utf-8").strip().splitlines()

        assert manifest["agent_name"] == "interop_driver_agent"
        assert summary["steps_recorded"] == 1
        assert latest["step_index"] == 0
        assert len(steps_lines) == 1
    finally:
        shutil.rmtree(base_dir, ignore_errors=True)
