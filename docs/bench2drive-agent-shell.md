# Bench2Drive Thin Agent Shell

This is the first real leaderboard-facing shell owned by this workspace.

The split is now:

- outer shell: `agents/interop_vad_agent.py`
- owned harness normalization: `src/fsd_interop/bench2drive_shell.py`
- owned schema bridge: `src/fsd_interop/bench2drive_bridge.py`
- owned planner core: `src/fsd_interop/vad_shim.py`

## What The Shell Owns

The shell is deliberately small.

It only:

- reads raw leaderboard input
- snapshots the hero actor state
- normalizes route and sensor data
- calls the internal planner core
- converts the result into `carla.VehicleControl`

## Why This Matters

Before this shell, the benchmark repo still effectively owned runtime coupling.

After this shell:

- the benchmark harness becomes replaceable
- the planner runtime becomes replaceable
- the schema boundary is no longer theoretical

## Current Runtime Mode

The shell currently supports:

- `heuristic`

That is intentional.

This lets us validate the whole harness path:

- leaderboard input
- normalized observation
- `sensor_packet_v1`
- VAD-style planner shim
- `action_cmd_v1`
- CARLA control

without waiting on heavy model runtime integration.

## Next Upgrade

Replace the shell runtime selection from:

- `heuristic`

to:

- `checkpoint-backed VAD`
- internal planner runtime

The outer `AutonomousAgent` file should stay mostly unchanged when that happens.
