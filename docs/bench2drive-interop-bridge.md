# Bench2Drive Interop Bridge

This bridge moves the ownership boundary one step earlier than the VAD shim.

The purpose is simple:

- take a normalized Bench2Drive observation
- convert it into `sensor_packet_v1`
- let the internal planner stack operate on our schema
- convert `action_cmd_v1` back into a control dictionary

## Why This Matters

Without this bridge, the benchmark harness keeps owning:

- sensor packaging
- route packaging
- planner input shape

With this bridge, the harness only needs to provide a thin observation shell.

That means:

- `VAD`
- future world-model planners
- safe RL planners

can all share the same `sensor_packet_v1` entry point.

## Current Owned Boundary

Current code path:

- `src/fsd_interop/bench2drive_bridge.py`

Current responsibility:

- normalized Bench2Drive observation -> `sensor_packet_v1`
- `action_cmd_v1` -> control dict

## Immediate Use

This bridge is designed to sit directly underneath a future thin `AutonomousAgent` shell.

That shell should:

- read raw CARLA and leaderboard inputs
- normalize them into `Bench2DriveObservation`
- hand off to the internal planner core
- map the resulting `action_cmd_v1` into CARLA control

## Strategic Result

The benchmark repo stops being the place where planner coupling lives.

That coupling now moves into an internal, testable, schema-owned bridge layer.
