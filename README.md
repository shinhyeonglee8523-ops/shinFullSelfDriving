# FSD Interop Workspace

A lean autonomous-driving stack for CARLA / Bench2Drive. The workspace owns a
versioned sensor/action schema, a harness-side bridge to Bench2Drive, a
route-aligned scene-context layer, and a classical baseline driver that emits
`ActionCmdV1`.

This is a post-revamp state. Earlier iterations accumulated large amounts of
rule-synthesis, governor, dashboard, and shim code that made the stack look
autonomous on paper without improving closed-loop driving. Those layers have
been removed. What remains is intentionally small and measurable.

## Architecture

```
sensor_packet_v1
    -> ReferencePath.from_route(...)        # arc-length polyline + curvature
    -> build_route_scene_context(...)       # route-aligned traffic lights + obstacles
    -> FrenetPlanner.plan(...)              # sampling-based local planner
    -> PurePursuitController.steer(...)     # geometric lateral control
    -> LongitudinalPID.step(...)            # speed tracking
    -> ActionCmdV1
```

Pluggability is controlled by the `Planner` protocol in
`src/fsd_interop/bench2drive_shell.py`: anything with
`plan(sensor_packet) -> ActionCmdV1` can be dropped in. `Driver` is the
current baseline.

## Layout

- `src/fsd_interop/schemas.py` - versioned packets (`SensorPacketV1`,
  `OccupancyPacketV1`, `IntentPacketV1`, `WorldStateV1`, `ActionCmdV1`) and
  serialization registry.
- `src/fsd_interop/bench2drive_bridge.py` - Bench2Drive observation to
  `sensor_packet_v1`, plus control mapping.
- `src/fsd_interop/bench2drive_shell.py` - thin closed-loop tick harness and
  `Planner` protocol.
- `src/fsd_interop/bench2drive_artifacts.py` - per-step episode recorder.
- `src/fsd_interop/bench2drive_replay.py` - replay and summary of recorded runs.
- `src/fsd_interop/driver/` - the driving stack:
  - `reference_path.py` - resampled polyline with heading, curvature, `project`
    and `slice_ahead`.
  - `frenet_planner.py` - `(lateral_offset, target_speed)` grid sampler with a
    progress, smoothness, speed, and collision cost model.
  - `controller.py` - `PurePursuitController` and `LongitudinalPID`.
  - `scene_context.py` - route-aligned projection of red-light stop lines and
    world obstacles into `(progress, lateral, heading)` coordinates for driver
    decisions and diagnostics.
  - `driver.py` - `Driver.plan(sensor_packet) -> ActionCmdV1` that wires the
    above and emits diagnostics.
- `src/fsd_interop/occupancy_runtime.py` - shadow occupancy producer hook for
  downstream perception experiments.
- `src/fsd_interop/local_route_pack.py` - CARLA `0.9.16` route-pack generation
  for the local evaluation lane.
- `src/fsd_interop/vad_adapter.py` - schema-level transplant boundary for an
  external planner; currently unused by `Driver` but preserved for future
  replacement.
- `agents/interop_vad_agent.py` - leaderboard-facing shell agent that wires
  CARLA ticks into `Driver.plan(...)` and records per-step artifacts.
- `tests/` - pytest suite (69 tests covering schemas, bridge, replay, driver,
  route pack, occupancy runtime, scene context, and dev10 preflight).
- `scripts/`, `configs/`, `docs/` - local-loop helpers, route configs, and
  design notes.

## Running the tests

```powershell
tools/envs/b2d_zoo/python.exe -m pytest -q -p no:cacheprovider
```

The `b2d_zoo` environment (Python 3.8 + numpy 1.20) is the authoritative test
interpreter because it matches the Bench2Drive runtime.

## Status

- The classical driver is implemented and unit-tested on synthetic geometry.
- The leaderboard-facing shell agent is restored and runs the classical
  `Driver` end-to-end in CARLA / Bench2Drive.
- The bridge now emits ego-frame obstacles, traffic-light metadata, and
  `actor_snapshot_debug` diagnostics into `sensor_packet.metadata[...]`.
- Static environment objects reach the planner through
  `environment_object.static`, driver-side obstacle extraction projects
  ego-frame obstacles into the world frame, and the planner collision check
  propagates obstacle velocities over candidate traversal time.
- The Frenet planner now has wide-detour authority up to `+/-3.0 m`, but only
  when the original narrow family is fully blocked. When a narrow safe
  candidate exists, the planner keeps the wide family in reserve.
- The driver now builds a canonical route-aligned `scene_context` each tick so
  red lights and obstacles are compared in reference-path coordinates instead
  of raw world-distance heuristics.
- Same-actor traffic-light stop-line disambiguation now prefers the most
  route-centered candidate before pure forward progress. This fixed a concrete
  Route 0 diagnostic bug where the driver had been choosing the same light
  actor's off-center waypoint `(82.676, 28.414)` instead of the route-centered
  stop line `(82.677, 24.914)`.
- The driver now carries a stateful red-light controller with `armed`,
  `approach`, `hold`, and `released` phases keyed by the selected route gate
  and ego front-axle progress, so the car no longer spends the entire stop
  sequence under a binary `target_speed=0` clamp.
- Current active local `0.9.16` baseline on the `Town10HD` 2-route pack:
  `score_composed_mean=42.473423`, `score_route_mean=70.88%`,
  `score_penalty_mean=0.628574`.
- Current active FSD composite score:
  `67.42 / 100` (`Perception 73.29`, `Prediction 30.07`,
  `Planning 70.88`, `Control 62.86`, `Observability 100.0`).
- Route 0 no longer dies at the old pre-stopline red-light ceiling. The active
  code now reaches `(82.086, 24.964)` with live `approach/hold/released`
  phases, but it still ends in `Failed - Agent got blocked` because the next
  bottleneck is an immediate post-stopline obstacle corridor.
- Route 1 is back to collision-free `100%` completion after hierarchical
  lateral sampling removed unnecessary `2.0 m` detours, but it still carries
  `OutsideRouteLanesTest = 20.41%` and one red-light infraction.
- Full Dev10 XML is still unsuitable for this local lane because the local
  `0.9.16` runtime does not provide the extra towns required by
  `drivetransformer_bench2drive_dev10.xml`.

## Next moves

1. Improve Route 0's immediate post-stopline obstacle avoidance without losing
   the new red-light `approach/hold/release` behavior.
2. Reduce Route 1's `OutsideRouteLanesTest = 20.41%` without losing the
   collision-free `100%` completion restored by hierarchical lateral sampling.
3. Revisit `vad_adapter` only after the classical baseline improves again on
   the local lane with another archived rerun.
