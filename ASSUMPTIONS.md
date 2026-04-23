# Assumptions Log

This log was reset on 2026-04-21 when the workspace was revamped. Earlier
entries referenced rule-synthesis, governor, and counterfactual-ablation
layers that have since been deleted, so keeping them here would have been
misleading. The pre-revamp log lives in the zip backup referenced at the top
of the conversation thread; do not try to read it from the working tree.

## 2026-04-21 - Revamp: Prune Bloat, Build Driver

- Treated the pre-revamp fsd_interop layer as scaffolding rather than a
  driving stack, because the counterfactual-ablation artifact itself ranked
  cognition (planning) as the dominant `+36.7` score-recovery lever while the
  codebase had no real planner. Rebuilding the planner was therefore the
  correct next move, not another rule-synthesis layer on top of the missing
  core.
- Treated `schemas.py`, `bench2drive_bridge.py`, `bench2drive_shell.py`,
  `bench2drive_artifacts.py`, `bench2drive_replay.py`, `occupancy_runtime.py`,
  `local_route_pack.py`, `vad_adapter.py`, `dev10_preflight.py`, and
  `reward_templates.py` as the stable foundation worth keeping, because they
  encode schema contracts and harness boundaries that a new planner must
  speak, independent of whether that planner is classical or learned.
- Deleted `vad_shim`, `world_pipeline`, `planning_overlay`,
  `vad_runtime_registry`, and all `*_rules.py` / governor / dashboard /
  ablation modules, because none of them drove the car and every one of them
  referenced the others in a way that made incremental pruning unsafe. A
  single aggressive prune produced a smaller, coherent surface.
- Introduced a `Planner` protocol on `bench2drive_shell` with the signature
  `plan(sensor_packet) -> ActionCmdV1`, because that is the narrowest
  pluggability contract the harness actually needs and it lets a future
  learned planner replace `Driver` without touching the shell.
- Chose a classical Frenet-sample + Pure Pursuit + PID driver rather than an
  MPC or a learned model, because the stack needs a working baseline to
  score against before any learned component has a meaningful reference.
- Left `_extract_obstacles` as a placeholder that reads from
  `sensor_packet.metadata['obstacles']`, because perception integration is
  out of scope for the revamp and populating that key is a narrower change
  than rewriting the bridge.
- Treated `tools/envs/b2d_zoo/python.exe -m pytest -q -p no:cacheprovider` as
  the authoritative test command, because the `b2d_zoo` env matches the
  Bench2Drive runtime (Python 3.8, numpy 1.20) and the default invocation
  emits cache-permission warnings on this Windows workspace.
- Accepted a small, bounded smoothstep-driven lateral transition in the
  Frenet sampler as "good enough" for the first pass, because a true
  quintic-polynomial Frenet solver buys more than the baseline evaluation
  needs and adds scope that would delay the closed-loop smoke.
- Accepted that no CARLA closed-loop rerun has been performed yet, because
  the purpose of this revamp was to restore a plausible planner surface, not
  to claim a new benchmark score. The next plan entry explicitly requires a
  Dev10 run before any further architectural change.

## 2026-04-21 - Closed-Loop Unblock Cycle

- Bootstrapped `agents/interop_vad_agent.py` with repo-local `src/` and
  `third_party/Bench2Drive` import paths because the PowerShell runners add
  CARLA / leaderboard paths but do not add `E:\shinhyeong\src`, and the new
  agent must be importable by the leaderboard evaluator without extra manual
  environment setup.
- Treated the "checkpoint" launcher as a compatibility entrypoint rather than
  deleting it, because existing scripts still call
  `run-interop-checkpoint-dev10.ps1` and redirecting it to the classical
  driver is safer than preserving a deleted checkpoint runtime contract.
- Limited actor snapshots to nearby non-hero `vehicle.*`, `walker.*`, and
  `static.prop.*` actors within `60 m`, because that keeps per-tick obstacle
  metadata bounded while still covering the objects most likely to matter to
  the Frenet planner on the local Town10HD lane.
- Approximated each obstacle radius as `hypot(extent.x, extent.y)` with a
  `0.5 m` floor, because CARLA exposes half-extents and the circumscribed
  circle is the conservative translation into the planner's circular-obstacle
  model.
- Used the local `Town10HD` route pack built from `local_route_pack.py` as the
  authoritative closed-loop lane for this cycle, because the stock Dev10 XML
  is not runnable on the local `0.9.16` setup due town coverage and
  client/server-version constraints.
- Patched `run-interop-local-0916.ps1` to omit empty
  `-PlanningOverlayProfile` arguments and to skip the deleted
  `scripts/loops/route_replay_report.py`, because the smoke run surfaced both
  as real runtime blockers unrelated to the driving core.

## 2026-04-21 - Cycle 2 Static Visibility Attempt

- Replaced the old obstacle allow-list with an allow-most exclusion filter
  (`sensor.*`, `controller.*`, `traffic.*`, `spectator`) because the known
  collision type `static.static` must be representable as a physical obstacle
  unless replay evidence proves otherwise.
- Preserved `actor_id` and `type_id` on obstacle metadata because replay
  debugging on this stack is fastest when the artifact itself proves which
  classes reached the planner, rather than inferring it indirectly from score
  deltas.
- Treated the unchanged rerun score plus the absence of `static.static` in the
  obstacle metadata stream as evidence that the collision-causing layout object
  is not exposed through `world.get_actors()` in the current local lane, not
  as evidence that the planner's collision checker is broken.

## 2026-04-21 - Cycle 3 Traffic-Light Awareness

- Used `traffic_light.get_stop_waypoints()` when available and fell back to
  `trigger_volume.location` transformed into world space otherwise, because
  the stack needed a lane-aligned stop-point proxy without adding a new map
  geometry module.
- Stored both world-frame and ego-frame traffic-light stop-point coordinates in
  `sensor_packet.metadata["traffic_lights"]` because the driver reasons in
  route/world coordinates while replay debugging is easier in ego-frame
  distances.
- Increased the red-light preview distance to a minimum of `25 m` with a
  conservative braking model (`2.0 s` reaction, `2.5 m/s^2` decel, `4 m`
  buffer) because the classical route-following stack needs earlier stop
  commands than a textbook braking-distance estimate to act before the
  intersection.
- Interpreted `traffic_light_steps=1940` and `clamp_steps=40` on the second
  traffic-light rerun as proof that the metadata and clamp path are alive in
  closed loop, even though the official red-light penalty remained unchanged.
- Treated the unchanged official score after the traffic-light patch as
  evidence that the next likely bottleneck is stop-line fidelity / low-speed
  crossing behavior, not the absence of a traffic-light signal path.

## 2026-04-21 - Cycle 4 Criterion-Aligned Traffic-Light Lanes

- Adopted Bench2Drive's `RunningRedLightTest` trigger-volume sampling pattern
  as the reference geometry for traffic-light stop lines, because the previous
  single-point proxy had already been proven alive in closed loop yet failed
  to change the official penalty.
- Stored multiple lane-waypoint candidates per traffic light in
  `sensor_packet.metadata["traffic_lights"]` instead of collapsing them back
  to one proxy point, because evaluator-aligned geometry is more valuable to
  the driver than a simplified representation at this stage of debugging.
- Filtered candidate stop points by stop-line heading versus local route
  heading, because the same traffic light can expose multiple sampled lanes
  and the classical driver should only clamp against the lane family aligned
  with the ego route.
- Treated the unchanged official result after `lane_waypoint_steps=1927` and
  `clamp_steps=29` as evidence that the remaining red-light issue is now
  stop-hold / release semantics around line crossing, not metadata visibility
  or stop-line geometry.
- Treated the CARLA timeout encountered during the first rerun attempt as a
  dead local simulator process rather than a code regression, because a local
  `0.9.16` relaunch restored connectivity and the exact same patched stack
  then completed the rerun end-to-end.

## 2026-04-22 - Cycle 5 Upstream Static Perception via Environment Objects

- Treated `world.get_environment_objects(CityObjectLabel.Static)` as the
  authoritative source for the Route 0 barrier meshes after repeated reruns
  showed `static.static` never reaching the planner through `world.get_actors()`.
- Added a forward corridor filter around the ego before passing static
  environment objects downstream, because the first unfenced version flooded
  the planner and collapsed route completion to `1.17%`.
- Excluded `InstancedFoliageActor` by prefix because vegetation noise bloated
  the obstacle stream without representing Route 0's barrier chain.

## 2026-04-22 - Cycle 6 Driver-Side Frame Projection and Env-Object Inflation

- Treated `metadata["obstacles"]` as ego-frame by bridge contract and moved the
  authoritative world-frame projection into `Driver._extract_obstacles(...)`,
  because the planner itself already reasons in world coordinates.
- Inflated `environment_object.*` radii by `1.0 m` to approximate ego body
  width against map-mesh obstacles, while leaving `vehicle.*` radii untouched
  because actor bounding boxes already encode body width.
- Used non-trivial ego poses in collision tests whenever `_extract_obstacles`
  was on the path, because origin-aligned tests can hide frame bugs.

## 2026-04-22 - Cycle 7 Time-Varying Obstacle Prediction

- Kept a constant-velocity obstacle model rather than a more complex predictor,
  because the immediate capability gap was "planner ignores available
  velocities entirely," not "planner needs a richer motion model."
- Interpreted a zero Bench2Drive delta as acceptable for Cycle 7 because the
  local 2-route pack cannot stress the new prediction capability even though
  tests and trace evidence proved it was live.

## 2026-04-22 - Cycle 8 Wide Lateral Detour Authority

- Treated the Route 0 barrier chain as a planning-authority problem once Cycle
  6 removed the collision and Cycle 7 preserved prediction, because the trace
  showed every old `±1.5 m` candidate colliding in the barrier region.
- Widened the lateral family to `±3.0 m` without touching weights or speed
  scales so the rerun would isolate "detour authority" from unrelated planner
  behavior changes.
- Treated the Route 1 regression under always-on wide offsets as evidence that
  wider detours must be gated by context, not as evidence that Route 0 no
  longer benefits from them.

## 2026-04-22 - Cycle 9 Hierarchical Lateral Sampling

- Used `abs(offset) <= 1.5` as the narrow family boundary because that was the
  last pre-Cycle-8 envelope known to be benign on Route 1.
- Preferred the best non-colliding narrow candidate before evaluating wide
  offsets because Route 1's Cycle 8 regression came from unnecessary wide
  choices, not from a lack of safe narrow candidates.
- Treated Route 0's unchanged `2.0/3.0 m` usage under hierarchical sampling as
  proof that the wide family is still available where it matters, not as dead
  code.
- Interpreted Route 0's final `645`-tick red-light clamp run at
  `(79.49, 24.91)` with stop line `3.19 m` ahead as the next dominant ceiling,
  because the barrier chain is no longer the terminal failure mode there.

## 2026-04-22 - Cycle 10 Route-Aligned Scene Context

- Treated a route-aligned scene representation as the right next abstraction
  step toward richer world-model-style planning, because the driver had already
  outgrown raw per-feature metadata scans but the stack was not yet ready for a
  learned scene encoder.
- Defined red-light relevance in reference-path coordinates
  `(progress, lateral, heading)` rather than raw world distance, because the
  Route 0 timeout question is fundamentally "is this stop line on my remaining
  route corridor?" rather than "which red light is closest in Euclidean space?"
- Preserved obstacle `type_id` into the route-scene layer because future
  route-aligned reasoning and diagnostics need to distinguish `vehicle.*`,
  `environment_object.*`, and other classes without re-reading raw metadata.
- Treated the route-start projection saturation bug as correctness-critical
  because a red-light stop line behind the ego must never clamp the active
  route segment just because the nearest station projects to `s=0`.
- Accepted a zero-score rerun as useful evidence because the new scene
  diagnostics replaced a vague relevance hypothesis with a concrete same-actor
  stop-line selection bug.

## 2026-04-22 - Cycle 11 Actor-Level Stop-Line Disambiguation

- Preferred minimum `abs(lateral_m)` over minimum `progress_m` within the same
  traffic-light actor because a route-centered stop line is a better proxy for
  the true lane gate than a slightly more forward but more offset waypoint.
- Left cross-actor ranking progress-first after same-actor disambiguation,
  because once each actor is reduced to its best lane gate the next relevant
  question is still "which gate is nearest ahead on the route?"
- Treated the unchanged closed-loop score after the route-centered stop line
  was selected as strong evidence that the next Route 0 ceiling is now
  hold/release semantics or light-state handling, not candidate geometry.

## 2026-04-22 - Cycle 12 Red-Light Latch, Approach, Hold, Release

- Treated ego front-axle progress as a better stop-line control variable than
  ego-center progress, because the center point was causing the car to settle
  several meters early while still technically "before" the line.
- Added an explicit low-speed `approach` band rather than a binary full stop,
  because Route 0 was wasting most of the episode creeping under PID brake
  saturation after target speed had already been dropped to zero.
- Kept the release condition permissive on "non-red" rather than "green only,"
  because the immediate capability gap was getting stuck forever on the same
  gate, not squeezing maximum efficiency from yellow-light timing.
- Accepted that the FSD composite could move differently from Bench2Drive after
  the patch, because the current FSD formula is still sensitive to dynamic
  candidate share in a way that is not identical to route-completion gains.

## 2026-04-22 - Cycle 13 Exploratory Fast Lateral Transition

- Assumed that the post-stopline blockage was partly caused by lateral offset
  authority arriving too late for obstacles only `~3 m` ahead.
- Reverted the branch after closed-loop validation, because a Route 0 gain is
  not worth keeping when it comes with a new layout collision against a traffic
  light pole and a lower global driving score.

## 2026-04-22 - Cycle 14 Exploratory Traffic-Light Poles as Obstacles

- Assumed that including `traffic.traffic_light` actors in the obstacle stream
  might convert the Cycle 13 pole collision into a planner-visible obstacle.
- Reverted the branch after validation, because the additional obstacle surface
  over-constrained both routes and produced a strictly worse active baseline.

## 2026-04-23 - Cycle 16 Validation of Cycle 15 RSS Nudge

- Treated the fresh `rss-nudge-20260423` eval + episode artifacts as
  authoritative for validation once the per-route stdout tables and final
  `eval-driver-rss-nudge-20260423.json` landed, even though the wrapper
  invocation itself returned nonzero because the shared `.log` file was locked
  by an already-running tagged session.
- Kept Cycle 12 as the active baseline because Bench2Drive
  `score_composed_mean` dropped from `42.473423` to `31.416603` and the FSD
  composite dropped from `67.42` to `65.64`, which outweighs the Route 0
  completion gain.
- Interpreted the first Route 0 layout collision as a planner policy failure
  rather than purely a missing-perception issue, because the collision step
  already carried `nudge_active`, `planner_selected_candidate_collides`,
  `min_envelope_clearance_m=-1.314`, and a visible
  `environment_object.static` directly ahead in the obstacle metadata.
- Treated the missing `scripts/loops/route_replay_report.py` tool as a
  non-blocking tooling gap and used direct `eval.json`, `stdout.log`, and
  `steps.jsonl` artifact analysis instead of inventing a new reporting path.
- Recommended tightening or partially reverting the Cycle 15 nudge policy
  before adding any new bridge/perception capability, because the first
  closed-loop regression comes from accepted colliding candidates, not from a
  total lack of corridor obstacles.

## 2026-04-23 - Cycle 16 Planner-Only Safety Tightening and Revert

- Treated a closed-loop run that ends with `SensorReceivedNoData` before a
  clean two-route finish as a failure to beat the baseline, even though the
  early Route 0 segment avoided the old layout collision, because promotion
  requires end-to-end stability rather than partial-route evidence.
- Treated the user-specified decision gate as stricter than intermediate unit
  test success: once `rss-nudge-tightened-20260423` failed the closed-loop
  bar, the correct action was to revert the Cycle 15 planner/driver behavior
  in the same cycle rather than continue tuning.
- Accepted the restored workspace as a Cycle 12 behavioral revert even though
  passive diagnostic fields such as `body_collides`, `nudgeable`, and
  `nudge_active` remain available in artifacts, because they no longer affect
  candidate selection or motion commitment.
- Interpreted the fresh `cycle12-revert-20260423` Route 0 status
  `Failed - TickRuntime` as infrastructure noise rather than a new planner
  regression, because the rerun reproduced the Cycle 12 route score
  (`41.76%`), zero-collision pattern, and Route 1 outcome after a clean CARLA
  restart.
- Treated the recomputed FSD composite `68.136492` for the reverted workspace
  as supporting evidence only; Bench2Drive safety and route metrics remain the
  promotion gate for this cycle.
