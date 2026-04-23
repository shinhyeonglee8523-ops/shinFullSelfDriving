# Vision — Full Self-Driving, Not Score-Hacking

This file is the north star for `E:\shinhyeong`. It is **not** a cycle plan
and it is **not** a changelog. Every cycle handoff (`HANDOFF.md`) must be
consistent with this file. If you find yourself working on something that
doesn't advance this vision, stop and rethink.

---

## End Goal

Build a **full self-driving** stack: an ego that can perceive, predict,
plan, and control through arbitrary CARLA routes (Town10HD and beyond),
handling static obstacles, dynamic traffic, signalized intersections,
occlusions, and route deviations — without supervisor intervention.

"Full self-driving" in this repo means the stack *as a system* is capable,
not that a particular score passed a threshold. A passing score with a
brittle stack is not the goal. A capable stack that happens to score low
because of a bug is closer to the goal than a high-scoring stack of
heuristics.

---

## Intermediate Goal: Tech Stack Maturity → Scores Rise as a Byproduct

The Bench2Drive leaderboard metrics (`score_composed`, `route_completion`,
infraction counts, terminal status) are **leading indicators** of stack
maturity, not targets to be gamed.

The way scores move up should be: the perception, prediction, planning, or
control layer became *actually more capable*, and as a side effect the
evaluator stopped finding infractions. The wrong way: a heuristic patch
specifically tuned to the evaluator's geometry that doesn't generalize.

If a cycle's change has no credible story for "this makes the stack more
capable in general," it is a score hack and does not count.

---

## The Four Capability Axes

Every cycle should advance at least one of these, and the handoff should
say *which axis* is being advanced:

1. **Perception** — what does the ego know about its surroundings each
   tick? Static obstacles, dynamic actors, traffic lights, lane geometry,
   drivable area, occlusions. The current gap: `static.*` actors do not
   reach the planner even though they are in `world.get_actors()`.
2. **Prediction** — where will the non-ego actors be in 1–3 s? The
   current planner treats dynamic obstacles as frozen circles. This is
   the next perception→prediction bridge.
3. **Planning** — given perception + prediction, what is the safe
   trajectory over the next ~3 s? Lateral offset, target speed, stop
   decisions at stop-lines / red lights / obstacles, lane changes.
4. **Control** — can the actuator layer track the plan without
   overshoot, chatter, or lag? Pure Pursuit + PID today; adequate for
   Town10HD speeds but under-tested at higher speeds / sharper curves.

A fifth meta-axis: **observability** — can we see *why* the stack made a
decision, from `latest_tick.json` alone, without rerunning CARLA? Every
cycle should leave the `metadata` channel strictly more informative, not
less.

---

## What "Progress" Looks Like

A cycle is vision-aligned if, by the end of it, one of these is true:

- A new perception signal reaches the planner that couldn't before (e.g.
  static props, pedestrian intent, lane occupancy).
- The planner makes a correct decision in a scenario where it previously
  failed, and the *reason* the decision is now correct is principled
  (not a hardcoded waypoint patch).
- A failure mode that used to be silent is now visible in artifacts.
- A capability that was untested is now tested (unit test that forces
  the planner through a realistic edge case).

A cycle is **not** vision-aligned if the only thing that happened is:

- Tuning a threshold to make an infraction disappear on one route.
- Adding a special case for one actor id / one Town / one scenario type.
- Introducing a synthesis / orchestration / governor layer that wraps
  existing behavior without adding capability (this is also forbidden by
  `HANDOFF.md`'s "Do Not Rebuild" list).

---

## How to Evaluate a Proposed Cycle

Before committing to a cycle goal, answer these in one sentence each:

1. Which capability axis (perception / prediction / planning / control /
   observability) does this advance?
2. What scenario or failure mode does this unblock, in general terms?
3. How will the next tick's `metadata` differ after this change?
4. What would the rerun have to show for this to count as progress?
   (Zero closed-loop delta is acceptable *only if* the rerun proves the
   hypothesis wrong — not as a shrug.)

If answers 1–3 sound like "it will make the score go up," the cycle is a
score hack. Rework it until the answers describe a capability, not a
number.

---

## Relationship to `HANDOFF.md`

`HANDOFF.md` is the tactical contract for the next cycle — the specific
target, anti-patterns to avoid, baseline to beat, command to run.
`VISION.md` is the strategic contract — why we are building this at all
and what "done" means globally.

When they conflict, this file wins on direction and `HANDOFF.md` wins on
tactics. If a future handoff proposes a cycle that contradicts this
vision, update this file first (with justification) or reject the cycle.

---

## Non-Goals

- Chasing the public Bench2Drive leaderboard. We benchmark locally.
- Reaching a specific `score_composed` number by a specific date.
- Supporting every CARLA town. Town10HD (local 0.9.16) is the current
  test lane; generalization to other towns is a later capability axis,
  not a sprint goal.
- Learned end-to-end models replacing the classical stack. A learned
  planner can slot behind the `Planner` protocol when it exists, but
  the classical stack is the ground truth against which a learned
  planner has to prove itself.
