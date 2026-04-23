"""Real driving stack for the FSD interop workspace.

Replaces the deleted VAD shim + rule-synthesis layers with a classical
perception-lite -> planner -> controller pipeline that can run on
`sensor_packet_v1` and emit an `ActionCmdV1` for CARLA / Bench2Drive.

Pipeline:

    sensor_packet
        -> ReferencePath.from_route(...)        # route resampling / curvature
        -> FrenetPlanner.plan(...)              # sampling-based local planner
        -> PurePursuitController.steer(...)     # lateral control
        -> LongitudinalPID.throttle_brake(...)  # speed tracking
        -> ActionCmdV1

The entry point is `Driver`, which satisfies the `Planner` protocol from
`bench2drive_shell` (``Driver.plan(sensor_packet) -> ActionCmdV1``).
"""

from .controller import LongitudinalPID, PurePursuitController
from .driver import Driver, DriverConfig, DriverDiagnostic
from .frenet_planner import (
    FrenetCandidate,
    FrenetPlanner,
    FrenetPlannerConfig,
    Obstacle,
)
from .reference_path import ReferencePath, ReferencePoint
from .scene_context import (
    RouteSceneContext,
    RouteSceneObstacle,
    RouteSceneTrafficLight,
    build_route_scene_context,
)

__all__ = [
    "Driver",
    "DriverConfig",
    "DriverDiagnostic",
    "FrenetCandidate",
    "FrenetPlanner",
    "FrenetPlannerConfig",
    "LongitudinalPID",
    "Obstacle",
    "PurePursuitController",
    "ReferencePath",
    "ReferencePoint",
    "RouteSceneContext",
    "RouteSceneObstacle",
    "RouteSceneTrafficLight",
    "build_route_scene_context",
]
