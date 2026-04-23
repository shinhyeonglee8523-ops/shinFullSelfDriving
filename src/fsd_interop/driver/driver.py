"""High-level driver that wires reference path, Frenet planner, and
controller into a single object satisfying the `Planner` protocol.

    driver = Driver(DriverConfig())
    action_cmd = driver.plan(sensor_packet)
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Any, Dict, List, Optional, Sequence, Tuple

from ..schemas import ActionCmdV1, SensorPacketV1
from .controller import LongitudinalPID, PurePursuitController
from .frenet_planner import FrenetPlanner, FrenetPlannerConfig, Obstacle
from .reference_path import ReferencePath
from .scene_context import RouteSceneContext, build_route_scene_context

# Ego half-width (~1.06 m for the stock Lincoln MKZ) projected onto the
# obstacle radius so the collision check reasons about the ego body, not the
# trajectory centerline. Applied to static map meshes only; vehicle radii
# already include body extent via the Bench2Drive bounding box.
_ENV_OBJECT_RADIUS_INFLATION_M: float = 1.0


@dataclass
class DriverConfig:
    default_target_speed_mps: float = 8.0
    route_resolution_m: float = 1.0
    wheelbase_m: float = 2.7
    min_lookahead_m: float = 3.0
    lookahead_gain: float = 0.8
    pid_kp: float = 0.4
    pid_ki: float = 0.05
    pid_kd: float = 0.02
    planner: FrenetPlannerConfig = field(default_factory=FrenetPlannerConfig)
    default_dt_s: float = 0.05
    red_light_front_axle_offset_m: float = 1.35
    red_light_approach_distance_m: float = 20.0
    red_light_hold_margin_m: float = 0.75
    red_light_release_margin_m: float = -0.5
    red_light_approach_speed_min_mps: float = 0.8
    red_light_approach_speed_max_mps: float = 2.5


@dataclass
class DriverDiagnostic:
    selected_lateral_offset_m: float
    selected_target_speed_mps: float
    planner_cost: float
    planner_cost_breakdown: dict
    controller_steer: dict
    controller_longitudinal: dict
    trajectory_xy: List[Sequence[float]]
    scene_context: dict = field(default_factory=dict)
    red_light_control: dict = field(default_factory=dict)
    notes: List[str] = field(default_factory=list)

    def to_metadata(self) -> dict:
        return {
            "planner": "frenet_v1",
            "controller": "pure_pursuit+pid_v1",
            "selected_lateral_offset_m": self.selected_lateral_offset_m,
            "selected_target_speed_mps": self.selected_target_speed_mps,
            "planner_cost": self.planner_cost,
            "planner_cost_breakdown": self.planner_cost_breakdown,
            "controller_steer": self.controller_steer,
            "controller_longitudinal": self.controller_longitudinal,
            "trajectory_xy": [list(p) for p in self.trajectory_xy],
            "scene_context": dict(self.scene_context),
            "red_light_control": dict(self.red_light_control),
            "notes": list(self.notes),
        }


@dataclass(frozen=True)
class _LatchedRedLight:
    actor_id: Optional[int]
    x_m: float
    y_m: float
    s_m: float

    @classmethod
    def from_light(cls, light) -> "_LatchedRedLight":
        return cls(actor_id=light.actor_id, x_m=light.x_m, y_m=light.y_m, s_m=light.s_m)


class Driver:
    def __init__(self, config: Optional[DriverConfig] = None):
        self.config = config or DriverConfig()
        self._planner = FrenetPlanner(self.config.planner)
        self._pursuit = PurePursuitController(
            wheelbase_m=self.config.wheelbase_m,
            min_lookahead_m=self.config.min_lookahead_m,
            lookahead_gain=self.config.lookahead_gain,
        )
        self._pid = LongitudinalPID(
            kp=self.config.pid_kp,
            ki=self.config.pid_ki,
            kd=self.config.pid_kd,
        )
        self._last_timestamp_ns: Optional[int] = None
        self._route_signature: Optional[Tuple[float, float, float, float, float]] = None
        self._active_red_light: Optional[_LatchedRedLight] = None

    def plan(self, sensor_packet: SensorPacketV1) -> ActionCmdV1:
        ego_pose = sensor_packet.ego_state.pose
        ego_x = float(ego_pose.position_m.x)
        ego_y = float(ego_pose.position_m.y)
        ego_heading = float(ego_pose.rotation.yaw_rad)
        ego_speed = float(sensor_packet.ego_state.speed_mps)

        notes: List[str] = []
        if len(sensor_packet.route) < 2:
            notes.append("route_has_fewer_than_two_waypoints")
            return self._stop_action(sensor_packet, 0.0, notes)

        reference = ReferencePath.from_route(
            sensor_packet.route,
            resolution_m=self.config.route_resolution_m,
        )
        self._sync_route_signature(reference)
        obstacles = _extract_obstacles(sensor_packet)
        scene_context = build_route_scene_context(
            sensor_packet=sensor_packet,
            reference=reference,
            obstacles=obstacles,
        )
        target_speed, red_light_control = self._resolve_target_speed(
            sensor_packet,
            reference,
            scene_context,
            ego_x,
            ego_y,
            ego_speed,
            notes,
        )
        candidate = self._planner.plan(
            reference=reference,
            ego_x_m=ego_x,
            ego_y_m=ego_y,
            ego_speed_mps=ego_speed,
            target_speed_mps=target_speed,
            obstacles=obstacles,
        )
        steer_norm, steer_diag = self._pursuit.steer(
            ego_x_m=ego_x,
            ego_y_m=ego_y,
            ego_heading_rad=ego_heading,
            ego_speed_mps=ego_speed,
            trajectory_xy=candidate.trajectory_xy,
        )

        effective_target_speed_mps = float(candidate.target_speed_mps)
        hard_collide = bool(candidate.collides)
        if hard_collide:
            notes.append("planner_selected_candidate_collides")
            notes.append("planner_commit_blocked")
            effective_target_speed_mps = 0.0

        dt_s = self._advance_clock(sensor_packet.timestamp_ns)
        throttle, brake, pid_diag = self._pid.step(
            current_speed_mps=ego_speed,
            target_speed_mps=effective_target_speed_mps,
            dt_s=dt_s,
        )

        if hard_collide:
            throttle = 0.0
            brake = max(brake, 0.6)

        diagnostic = DriverDiagnostic(
            selected_lateral_offset_m=candidate.lateral_offset_m,
            selected_target_speed_mps=effective_target_speed_mps,
            planner_cost=candidate.cost,
            planner_cost_breakdown=candidate.cost_breakdown,
            controller_steer=steer_diag,
            controller_longitudinal=pid_diag,
            trajectory_xy=candidate.trajectory_xy,
            scene_context=scene_context.to_metadata(
                reference=reference,
                red_light_horizon_m=_braking_distance_m(ego_speed),
            ),
            red_light_control=red_light_control,
            notes=notes,
        )

        return ActionCmdV1(
            timestamp_ns=sensor_packet.timestamp_ns,
            sequence_id=sensor_packet.sequence_id,
            mode="lane_follow",
            target_speed_mps=float(effective_target_speed_mps),
            throttle=float(throttle),
            brake=float(brake),
            steer=float(steer_norm),
            hand_brake=False,
            reverse=False,
            metadata={"source": "driver", "driver": diagnostic.to_metadata()},
        )

    def _resolve_target_speed(
        self,
        sensor_packet: SensorPacketV1,
        reference: ReferencePath,
        scene_context: RouteSceneContext,
        ego_x_m: float,
        ego_y_m: float,
        ego_speed_mps: float,
        notes: List[str],
    ) -> Tuple[float, Dict[str, Any]]:
        limits: List[float] = []
        for wp in sensor_packet.route[:5]:
            if wp.speed_limit_mps is not None:
                limits.append(float(wp.speed_limit_mps))
        target = self.config.default_target_speed_mps
        if limits:
            target = min(target, min(limits))
            notes.append("target_speed_clamped_by_route_limit")
        red_light_control = self._resolve_red_light_control(
            scene_context=scene_context,
            reference=reference,
            ego_x_m=ego_x_m,
            ego_y_m=ego_y_m,
            ego_heading_rad=float(sensor_packet.ego_state.pose.rotation.yaw_rad),
            ego_speed_mps=ego_speed_mps,
            timestamp_ns=sensor_packet.timestamp_ns,
        )
        phase = str(red_light_control.get("phase") or "none")
        commanded_red_speed = red_light_control.get("target_speed_mps")
        if phase in {"approach", "hold"} and commanded_red_speed is not None:
            target = min(target, float(commanded_red_speed))
            notes.append("target_speed_clamped_by_red_light")
            notes.append(f"red_light_phase_{phase}")
        elif phase == "released":
            notes.append("red_light_released")
        return float(target), red_light_control

    def _advance_clock(self, timestamp_ns: int) -> float:
        if self._last_timestamp_ns is None:
            self._last_timestamp_ns = int(timestamp_ns)
            return self.config.default_dt_s
        dt = (int(timestamp_ns) - int(self._last_timestamp_ns)) / 1e9
        self._last_timestamp_ns = int(timestamp_ns)
        if dt <= 0.0 or dt > 1.0:
            return self.config.default_dt_s
        return float(dt)

    def _stop_action(
        self,
        sensor_packet: SensorPacketV1,
        target_speed: float,
        notes: List[str],
    ) -> ActionCmdV1:
        return ActionCmdV1(
            timestamp_ns=sensor_packet.timestamp_ns,
            sequence_id=sensor_packet.sequence_id,
            mode="stop",
            target_speed_mps=0.0,
            throttle=0.0,
            brake=1.0,
            steer=0.0,
            hand_brake=False,
            reverse=False,
            metadata={"source": "driver", "driver": {"notes": list(notes),
                                                     "requested_target_speed_mps": target_speed}},
        )

    def _sync_route_signature(self, reference: ReferencePath) -> None:
        first = reference.points[0]
        last = reference.points[-1]
        signature = (
            round(first.x_m, 2),
            round(first.y_m, 2),
            round(last.x_m, 2),
            round(last.y_m, 2),
            round(reference.total_length_m, 2),
        )
        if self._route_signature != signature:
            self._route_signature = signature
            self._active_red_light = None

    def _resolve_red_light_control(
        self,
        *,
        scene_context: RouteSceneContext,
        reference: ReferencePath,
        ego_x_m: float,
        ego_y_m: float,
        ego_heading_rad: float,
        ego_speed_mps: float,
        timestamp_ns: int,
    ) -> Dict[str, Any]:
        del timestamp_ns  # reserved for future dwell-time logic
        horizon_m = _braking_distance_m(ego_speed_mps)
        active_light = self._match_active_red_light(
            scene_context=scene_context,
            reference=reference,
            max_progress_m=horizon_m,
        )
        if active_light is None:
            candidate = scene_context.nearest_route_relevant_red_light(
                reference=reference,
                max_progress_m=horizon_m,
                passed_stop_line_margin_m=0.0,
            )
            if candidate is not None:
                self._active_red_light = _LatchedRedLight.from_light(candidate)
                active_light = candidate

        if active_light is None:
            return {
                "phase": "none",
                "actor_id": None,
                "target_speed_mps": None,
                "front_axle_progress_m": None,
                "light_state": None,
                "position_m": None,
            }

        front_axle_progress_m = _front_axle_progress_to_stop_line(
            reference=reference,
            ego_x_m=ego_x_m,
            ego_y_m=ego_y_m,
            ego_heading_rad=ego_heading_rad,
            front_axle_offset_m=self.config.red_light_front_axle_offset_m,
            stop_line_s_m=active_light.s_m,
        )

        if active_light.state != "red" or front_axle_progress_m <= self.config.red_light_release_margin_m:
            released_actor_id = active_light.actor_id
            self._active_red_light = None
            return {
                "phase": "released",
                "actor_id": released_actor_id,
                "target_speed_mps": None,
                "front_axle_progress_m": front_axle_progress_m,
                "light_state": active_light.state,
                "position_m": [active_light.x_m, active_light.y_m],
            }

        if front_axle_progress_m <= self.config.red_light_hold_margin_m:
            phase = "hold"
            target_speed_mps = 0.0
        elif front_axle_progress_m <= self.config.red_light_approach_distance_m:
            phase = "approach"
            target_speed_mps = _red_light_approach_speed_mps(
                front_axle_progress_m=front_axle_progress_m,
                min_speed_mps=self.config.red_light_approach_speed_min_mps,
                max_speed_mps=self.config.red_light_approach_speed_max_mps,
            )
        else:
            phase = "armed"
            target_speed_mps = None

        return {
            "phase": phase,
            "actor_id": active_light.actor_id,
            "target_speed_mps": target_speed_mps,
            "front_axle_progress_m": front_axle_progress_m,
            "light_state": active_light.state,
            "position_m": [active_light.x_m, active_light.y_m],
        }

    def _match_active_red_light(
        self,
        *,
        scene_context: RouteSceneContext,
        reference: ReferencePath,
        max_progress_m: float,
    ):
        if self._active_red_light is None:
            return None
        actor_id = self._active_red_light.actor_id
        if actor_id is None:
            self._active_red_light = None
            return None
        matched = scene_context.best_route_relevant_light_for_actor(
            actor_id=actor_id,
            reference=reference,
            max_progress_m=max_progress_m,
            states=None,
            passed_stop_line_margin_m=-2.0,
        )
        if matched is None:
            self._active_red_light = None
            return None
        return matched


def _extract_obstacles(sensor_packet: SensorPacketV1) -> List[Obstacle]:
    """Placeholder obstacle extraction.

    Returns [] until a real perception module populates
    `sensor_packet.metadata['obstacles']` with `{x_m, y_m, radius_m, vx_mps, vy_mps}`
    entries. This keeps the planner's collision-check surface pluggable without
    blocking route-following.
    """
    raw = sensor_packet.metadata.get("obstacles") if sensor_packet.metadata else None
    if not raw:
        return []
    # metadata["obstacles"] is emitted in ego frame by the bridge. The Frenet
    # planner's reference path, trajectory samples, and velocity deltas are
    # all in world frame. Mixing the two makes the collision check compare
    # nonsense distances. Project ego-frame positions and velocities back to
    # world frame here so the planner sees obstacles at their true geometry.
    ego_pose = sensor_packet.ego_state.pose
    ego_x = float(ego_pose.position_m.x)
    ego_y = float(ego_pose.position_m.y)
    ego_yaw = float(ego_pose.rotation.yaw_rad)
    cos_yaw = math.cos(ego_yaw)
    sin_yaw = math.sin(ego_yaw)
    out: List[Obstacle] = []
    for entry in raw:
        try:
            ex = float(entry["x_m"])
            ey = float(entry["y_m"])
            world_x = ego_x + ex * cos_yaw - ey * sin_yaw
            world_y = ego_y + ex * sin_yaw + ey * cos_yaw
            evx = float(entry.get("vx_mps", 0.0))
            evy = float(entry.get("vy_mps", 0.0))
            world_vx = evx * cos_yaw - evy * sin_yaw
            world_vy = evx * sin_yaw + evy * cos_yaw
            raw_radius_m = float(entry.get("radius_m", 1.5))
            type_id = str(entry.get("type_id") or "")
            envelope_radius_m = raw_radius_m
            if type_id.startswith("environment_object"):
                envelope_radius_m += _ENV_OBJECT_RADIUS_INFLATION_M
            out.append(
                Obstacle(
                    x_m=world_x,
                    y_m=world_y,
                    radius_m=envelope_radius_m,
                    vx_mps=world_vx,
                    vy_mps=world_vy,
                    type_id=type_id,
                    body_radius_m=raw_radius_m,
                )
            )
        except (KeyError, TypeError, ValueError):
            continue
    return out


def _front_axle_progress_to_stop_line(
    *,
    reference: ReferencePath,
    ego_x_m: float,
    ego_y_m: float,
    ego_heading_rad: float,
    front_axle_offset_m: float,
    stop_line_s_m: float,
) -> float:
    front_x_m = ego_x_m + front_axle_offset_m * math.cos(ego_heading_rad)
    front_y_m = ego_y_m + front_axle_offset_m * math.sin(ego_heading_rad)
    front_s_m, _, _ = reference.project(front_x_m, front_y_m)
    return float(stop_line_s_m - front_s_m)


def _red_light_approach_speed_mps(
    *,
    front_axle_progress_m: float,
    min_speed_mps: float,
    max_speed_mps: float,
) -> float:
    progress_m = max(0.0, float(front_axle_progress_m))
    commanded = progress_m * 0.5
    commanded = max(float(min_speed_mps), commanded)
    commanded = min(float(max_speed_mps), commanded)
    return float(commanded)


def _braking_distance_m(speed_mps: float) -> float:
    speed_mps = max(0.0, float(speed_mps))
    reaction_time_s = 2.0
    comfortable_decel_mps2 = 2.5
    buffer_m = 4.0
    return max(
        25.0,
        speed_mps * reaction_time_s
        + (speed_mps * speed_mps) / (2.0 * comfortable_decel_mps2)
        + buffer_m,
    )
