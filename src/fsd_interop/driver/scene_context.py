"""Route-aligned scene representation for driver-side decision making.

Projects traffic-light stop lines and world-frame obstacles into the active
reference path coordinate system so policy code can reason in route-relative
terms (`s`, `progress`, `lateral`) instead of ad-hoc raw metadata tuples.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Any, Dict, List, Optional, Sequence, Tuple

from ..schemas import SensorPacketV1
from .frenet_planner import Obstacle
from .reference_path import ReferencePath


@dataclass(frozen=True)
class RouteSceneTrafficLight:
    actor_id: Optional[int]
    state: str
    x_m: float
    y_m: float
    s_m: float
    progress_m: float
    lateral_m: float
    heading_rad: Optional[float]
    source: str

    def to_metadata(self) -> Dict[str, Any]:
        return {
            "actor_id": self.actor_id,
            "state": self.state,
            "position_m": [self.x_m, self.y_m],
            "s_m": self.s_m,
            "progress_m": self.progress_m,
            "lateral_m": self.lateral_m,
            "heading_rad": self.heading_rad,
            "source": self.source,
        }


@dataclass(frozen=True)
class RouteSceneObstacle:
    x_m: float
    y_m: float
    s_m: float
    progress_m: float
    lateral_m: float
    radius_m: float
    vx_mps: float
    vy_mps: float
    type_id: str

    def to_metadata(self) -> Dict[str, Any]:
        return {
            "position_m": [self.x_m, self.y_m],
            "s_m": self.s_m,
            "progress_m": self.progress_m,
            "lateral_m": self.lateral_m,
            "radius_m": self.radius_m,
            "vx_mps": self.vx_mps,
            "vy_mps": self.vy_mps,
            "type_id": self.type_id,
        }


@dataclass(frozen=True)
class RouteSceneContext:
    ego_s_m: float
    traffic_lights: List[RouteSceneTrafficLight] = field(default_factory=list)
    obstacles: List[RouteSceneObstacle] = field(default_factory=list)

    def best_route_relevant_light_for_actor(
        self,
        *,
        actor_id: int,
        reference: ReferencePath,
        max_progress_m: float,
        states: Optional[Sequence[str]] = None,
        max_lateral_m: float = 3.0,
        heading_tolerance_rad: float = math.pi / 3.0,
        passed_stop_line_margin_m: float = -1.0,
    ) -> Optional[RouteSceneTrafficLight]:
        candidates = self._route_relevant_lights(
            reference=reference,
            max_progress_m=max_progress_m,
            states=states,
            actor_id=actor_id,
            max_lateral_m=max_lateral_m,
            heading_tolerance_rad=heading_tolerance_rad,
            passed_stop_line_margin_m=passed_stop_line_margin_m,
        )
        if not candidates:
            return None
        return min(candidates, key=_same_actor_sort_key)

    def nearest_route_relevant_red_light(
        self,
        *,
        reference: ReferencePath,
        max_progress_m: float,
        max_lateral_m: float = 3.0,
        heading_tolerance_rad: float = math.pi / 3.0,
        passed_stop_line_margin_m: float = -1.0,
    ) -> Optional[RouteSceneTrafficLight]:
        candidates = self._route_relevant_lights(
            reference=reference,
            max_progress_m=max_progress_m,
            states=("red",),
            actor_id=None,
            max_lateral_m=max_lateral_m,
            heading_tolerance_rad=heading_tolerance_rad,
            passed_stop_line_margin_m=passed_stop_line_margin_m,
        )
        best_by_actor: Dict[Tuple[str, int], RouteSceneTrafficLight] = {}

        for light in candidates:
            key = ("actor", light.actor_id) if light.actor_id is not None else (
                "point",
                len(best_by_actor),
            )
            prev = best_by_actor.get(key)
            if prev is None or _same_actor_sort_key(light) < _same_actor_sort_key(prev):
                best_by_actor[key] = light

        if not best_by_actor:
            return None
        return min(best_by_actor.values(), key=_cross_actor_sort_key)

    def _route_relevant_lights(
        self,
        *,
        reference: ReferencePath,
        max_progress_m: float,
        states: Optional[Sequence[str]],
        actor_id: Optional[int],
        max_lateral_m: float,
        heading_tolerance_rad: float,
        passed_stop_line_margin_m: float,
    ) -> List[RouteSceneTrafficLight]:
        allowed_states = None if states is None else {str(state).lower() for state in states}
        out: List[RouteSceneTrafficLight] = []
        for light in self.traffic_lights:
            if actor_id is not None and light.actor_id != actor_id:
                continue
            if allowed_states is not None and light.state not in allowed_states:
                continue
            if light.progress_m < passed_stop_line_margin_m or light.progress_m > max_progress_m:
                continue
            if abs(light.lateral_m) > max_lateral_m:
                continue
            if light.heading_rad is not None:
                ref_heading_rad = reference.sample_at_s(light.s_m).heading_rad
                if abs(_wrap_angle(light.heading_rad - ref_heading_rad)) > heading_tolerance_rad:
                    continue
            out.append(light)
        return out

    def to_metadata(
        self,
        *,
        reference: ReferencePath,
        red_light_horizon_m: float,
    ) -> Dict[str, Any]:
        nearest_red = self.nearest_route_relevant_red_light(
            reference=reference,
            max_progress_m=red_light_horizon_m,
        )
        nearest_obstacle = None
        obstacles_ahead = [obs for obs in self.obstacles if obs.progress_m >= 0.0]
        if obstacles_ahead:
            nearest_obstacle = min(obstacles_ahead, key=lambda obs: obs.progress_m)
        return {
            "ego_s_m": self.ego_s_m,
            "traffic_light_candidates": len(self.traffic_lights),
            "obstacle_candidates": len(self.obstacles),
            "nearest_route_relevant_red_light": None
            if nearest_red is None
            else nearest_red.to_metadata(),
            "nearest_obstacle_ahead": None
            if nearest_obstacle is None
            else nearest_obstacle.to_metadata(),
        }


def build_route_scene_context(
    *,
    sensor_packet: SensorPacketV1,
    reference: ReferencePath,
    obstacles: Sequence[Obstacle] = (),
) -> RouteSceneContext:
    ego_pose = sensor_packet.ego_state.pose
    ego_x = float(ego_pose.position_m.x)
    ego_y = float(ego_pose.position_m.y)
    ego_s_m, _, _ = reference.project(ego_x, ego_y)
    ego_heading_rad = reference.sample_at_s(ego_s_m).heading_rad

    traffic_lights = _build_route_scene_traffic_lights(
        raw_entries=sensor_packet.metadata.get("traffic_lights") if sensor_packet.metadata else None,
        reference=reference,
        ego_s_m=ego_s_m,
        ego_x_m=ego_x,
        ego_y_m=ego_y,
        ego_heading_rad=ego_heading_rad,
    )
    obstacle_entries = _build_route_scene_obstacles(
        reference=reference,
        ego_s_m=ego_s_m,
        ego_x_m=ego_x,
        ego_y_m=ego_y,
        ego_heading_rad=ego_heading_rad,
        obstacles=obstacles,
    )
    return RouteSceneContext(
        ego_s_m=ego_s_m,
        traffic_lights=traffic_lights,
        obstacles=obstacle_entries,
    )


def _build_route_scene_traffic_lights(
    *,
    raw_entries: Any,
    reference: ReferencePath,
    ego_s_m: float,
    ego_x_m: float,
    ego_y_m: float,
    ego_heading_rad: float,
) -> List[RouteSceneTrafficLight]:
    if not isinstance(raw_entries, list):
        return []
    out: List[RouteSceneTrafficLight] = []
    for entry in raw_entries:
        if not isinstance(entry, dict):
            continue
        actor_id = _coerce_int(entry.get("actor_id"))
        state = str(entry.get("state", "")).strip().lower()
        for stop_x_m, stop_y_m, heading_rad, source in _iter_stop_line_candidates(entry):
            stop_s_m, stop_lat_m, _ = reference.project(stop_x_m, stop_y_m)
            progress_m = _route_progress_m(
                ego_s_m=ego_s_m,
                ego_x_m=ego_x_m,
                ego_y_m=ego_y_m,
                ego_heading_rad=ego_heading_rad,
                point_x_m=stop_x_m,
                point_y_m=stop_y_m,
                point_s_m=stop_s_m,
            )
            out.append(
                RouteSceneTrafficLight(
                    actor_id=actor_id,
                    state=state,
                    x_m=stop_x_m,
                    y_m=stop_y_m,
                    s_m=stop_s_m,
                    progress_m=progress_m,
                    lateral_m=stop_lat_m,
                    heading_rad=heading_rad,
                    source=source,
                )
            )
    out.sort(key=_cross_actor_sort_key)
    return out


def _build_route_scene_obstacles(
    *,
    reference: ReferencePath,
    ego_s_m: float,
    ego_x_m: float,
    ego_y_m: float,
    ego_heading_rad: float,
    obstacles: Sequence[Obstacle],
) -> List[RouteSceneObstacle]:
    out: List[RouteSceneObstacle] = []
    for obstacle in obstacles:
        obs_s_m, obs_lat_m, _ = reference.project(obstacle.x_m, obstacle.y_m)
        progress_m = _route_progress_m(
            ego_s_m=ego_s_m,
            ego_x_m=ego_x_m,
            ego_y_m=ego_y_m,
            ego_heading_rad=ego_heading_rad,
            point_x_m=obstacle.x_m,
            point_y_m=obstacle.y_m,
            point_s_m=obs_s_m,
        )
        out.append(
            RouteSceneObstacle(
                x_m=obstacle.x_m,
                y_m=obstacle.y_m,
                s_m=obs_s_m,
                progress_m=progress_m,
                lateral_m=obs_lat_m,
                radius_m=obstacle.radius_m,
                vx_mps=obstacle.vx_mps,
                vy_mps=obstacle.vy_mps,
                type_id=obstacle.type_id,
            )
        )
    out.sort(key=lambda obstacle: (obstacle.progress_m, abs(obstacle.lateral_m)))
    return out


def _iter_stop_line_candidates(
    entry: Dict[str, Any],
) -> Sequence[Tuple[float, float, Optional[float], str]]:
    lane_waypoints = entry.get("lane_waypoints_world_m")
    if isinstance(lane_waypoints, list) and lane_waypoints:
        out: List[Tuple[float, float, Optional[float], str]] = []
        for lane_waypoint in lane_waypoints:
            if not isinstance(lane_waypoint, dict):
                continue
            position = lane_waypoint.get("position_m")
            if not isinstance(position, (list, tuple)) or len(position) < 2:
                continue
            stop_x_m = _coerce_float(position[0])
            stop_y_m = _coerce_float(position[1])
            if stop_x_m is None or stop_y_m is None:
                continue
            out.append(
                (
                    stop_x_m,
                    stop_y_m,
                    _coerce_float(lane_waypoint.get("yaw_rad")),
                    "lane_waypoint",
                )
            )
        return out

    stop_point = entry.get("stop_point_world_m")
    if not isinstance(stop_point, (list, tuple)) or len(stop_point) < 2:
        return []
    stop_x_m = _coerce_float(stop_point[0])
    stop_y_m = _coerce_float(stop_point[1])
    if stop_x_m is None or stop_y_m is None:
        return []
    return [(stop_x_m, stop_y_m, None, "legacy_stop_point")]


def _same_actor_sort_key(light: RouteSceneTrafficLight) -> Tuple[float, float, float]:
    forward_progress_m = max(0.0, light.progress_m)
    return (abs(light.lateral_m), forward_progress_m, abs(light.heading_rad or 0.0))


def _cross_actor_sort_key(light: RouteSceneTrafficLight) -> Tuple[float, float, float]:
    return (light.progress_m, abs(light.lateral_m), abs(light.heading_rad or 0.0))


def _coerce_float(value: Any) -> Optional[float]:
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def _coerce_int(value: Any) -> Optional[int]:
    try:
        return int(value)
    except (TypeError, ValueError):
        return None


def _route_progress_m(
    *,
    ego_s_m: float,
    ego_x_m: float,
    ego_y_m: float,
    ego_heading_rad: float,
    point_x_m: float,
    point_y_m: float,
    point_s_m: float,
) -> float:
    progress_m = point_s_m - ego_s_m
    rel_x_m = point_x_m - ego_x_m
    rel_y_m = point_y_m - ego_y_m
    longitudinal_m = (
        rel_x_m * math.cos(ego_heading_rad) + rel_y_m * math.sin(ego_heading_rad)
    )
    if point_s_m <= ego_s_m and longitudinal_m < 0.0:
        return longitudinal_m
    return progress_m


def _wrap_angle(value: float) -> float:
    wrapped = (float(value) + math.pi) % (2.0 * math.pi) - math.pi
    if wrapped <= -math.pi:
        wrapped += 2.0 * math.pi
    return wrapped
