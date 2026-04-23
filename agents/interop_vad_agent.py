from __future__ import annotations

import math
import os
from pathlib import Path
import sys
from typing import Any, Dict, List, Mapping, Optional, Tuple


def _repo_root() -> Path:
    return Path(__file__).resolve().parents[1]


def _ensure_local_import_paths() -> None:
    root = _repo_root()
    search_paths = [
        root / "src",
        root / "third_party" / "Bench2Drive",
        root / "third_party" / "Bench2Drive" / "leaderboard",
        root / "third_party" / "Bench2Drive" / "scenario_runner",
    ]
    for path in search_paths:
        if path.exists() and str(path) not in sys.path:
            sys.path.insert(0, str(path))


_ensure_local_import_paths()

import carla
from leaderboard.autoagents import autonomous_agent
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider

from fsd_interop.bench2drive_artifacts import Bench2DriveArtifactRecorder
from fsd_interop.bench2drive_shell import (
    HeroStateSnapshot,
    default_b2d_sensor_suite,
    parse_shell_agent_config,
    run_b2d_shell_tick,
)
from fsd_interop.driver import Driver, DriverConfig


_STATIC_ENV_NAME_EXCLUDE_PREFIXES: Tuple[str, ...] = ("InstancedFoliageActor",)
_STATIC_ENV_FORWARD_LIMIT_M: float = 40.0
_STATIC_ENV_BEHIND_LIMIT_M: float = -3.0
_STATIC_ENV_LATERAL_LIMIT_M: float = 6.0


def get_entry_point() -> str:
    return "InteropVadAgent"


def _safe_float(value: Any, default: float = 0.0) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError):
        return default
    if not math.isfinite(result):
        return default
    return result


def _vector3(vector: Any) -> Tuple[float, float, float]:
    return (
        _safe_float(getattr(vector, "x", 0.0)),
        _safe_float(getattr(vector, "y", 0.0)),
        _safe_float(getattr(vector, "z", 0.0)),
    )


def _is_obstacle_actor(actor: Any) -> bool:
    type_id = str(getattr(actor, "type_id", ""))
    # Exclude only known non-obstacle classes; allow physical actors by default.
    excluded_prefixes = ("sensor.", "controller.", "traffic.")
    return bool(type_id) and type_id != "spectator" and not type_id.startswith(excluded_prefixes)


def _traffic_light_state_name(value: Any) -> str:
    if value is None:
        return "Unknown"
    name = getattr(value, "name", None)
    if name:
        return str(name).title()
    text = str(value)
    if "." in text:
        text = text.rsplit(".", 1)[-1]
    return text.title()


def _traffic_light_trigger_offsets(extent_x_m: float) -> List[float]:
    max_offset_m = 0.9 * abs(_safe_float(extent_x_m))
    if max_offset_m <= 1e-6:
        return [0.0]
    offsets: List[float] = []
    current_m = -max_offset_m
    while current_m < max_offset_m:
        offsets.append(current_m)
        current_m += 1.0
    if not offsets or abs(offsets[-1] - max_offset_m) > 1e-6:
        offsets.append(max_offset_m)
    return offsets


class InteropVadAgent(autonomous_agent.AutonomousAgent):
    def setup(self, path_to_conf_file: str) -> None:
        self.track = autonomous_agent.Track.SENSORS
        self._config = parse_shell_agent_config(path_to_conf_file)
        target_speed_mps = _safe_float(os.environ.get("FSD_HEURISTIC_TARGET_SPEED_MPS"), 8.0)
        self._planner = Driver(DriverConfig(default_target_speed_mps=target_speed_mps))
        self._sensor_layout = default_b2d_sensor_suite()
        self._step_index = 0
        self._obstacle_detection_range_m = _safe_float(
            os.environ.get("FSD_SHELL_OBSTACLE_DETECTION_RANGE_M"),
            60.0,
        )
        self._static_env_objects: Optional[List[Any]] = None
        base_dir = os.environ.get("FSD_SHELL_SAVE_PATH")
        self._recorder = Bench2DriveArtifactRecorder(
            base_dir=base_dir,
            run_name=self._config.save_name,
            agent_name=self._config.runtime_name,
        )

    def sensors(self) -> List[Dict[str, Any]]:
        return list(self._sensor_layout)

    def run_step(self, input_data: Mapping[str, Any], timestamp: float) -> carla.VehicleControl:
        hero_state = self._build_hero_state()
        actor_snapshots, actor_snapshot_debug = self._snapshot_world_actors(
            hero_state.position_m,
            hero_yaw_rad=hero_state.yaw_rad,
        )
        traffic_light_snapshots = self._snapshot_world_traffic_lights(hero_state.position_m)
        tick = run_b2d_shell_tick(
            planner=self._planner,
            input_data=input_data,
            timestamp_s=float(timestamp),
            step_index=self._step_index,
            hero_state=hero_state,
            global_plan_world_coord=self._global_plan_world_coord or [],
            sensor_layout=self._sensor_layout,
            bridge_context={
                "actors": actor_snapshots,
                "actor_snapshot_debug": actor_snapshot_debug,
                "traffic_lights": traffic_light_snapshots,
            },
        )
        tick_payload = tick.to_dict()
        tick_payload["agent_runtime"] = {
            "runtime_name": self._config.runtime_name,
            "step_index": self._step_index,
            "actors_seen": len(actor_snapshots),
            "traffic_lights_seen": len(traffic_light_snapshots),
            "actor_snapshot_debug": actor_snapshot_debug,
        }
        self._recorder.record_step(step_index=self._step_index, tick_payload=tick_payload)
        self._step_index += 1
        return self._build_control(tick.control)

    def destroy(self) -> None:
        self._recorder.close()

    def _build_hero_state(self) -> HeroStateSnapshot:
        self.get_hero()
        hero_actor = self.hero_actor
        transform = hero_actor.get_transform()
        velocity = hero_actor.get_velocity()
        acceleration = hero_actor.get_acceleration()
        angular_velocity = hero_actor.get_angular_velocity()
        control = hero_actor.get_control() if hasattr(hero_actor, "get_control") else None
        speed_mps = math.hypot(_safe_float(getattr(velocity, "x", 0.0)),
                               _safe_float(getattr(velocity, "y", 0.0)))
        return HeroStateSnapshot(
            position_m=(
                _safe_float(transform.location.x),
                _safe_float(transform.location.y),
                _safe_float(transform.location.z),
            ),
            yaw_rad=math.radians(_safe_float(transform.rotation.yaw)),
            speed_mps=speed_mps,
            linear_acceleration_mps2=_vector3(acceleration),
            angular_velocity_radps=tuple(math.radians(value) for value in _vector3(angular_velocity)),
            steering_angle_rad=_safe_float(getattr(control, "steer", 0.0)),
            throttle_pct=_safe_float(getattr(control, "throttle", 0.0)),
            brake_pct=_safe_float(getattr(control, "brake", 0.0)),
            gear=str(getattr(control, "gear", "D")) if control is not None else "D",
        )

    def _snapshot_world_actors(
        self,
        hero_position_m: Tuple[float, float, float],
        *,
        hero_yaw_rad: float = 0.0,
    ) -> Tuple[List[Dict[str, object]], Dict[str, Any]]:
        world = CarlaDataProvider.get_world()
        hero_actor = self.hero_actor
        hero_id = getattr(hero_actor, "id", None)
        max_distance_sq = self._obstacle_detection_range_m * self._obstacle_detection_range_m
        actor_snapshots: List[Dict[str, object]] = []

        counts = {
            "total": 0,
            "skipped_hero_id": 0,
            "skipped_filter": 0,
            "skipped_role_hero": 0,
            "skipped_no_bbox": 0,
            "skipped_distance": 0,
            "kept": 0,
        }
        by_prefix: Dict[str, Dict[str, int]] = {}

        def _bump(prefix: str, key: str) -> None:
            bucket = by_prefix.setdefault(
                prefix,
                {"seen": 0, "kept": 0, "skipped_no_bbox": 0, "skipped_distance": 0},
            )
            bucket[key] = bucket.get(key, 0) + 1

        for actor in world.get_actors():
            counts["total"] += 1
            type_id = str(getattr(actor, "type_id", ""))
            prefix = type_id.split(".", 1)[0] if "." in type_id else (type_id or "unknown")
            _bump(prefix, "seen")

            if getattr(actor, "id", None) == hero_id:
                counts["skipped_hero_id"] += 1
                continue
            if not _is_obstacle_actor(actor):
                counts["skipped_filter"] += 1
                continue

            attributes = getattr(actor, "attributes", {})
            if isinstance(attributes, Mapping) and attributes.get("role_name") == "hero":
                counts["skipped_role_hero"] += 1
                continue

            bounding_box = getattr(actor, "bounding_box", None)
            if bounding_box is None:
                counts["skipped_no_bbox"] += 1
                _bump(prefix, "skipped_no_bbox")
                continue

            transform = actor.get_transform()
            location = transform.transform(bounding_box.location)
            dx = _safe_float(location.x) - hero_position_m[0]
            dy = _safe_float(location.y) - hero_position_m[1]
            if dx * dx + dy * dy > max_distance_sq:
                counts["skipped_distance"] += 1
                _bump(prefix, "skipped_distance")
                continue

            velocity = actor.get_velocity()
            extent = bounding_box.extent
            actor_snapshots.append(
                {
                    "actor_id": int(getattr(actor, "id", -1)),
                    "type_id": type_id,
                    "position_m": [
                        _safe_float(location.x),
                        _safe_float(location.y),
                        _safe_float(location.z),
                    ],
                    "velocity_mps": list(_vector3(velocity)),
                    "extent_m": [
                        abs(_safe_float(extent.x, 1.0)),
                        abs(_safe_float(extent.y, 1.0)),
                        abs(_safe_float(extent.z, 1.0)),
                    ],
                }
            )
            counts["kept"] += 1
            _bump(prefix, "kept")

        self._extend_with_static_environment_objects(
            hero_position_m=hero_position_m,
            hero_yaw_rad=hero_yaw_rad,
            max_distance_sq=max_distance_sq,
            actor_snapshots=actor_snapshots,
            counts=counts,
            bump=_bump,
        )

        debug = {"counts": counts, "by_prefix": by_prefix}
        return actor_snapshots, debug

    def _extend_with_static_environment_objects(
        self,
        *,
        hero_position_m: Tuple[float, float, float],
        hero_yaw_rad: float,
        max_distance_sq: float,
        actor_snapshots: List[Dict[str, object]],
        counts: Dict[str, int],
        bump: Any,
    ) -> None:
        env_objects = self._fetch_static_environment_objects()
        prefix = "environment_object"
        cos_yaw = math.cos(hero_yaw_rad)
        sin_yaw = math.sin(hero_yaw_rad)
        for env_object in env_objects:
            counts["total"] += 1
            bump(prefix, "seen")

            name = str(getattr(env_object, "name", ""))
            if name.startswith(_STATIC_ENV_NAME_EXCLUDE_PREFIXES):
                counts["skipped_filter"] += 1
                bump(prefix, "skipped_filter")
                continue

            bounding_box = getattr(env_object, "bounding_box", None)
            if bounding_box is None:
                counts["skipped_no_bbox"] += 1
                bump(prefix, "skipped_no_bbox")
                continue

            location = getattr(bounding_box, "location", None)
            if location is None:
                counts["skipped_no_bbox"] += 1
                bump(prefix, "skipped_no_bbox")
                continue

            dx = _safe_float(getattr(location, "x", 0.0)) - hero_position_m[0]
            dy = _safe_float(getattr(location, "y", 0.0)) - hero_position_m[1]
            if dx * dx + dy * dy > max_distance_sq:
                counts["skipped_distance"] += 1
                bump(prefix, "skipped_distance")
                continue

            ego_forward_m = dx * cos_yaw + dy * sin_yaw
            ego_lateral_m = -dx * sin_yaw + dy * cos_yaw
            if (
                ego_forward_m < _STATIC_ENV_BEHIND_LIMIT_M
                or ego_forward_m > _STATIC_ENV_FORWARD_LIMIT_M
                or abs(ego_lateral_m) > _STATIC_ENV_LATERAL_LIMIT_M
            ):
                counts["skipped_off_corridor"] = counts.get("skipped_off_corridor", 0) + 1
                bump(prefix, "skipped_off_corridor")
                continue

            extent = getattr(bounding_box, "extent", None)
            extent_x = abs(_safe_float(getattr(extent, "x", 0.5), 0.5))
            extent_y = abs(_safe_float(getattr(extent, "y", 0.5), 0.5))
            extent_z = abs(_safe_float(getattr(extent, "z", 0.5), 0.5))
            actor_snapshots.append(
                {
                    "actor_id": int(_safe_float(getattr(env_object, "id", -1), -1)),
                    "type_id": "environment_object.static",
                    "env_object_name": name,
                    "position_m": [
                        _safe_float(getattr(location, "x", 0.0)),
                        _safe_float(getattr(location, "y", 0.0)),
                        _safe_float(getattr(location, "z", 0.0)),
                    ],
                    "velocity_mps": [0.0, 0.0, 0.0],
                    "extent_m": [extent_x, extent_y, extent_z],
                }
            )
            counts["kept"] += 1
            bump(prefix, "kept")

    def _fetch_static_environment_objects(self) -> List[Any]:
        if self._static_env_objects is not None:
            return self._static_env_objects
        world = CarlaDataProvider.get_world()
        fetched: List[Any] = []
        label = getattr(getattr(carla, "CityObjectLabel", None), "Static", None)
        getter = getattr(world, "get_environment_objects", None)
        if label is not None and callable(getter):
            try:
                fetched = list(getter(label))
            except Exception:
                fetched = []
        self._static_env_objects = fetched
        return fetched

    def _snapshot_world_traffic_lights(
        self,
        hero_position_m: Tuple[float, float, float],
    ) -> List[Dict[str, object]]:
        world = CarlaDataProvider.get_world()
        max_distance_sq = self._obstacle_detection_range_m * self._obstacle_detection_range_m
        traffic_light_snapshots: List[Dict[str, object]] = []

        for actor in world.get_actors():
            if str(getattr(actor, "type_id", "")) != "traffic.traffic_light":
                continue

            lane_waypoints = self._traffic_light_lane_waypoints(actor)
            stop_location = self._traffic_light_stop_location(actor, hero_position_m, lane_waypoints)
            dx = _safe_float(stop_location.x) - hero_position_m[0]
            dy = _safe_float(stop_location.y) - hero_position_m[1]
            if dx * dx + dy * dy > max_distance_sq:
                continue

            state = getattr(actor, "get_state", lambda: getattr(actor, "state", None))()
            snapshot = {
                "actor_id": int(getattr(actor, "id", -1)),
                "type_id": str(getattr(actor, "type_id", "")),
                "state": _traffic_light_state_name(state),
                "stop_point_m": [
                    _safe_float(stop_location.x),
                    _safe_float(stop_location.y),
                    _safe_float(stop_location.z),
                ],
            }
            if lane_waypoints:
                snapshot["lane_waypoints_m"] = [
                    {
                        "position_m": [
                            _safe_float(waypoint.transform.location.x),
                            _safe_float(waypoint.transform.location.y),
                            _safe_float(waypoint.transform.location.z),
                        ],
                        "yaw_rad": math.radians(
                            _safe_float(getattr(waypoint.transform.rotation, "yaw", 0.0))
                        ),
                    }
                    for waypoint in lane_waypoints
                ]
            traffic_light_snapshots.append(snapshot)

        return traffic_light_snapshots

    def _traffic_light_stop_location(
        self,
        actor: Any,
        hero_position_m: Tuple[float, float, float],
        lane_waypoints: Optional[List[Any]] = None,
    ) -> Any:
        if lane_waypoints:
            best_waypoint = min(
                lane_waypoints,
                key=lambda waypoint: (
                    _safe_float(getattr(waypoint.transform.location, "x", 0.0)) - hero_position_m[0]
                ) ** 2
                + (
                    _safe_float(getattr(waypoint.transform.location, "y", 0.0)) - hero_position_m[1]
                ) ** 2,
            )
            return best_waypoint.transform.location

        if hasattr(actor, "get_stop_waypoints"):
            try:
                stop_waypoints = actor.get_stop_waypoints()
            except Exception:
                stop_waypoints = None
            if stop_waypoints:
                best_waypoint = min(
                    stop_waypoints,
                    key=lambda waypoint: (
                        _safe_float(getattr(waypoint.transform.location, "x", 0.0)) - hero_position_m[0]
                    ) ** 2
                    + (
                        _safe_float(getattr(waypoint.transform.location, "y", 0.0)) - hero_position_m[1]
                    ) ** 2,
                )
                return best_waypoint.transform.location

        transform = actor.get_transform()
        trigger_volume = getattr(actor, "trigger_volume", None)
        if trigger_volume is not None and hasattr(transform, "transform"):
            return transform.transform(trigger_volume.location)
        return transform.location

    def _traffic_light_lane_waypoints(self, actor: Any) -> List[Any]:
        carla_map = CarlaDataProvider.get_map()
        trigger_volume = getattr(actor, "trigger_volume", None)
        if carla_map is None or trigger_volume is None:
            return []

        transform = actor.get_transform()
        trigger_location = getattr(trigger_volume, "location", None)
        extent = getattr(trigger_volume, "extent", None)
        if trigger_location is None or extent is None:
            return []

        initial_waypoints: List[Any] = []
        for offset_x_m in _traffic_light_trigger_offsets(_safe_float(getattr(extent, "x", 0.0))):
            sample_location = transform.transform(
                carla.Location(
                    x=_safe_float(getattr(trigger_location, "x", 0.0)) + offset_x_m,
                    y=_safe_float(getattr(trigger_location, "y", 0.0)),
                    z=_safe_float(getattr(trigger_location, "z", 0.0))
                    + abs(_safe_float(getattr(extent, "z", 0.0))),
                )
            )
            waypoint = carla_map.get_waypoint(sample_location)
            if waypoint is None:
                continue
            if (
                not initial_waypoints
                or initial_waypoints[-1].road_id != waypoint.road_id
                or initial_waypoints[-1].lane_id != waypoint.lane_id
            ):
                initial_waypoints.append(waypoint)

        lane_waypoints: List[Any] = []
        for waypoint in initial_waypoints:
            current_waypoint = waypoint
            while current_waypoint is not None and not getattr(current_waypoint, "is_intersection", False):
                next_waypoints = current_waypoint.next(0.5) if hasattr(current_waypoint, "next") else []
                next_waypoint = next_waypoints[0] if next_waypoints else None
                if next_waypoint is None or getattr(next_waypoint, "is_intersection", False):
                    break
                current_waypoint = next_waypoint
            lane_waypoints.append(current_waypoint)

        return lane_waypoints

    def _build_control(self, control_dict: Mapping[str, Any]) -> carla.VehicleControl:
        control = carla.VehicleControl()
        control.steer = _safe_float(control_dict.get("steer"))
        control.throttle = _safe_float(control_dict.get("throttle"))
        control.brake = _safe_float(control_dict.get("brake"))
        control.hand_brake = bool(control_dict.get("hand_brake", False))
        control.reverse = bool(control_dict.get("reverse", False))
        control.manual_gear_shift = False
        return control
