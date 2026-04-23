from dataclasses import dataclass, field
import math
from typing import Any, Dict, Iterable, List, Mapping, Optional, Tuple

from .schemas import (
    ActionCmdV1,
    CANBusSample,
    EgoState,
    IMUSample,
    ImageSensorRef,
    Pose3D,
    RouteWaypoint,
    Rotation3,
    SensorPacketV1,
    Vector3,
)


def _copy_metadata(data: Optional[Mapping[str, Any]]) -> Dict[str, Any]:
    return dict(data or {})


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, float(value)))


def _to_float(value: Any, default: float = 0.0) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError):
        return default
    if not math.isfinite(result):
        return default
    return result


def _world_to_ego_xy(
    *,
    x_m: float,
    y_m: float,
    ego_x_m: float,
    ego_y_m: float,
    ego_yaw_rad: float,
) -> Tuple[float, float]:
    dx = x_m - ego_x_m
    dy = y_m - ego_y_m
    cos_yaw = math.cos(ego_yaw_rad)
    sin_yaw = math.sin(ego_yaw_rad)
    return (
        dx * cos_yaw + dy * sin_yaw,
        -dx * sin_yaw + dy * cos_yaw,
    )


def _world_to_ego_velocity_xy(
    *,
    vx_mps: float,
    vy_mps: float,
    ego_yaw_rad: float,
) -> Tuple[float, float]:
    cos_yaw = math.cos(ego_yaw_rad)
    sin_yaw = math.sin(ego_yaw_rad)
    return (
        vx_mps * cos_yaw + vy_mps * sin_yaw,
        -vx_mps * sin_yaw + vy_mps * cos_yaw,
    )


def _vector3_from_value(
    value: Any,
    *,
    default: Tuple[float, float, float],
) -> Tuple[float, float, float]:
    if isinstance(value, Mapping):
        return (
            _to_float(value.get("x_m", value.get("x", default[0])), default[0]),
            _to_float(value.get("y_m", value.get("y", default[1])), default[1]),
            _to_float(value.get("z_m", value.get("z", default[2])), default[2]),
        )
    if isinstance(value, (list, tuple)) and len(value) >= 3:
        return (
            _to_float(value[0], default[0]),
            _to_float(value[1], default[1]),
            _to_float(value[2], default[2]),
        )
    if isinstance(value, (list, tuple)) and len(value) >= 2:
        return (
            _to_float(value[0], default[0]),
            _to_float(value[1], default[1]),
            default[2],
        )
    return default


@dataclass(frozen=True)
class Bench2DriveImageSample:
    sensor_id: str
    camera_frame: str
    uri: str
    width_px: int
    height_px: int
    intrinsics: Dict[str, Any] = field(default_factory=dict)
    extrinsics: Dict[str, Any] = field(default_factory=dict)

    def to_image_ref(self) -> ImageSensorRef:
        return ImageSensorRef(
            sensor_id=self.sensor_id,
            camera_frame=self.camera_frame,
            uri=self.uri,
            width_px=self.width_px,
            height_px=self.height_px,
            intrinsics=_copy_metadata(self.intrinsics),
            extrinsics=_copy_metadata(self.extrinsics),
        )


@dataclass(frozen=True)
class Bench2DriveRouteSample:
    waypoint_id: str
    position_m: Tuple[float, float, float]
    yaw_rad: float
    lane_id: Optional[str] = None
    speed_limit_mps: Optional[float] = None

    def to_route_waypoint(self) -> RouteWaypoint:
        return RouteWaypoint(
            waypoint_id=self.waypoint_id,
            pose=Pose3D(
                position_m=Vector3(
                    x=float(self.position_m[0]),
                    y=float(self.position_m[1]),
                    z=float(self.position_m[2]),
                ),
                rotation=Rotation3(roll_rad=0.0, pitch_rad=0.0, yaw_rad=float(self.yaw_rad)),
            ),
            lane_id=self.lane_id,
            speed_limit_mps=self.speed_limit_mps,
        )


@dataclass(frozen=True)
class Bench2DriveObservation:
    timestamp_s: float
    sequence_id: str
    ego_position_m: Tuple[float, float, float]
    yaw_rad: float
    speed_mps: float
    linear_acceleration_mps2: Tuple[float, float, float]
    angular_velocity_radps: Tuple[float, float, float]
    images: List[Bench2DriveImageSample] = field(default_factory=list)
    route: List[Bench2DriveRouteSample] = field(default_factory=list)
    frame: str = "ego"
    steering_angle_rad: float = 0.0
    throttle_pct: float = 0.0
    brake_pct: float = 0.0
    gear: str = "D"
    wheel_speed_mps: List[float] = field(default_factory=list)
    metadata: Dict[str, Any] = field(default_factory=dict)


def _build_obstacles_from_actor_snapshots(
    observation: Bench2DriveObservation,
    actor_snapshots: Iterable[Mapping[str, Any]],
) -> List[Dict[str, float]]:
    obstacles: List[Dict[str, float]] = []
    ego_x_m = _to_float(observation.ego_position_m[0])
    ego_y_m = _to_float(observation.ego_position_m[1])
    ego_yaw_rad = _to_float(observation.yaw_rad)

    for snapshot in actor_snapshots:
        if not isinstance(snapshot, Mapping) or snapshot.get("is_hero"):
            continue

        position = _vector3_from_value(snapshot.get("position_m"), default=(math.nan, math.nan, 0.0))
        if not math.isfinite(position[0]) or not math.isfinite(position[1]):
            continue

        velocity = _vector3_from_value(snapshot.get("velocity_mps"), default=(0.0, 0.0, 0.0))
        extent = _vector3_from_value(snapshot.get("extent_m"), default=(1.0, 1.0, 1.0))

        x_m, y_m = _world_to_ego_xy(
            x_m=position[0],
            y_m=position[1],
            ego_x_m=ego_x_m,
            ego_y_m=ego_y_m,
            ego_yaw_rad=ego_yaw_rad,
        )
        vx_mps, vy_mps = _world_to_ego_velocity_xy(
            vx_mps=velocity[0],
            vy_mps=velocity[1],
            ego_yaw_rad=ego_yaw_rad,
        )

        radius_m = max(0.5, math.hypot(abs(extent[0]), abs(extent[1])))
        obstacle = {
            "x_m": x_m,
            "y_m": y_m,
            "radius_m": radius_m,
            "vx_mps": vx_mps,
            "vy_mps": vy_mps,
        }
        if "actor_id" in snapshot:
            obstacle["actor_id"] = snapshot["actor_id"]
        if "type_id" in snapshot:
            obstacle["type_id"] = snapshot["type_id"]
        obstacles.append(obstacle)

    return obstacles


def _build_traffic_lights_from_snapshots(
    observation: Bench2DriveObservation,
    traffic_light_snapshots: Iterable[Mapping[str, Any]],
) -> List[Dict[str, Any]]:
    traffic_lights: List[Dict[str, Any]] = []
    ego_x_m = _to_float(observation.ego_position_m[0])
    ego_y_m = _to_float(observation.ego_position_m[1])
    ego_yaw_rad = _to_float(observation.yaw_rad)

    for snapshot in traffic_light_snapshots:
        if not isinstance(snapshot, Mapping):
            continue
        stop_point = _vector3_from_value(
            snapshot.get("stop_point_m"),
            default=(math.nan, math.nan, 0.0),
        )
        if not math.isfinite(stop_point[0]) or not math.isfinite(stop_point[1]):
            continue

        x_m, y_m = _world_to_ego_xy(
            x_m=stop_point[0],
            y_m=stop_point[1],
            ego_x_m=ego_x_m,
            ego_y_m=ego_y_m,
            ego_yaw_rad=ego_yaw_rad,
        )
        traffic_light = {
            "state": str(snapshot.get("state", "")),
            "x_m": x_m,
            "y_m": y_m,
            "distance_m": math.hypot(x_m, y_m),
            "stop_point_world_m": [stop_point[0], stop_point[1], stop_point[2]],
        }
        lane_waypoints = snapshot.get("lane_waypoints_m")
        if isinstance(lane_waypoints, list):
            traffic_light["lane_waypoints_world_m"] = []
            for lane_waypoint in lane_waypoints:
                if not isinstance(lane_waypoint, Mapping):
                    continue
                waypoint_position = _vector3_from_value(
                    lane_waypoint.get("position_m"),
                    default=(math.nan, math.nan, 0.0),
                )
                if not math.isfinite(waypoint_position[0]) or not math.isfinite(waypoint_position[1]):
                    continue
                traffic_light["lane_waypoints_world_m"].append(
                    {
                        "position_m": [
                            waypoint_position[0],
                            waypoint_position[1],
                            waypoint_position[2],
                        ],
                        "yaw_rad": _to_float(lane_waypoint.get("yaw_rad"), 0.0),
                    }
                )
        if "actor_id" in snapshot:
            traffic_light["actor_id"] = snapshot["actor_id"]
        if "type_id" in snapshot:
            traffic_light["type_id"] = snapshot["type_id"]
        traffic_lights.append(traffic_light)

    return traffic_lights


def build_sensor_packet_from_b2d(
    observation: Bench2DriveObservation,
    *,
    bridge_context: Optional[Mapping[str, Any]] = None,
) -> SensorPacketV1:
    metadata = _copy_metadata(observation.metadata)
    metadata.setdefault("source", "bench2drive")
    metadata["adapter"] = "bench2drive_sensor_packet_v1"
    metadata["velocity_model"] = "forward_speed_only"

    actor_snapshots = (bridge_context or {}).get("actors")
    if isinstance(actor_snapshots, list):
        metadata["obstacles"] = _build_obstacles_from_actor_snapshots(observation, actor_snapshots)
    actor_snapshot_debug = (bridge_context or {}).get("actor_snapshot_debug")
    if isinstance(actor_snapshot_debug, Mapping):
        metadata["actor_snapshot_debug"] = dict(actor_snapshot_debug)
    traffic_light_snapshots = (bridge_context or {}).get("traffic_lights")
    if isinstance(traffic_light_snapshots, list):
        metadata["traffic_lights"] = _build_traffic_lights_from_snapshots(
            observation,
            traffic_light_snapshots,
        )

    ego_position = Vector3(
        x=float(observation.ego_position_m[0]),
        y=float(observation.ego_position_m[1]),
        z=float(observation.ego_position_m[2]),
    )
    ego_pose = Pose3D(
        position_m=ego_position,
        rotation=Rotation3(roll_rad=0.0, pitch_rad=0.0, yaw_rad=float(observation.yaw_rad)),
    )

    ego_state = EgoState(
        pose=ego_pose,
        speed_mps=float(observation.speed_mps),
        linear_velocity_mps=Vector3(x=float(observation.speed_mps), y=0.0, z=0.0),
        linear_acceleration_mps2=Vector3(
            x=float(observation.linear_acceleration_mps2[0]),
            y=float(observation.linear_acceleration_mps2[1]),
            z=float(observation.linear_acceleration_mps2[2]),
        ),
        angular_velocity_radps=Vector3(
            x=float(observation.angular_velocity_radps[0]),
            y=float(observation.angular_velocity_radps[1]),
            z=float(observation.angular_velocity_radps[2]),
        ),
    )

    imu = IMUSample(
        linear_acceleration_mps2=ego_state.linear_acceleration_mps2,
        angular_velocity_radps=ego_state.angular_velocity_radps,
    )

    wheel_speed = [float(value) for value in observation.wheel_speed_mps]
    if not wheel_speed:
        wheel_speed = [float(observation.speed_mps)] * 4

    can_bus = CANBusSample(
        steering_angle_rad=float(observation.steering_angle_rad),
        throttle_pct=_clamp(observation.throttle_pct, 0.0, 1.0),
        brake_pct=_clamp(observation.brake_pct, 0.0, 1.0),
        gear=str(observation.gear),
        wheel_speed_mps=wheel_speed,
    )

    return SensorPacketV1(
        timestamp_ns=int(float(observation.timestamp_s) * 1_000_000_000),
        sequence_id=observation.sequence_id,
        frame=observation.frame,
        ego_state=ego_state,
        imu=imu,
        can_bus=can_bus,
        image_refs=[image.to_image_ref() for image in observation.images],
        route=[point.to_route_waypoint() for point in observation.route],
        metadata=metadata,
    )


def build_b2d_control_dict(action_cmd: ActionCmdV1) -> Dict[str, Any]:
    return {
        "throttle": _clamp(action_cmd.throttle, 0.0, 1.0),
        "brake": _clamp(action_cmd.brake, 0.0, 1.0),
        "steer": _clamp(action_cmd.steer, -1.0, 1.0),
        "hand_brake": bool(action_cmd.hand_brake),
        "reverse": bool(action_cmd.reverse),
    }
