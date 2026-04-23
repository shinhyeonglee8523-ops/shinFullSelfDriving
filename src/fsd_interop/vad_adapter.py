from dataclasses import asdict, dataclass, field
import math
from typing import Any, Dict, List, Mapping, Optional

from .schemas import ActionCmdV1, RouteWaypoint, SensorPacketV1


def _copy_metadata(data: Optional[Mapping[str, Any]]) -> Dict[str, Any]:
    return dict(data or {})


def _clamp(value: Any, low: float, high: float, default: float = 0.0) -> float:
    try:
        numeric = float(value)
    except (TypeError, ValueError):
        numeric = default
    return max(low, min(high, numeric))


def _read_nested(mapping: Mapping[str, Any], *keys: str) -> Any:
    current: Any = mapping
    for key in keys:
        if not isinstance(current, Mapping) or key not in current:
            return None
        current = current[key]
    return current


def _normalize_mode(raw_mode: Any) -> str:
    text = str(raw_mode or "baseline_vad").strip().lower().replace(" ", "_")
    aliases = {
        "follow_lane": "lane_follow",
        "keep_lane": "lane_follow",
        "lanefollow": "lane_follow",
        "lc_left": "lane_change_left",
        "lc_right": "lane_change_right",
    }
    return aliases.get(text, text or "baseline_vad")


def _wrap_angle_rad(value: float) -> float:
    wrapped = (float(value) + math.pi) % (2.0 * math.pi) - math.pi
    if wrapped <= -math.pi:
        return wrapped + (2.0 * math.pi)
    return wrapped


def _relative_route_point(ego_yaw_rad: float, ego_x_m: float, ego_y_m: float, waypoint: RouteWaypoint) -> "VadRoutePoint":
    dx = waypoint.pose.position_m.x - ego_x_m
    dy = waypoint.pose.position_m.y - ego_y_m
    cos_yaw = math.cos(ego_yaw_rad)
    sin_yaw = math.sin(ego_yaw_rad)
    x_ego = (cos_yaw * dx) + (sin_yaw * dy)
    y_ego = (-sin_yaw * dx) + (cos_yaw * dy)
    heading_rad = _wrap_angle_rad(waypoint.pose.rotation.yaw_rad - ego_yaw_rad)
    return VadRoutePoint(
        waypoint_id=waypoint.waypoint_id,
        x_m=x_ego,
        y_m=y_ego,
        heading_rad=heading_rad,
        speed_limit_mps=waypoint.speed_limit_mps,
        lane_id=waypoint.lane_id,
    )


@dataclass(frozen=True)
class VadCameraInput:
    sensor_id: str
    camera_frame: str
    uri: str
    width_px: int
    height_px: int
    intrinsics: Dict[str, Any] = field(default_factory=dict)
    extrinsics: Dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


@dataclass(frozen=True)
class VadRoutePoint:
    waypoint_id: str
    x_m: float
    y_m: float
    heading_rad: float
    speed_limit_mps: Optional[float] = None
    lane_id: Optional[str] = None

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


@dataclass(frozen=True)
class VadRuntimeInput:
    sequence_id: str
    timestamp_ns: int
    frame: str
    ego: Dict[str, Any]
    imu: Dict[str, Any]
    can_bus: Dict[str, Any]
    cameras: List[VadCameraInput]
    route_ego: List[VadRoutePoint]
    metadata: Dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "sequence_id": self.sequence_id,
            "timestamp_ns": self.timestamp_ns,
            "frame": self.frame,
            "ego": dict(self.ego),
            "imu": dict(self.imu),
            "can_bus": dict(self.can_bus),
            "cameras": [camera.to_dict() for camera in self.cameras],
            "route_ego": [point.to_dict() for point in self.route_ego],
            "metadata": _copy_metadata(self.metadata),
        }


def build_vad_runtime_input(
    sensor_packet: SensorPacketV1,
    *,
    max_route_points: int = 20,
) -> VadRuntimeInput:
    ego_pose = sensor_packet.ego_state.pose
    ego_yaw = ego_pose.rotation.yaw_rad
    ego_position = ego_pose.position_m

    route_points = [
        _relative_route_point(ego_yaw, ego_position.x, ego_position.y, waypoint)
        for waypoint in sensor_packet.route[:max_route_points]
    ]

    cameras = [
        VadCameraInput(
            sensor_id=image.sensor_id,
            camera_frame=image.camera_frame,
            uri=image.uri,
            width_px=image.width_px,
            height_px=image.height_px,
            intrinsics=_copy_metadata(image.intrinsics),
            extrinsics=_copy_metadata(image.extrinsics),
        )
        for image in sensor_packet.image_refs
    ]

    ego = {
        "x_m": ego_position.x,
        "y_m": ego_position.y,
        "z_m": ego_position.z,
        "yaw_rad": ego_yaw,
        "speed_mps": sensor_packet.ego_state.speed_mps,
        "linear_velocity_mps": sensor_packet.ego_state.linear_velocity_mps.to_dict(),
        "linear_acceleration_mps2": sensor_packet.ego_state.linear_acceleration_mps2.to_dict(),
        "angular_velocity_radps": sensor_packet.ego_state.angular_velocity_radps.to_dict(),
    }

    metadata = _copy_metadata(sensor_packet.metadata)
    metadata["adapter"] = "vad_runtime_input_v1"

    return VadRuntimeInput(
        sequence_id=sensor_packet.sequence_id,
        timestamp_ns=sensor_packet.timestamp_ns,
        frame=sensor_packet.frame,
        ego=ego,
        imu=sensor_packet.imu.to_dict(),
        can_bus=sensor_packet.can_bus.to_dict(),
        cameras=cameras,
        route_ego=route_points,
        metadata=metadata,
    )


def summarize_vad_output(
    vad_output: Mapping[str, Any],
    *,
    max_trajectory_points: int = 8,
) -> Dict[str, Any]:
    trajectory = _read_nested(vad_output, "predictions", "ego_trajectory")
    if trajectory is None:
        trajectory = vad_output.get("ego_trajectory", [])
    clipped_trajectory = list(trajectory or [])[:max_trajectory_points]

    hazards = vad_output.get("hazards")
    if not isinstance(hazards, Mapping):
        hazards = {}

    selected_plan_id = vad_output.get("selected_plan_id")
    confidence = vad_output.get("confidence")
    if confidence is None:
        confidence = _read_nested(vad_output, "planner", "confidence")

    target_speed_mps = vad_output.get("target_speed_mps")
    if target_speed_mps is None:
        target_speed_mps = vad_output.get("target_velocity_mps")
    if target_speed_mps is None:
        target_speed_mps = vad_output.get("target_speed")
    route_progress = vad_output.get("route_progress")
    progress_assist = vad_output.get("progress_assist")
    if not isinstance(progress_assist, Mapping):
        progress_assist = None

    summary = {
        "adapter": "vad_output_summary_v1",
        "mode": _normalize_mode(
            vad_output.get("mode") or vad_output.get("command") or vad_output.get("decision")
        ),
        "confidence": None if confidence is None else float(confidence),
        "selected_plan_id": selected_plan_id,
        "target_speed_mps": None if target_speed_mps is None else float(target_speed_mps),
        "trajectory": clipped_trajectory,
        "hazards": dict(hazards),
    }
    if route_progress is not None:
        summary["route_progress"] = float(route_progress)
    if progress_assist is not None:
        summary["progress_assist"] = dict(progress_assist)
    return summary


def map_vad_output_to_action(
    vad_output: Mapping[str, Any],
    *,
    timestamp_ns: int,
    sequence_id: str,
    default_mode: str = "baseline_vad",
) -> ActionCmdV1:
    control = vad_output.get("control")
    if not isinstance(control, Mapping):
        control = {}

    throttle = control.get("throttle", vad_output.get("throttle"))
    brake = control.get("brake", vad_output.get("brake"))
    steer = control.get("steer", vad_output.get("steering"))

    target_speed_mps = vad_output.get("target_speed_mps")
    if target_speed_mps is None:
        target_speed_mps = vad_output.get("target_velocity_mps")
    if target_speed_mps is None:
        target_speed_mps = vad_output.get("target_speed")

    mode = _normalize_mode(
        vad_output.get("mode")
        or vad_output.get("command")
        or vad_output.get("decision")
        or default_mode
    )

    summary = summarize_vad_output(vad_output)
    metadata = {
        "source": "vad",
        "planner_summary": summary,
    }
    route_progress = vad_output.get("route_progress")
    if route_progress is not None:
        metadata["route_progress"] = float(route_progress)

    return ActionCmdV1(
        timestamp_ns=timestamp_ns,
        sequence_id=sequence_id,
        mode=mode,
        target_speed_mps=None if target_speed_mps is None else float(target_speed_mps),
        throttle=_clamp(throttle, 0.0, 1.0),
        brake=_clamp(brake, 0.0, 1.0),
        steer=_clamp(steer, -1.0, 1.0),
        hand_brake=bool(vad_output.get("hand_brake", False)),
        reverse=bool(vad_output.get("reverse", False)),
        metadata=metadata,
    )


def build_vad_boundary_bundle(
    sensor_packet: SensorPacketV1,
    vad_output: Mapping[str, Any],
) -> Dict[str, Any]:
    runtime_input = build_vad_runtime_input(sensor_packet)
    action_cmd = map_vad_output_to_action(
        vad_output,
        timestamp_ns=sensor_packet.timestamp_ns,
        sequence_id=sensor_packet.sequence_id,
    )
    return {
        "runtime_input": runtime_input.to_dict(),
        "planner_summary": summarize_vad_output(vad_output),
        "action_cmd": action_cmd.to_dict(),
    }
