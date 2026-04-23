"""Thin CARLA / Bench2Drive integration shell.

Owns:
- CARLA observation -> `sensor_packet_v1` normalization
- Route / sensor suite helpers for the leaderboard agent
- `ActionCmdV1` -> CARLA vehicle control emission

Delegates perception, prediction, planning, and control to a `Planner`
object implementing the single-method protocol::

    planner.plan(sensor_packet: SensorPacketV1) -> ActionCmdV1
"""

from dataclasses import asdict, dataclass
import math
from typing import Any, Dict, Iterable, List, Mapping, Optional, Protocol, Sequence, Tuple

from .bench2drive_bridge import (
    Bench2DriveImageSample,
    Bench2DriveObservation,
    Bench2DriveRouteSample,
    build_b2d_control_dict,
    build_sensor_packet_from_b2d,
)
from .schemas import ActionCmdV1, SensorPacketV1


class Planner(Protocol):
    def plan(self, sensor_packet: SensorPacketV1) -> ActionCmdV1: ...


def _to_float(value: Any, default: float = 0.0) -> float:
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def _shape_of(payload: Any) -> Tuple[int, int]:
    shape = getattr(payload, "shape", None)
    if not isinstance(shape, tuple) or len(shape) < 2:
        raise ValueError("Camera payload must expose a shape with at least two dimensions.")
    return int(shape[0]), int(shape[1])


def _copy_metadata(data: Optional[Mapping[str, Any]]) -> Dict[str, Any]:
    return dict(data or {})


def _first_frame_id(input_data: Mapping[str, Any]) -> Optional[int]:
    for value in input_data.values():
        if isinstance(value, tuple) and len(value) >= 2:
            return int(value[0])
    return None


def _route_option_to_lane_id(route_option: Any) -> Optional[str]:
    if route_option is None:
        return None
    name = getattr(route_option, "name", None)
    if name:
        return str(name).lower()
    return str(route_option).lower()


def _read_transform_point(transform: Any) -> Tuple[Tuple[float, float, float], float]:
    location = getattr(transform, "location", None)
    rotation = getattr(transform, "rotation", None)
    if location is None or rotation is None:
        raise ValueError("Route transform must expose location and rotation.")
    position = (
        _to_float(getattr(location, "x", 0.0)),
        _to_float(getattr(location, "y", 0.0)),
        _to_float(getattr(location, "z", 0.0)),
    )
    yaw_rad = math.radians(_to_float(getattr(rotation, "yaw", 0.0)))
    return position, yaw_rad


@dataclass(frozen=True)
class HeroStateSnapshot:
    position_m: Tuple[float, float, float]
    yaw_rad: float
    speed_mps: float
    linear_acceleration_mps2: Tuple[float, float, float]
    angular_velocity_radps: Tuple[float, float, float]
    steering_angle_rad: float = 0.0
    throttle_pct: float = 0.0
    brake_pct: float = 0.0
    gear: str = "D"


@dataclass(frozen=True)
class ShellAgentConfig:
    runtime_name: str
    save_name: Optional[str] = None

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


@dataclass(frozen=True)
class Bench2DriveShellTick:
    observation: Bench2DriveObservation
    sensor_packet: SensorPacketV1
    action_cmd: ActionCmdV1
    control: Dict[str, Any]

    def to_dict(self) -> Dict[str, Any]:
        return {
            "observation": {
                "sequence_id": self.observation.sequence_id,
                "timestamp_s": self.observation.timestamp_s,
                "metadata": _copy_metadata(self.observation.metadata),
            },
            "sensor_packet": self.sensor_packet.to_dict(),
            "action_cmd": self.action_cmd.to_dict(),
            "control": dict(self.control),
        }


def hero_state_to_dict(hero_state: HeroStateSnapshot) -> Dict[str, Any]:
    return asdict(hero_state)


def parse_shell_agent_config(config_text: Optional[str]) -> ShellAgentConfig:
    parts = [part for part in str(config_text or "").split("+") if part]
    if not parts:
        return ShellAgentConfig(runtime_name="driver")

    runtime_name = parts[0]
    save_name = parts[1] if len(parts) > 1 else None
    return ShellAgentConfig(runtime_name=runtime_name, save_name=save_name)


def default_b2d_sensor_suite() -> List[Dict[str, Any]]:
    return [
        {"type": "sensor.camera.rgb", "x": 0.80, "y": 0.0, "z": 1.60,
         "roll": 0.0, "pitch": 0.0, "yaw": 0.0,
         "width": 1600, "height": 900, "fov": 70, "id": "CAM_FRONT"},
        {"type": "sensor.camera.rgb", "x": 0.27, "y": -0.55, "z": 1.60,
         "roll": 0.0, "pitch": 0.0, "yaw": -55.0,
         "width": 1600, "height": 900, "fov": 70, "id": "CAM_FRONT_LEFT"},
        {"type": "sensor.camera.rgb", "x": 0.27, "y": 0.55, "z": 1.60,
         "roll": 0.0, "pitch": 0.0, "yaw": 55.0,
         "width": 1600, "height": 900, "fov": 70, "id": "CAM_FRONT_RIGHT"},
        {"type": "sensor.camera.rgb", "x": -2.0, "y": 0.0, "z": 1.60,
         "roll": 0.0, "pitch": 0.0, "yaw": 180.0,
         "width": 1600, "height": 900, "fov": 110, "id": "CAM_BACK"},
        {"type": "sensor.camera.rgb", "x": -0.32, "y": -0.55, "z": 1.60,
         "roll": 0.0, "pitch": 0.0, "yaw": -110.0,
         "width": 1600, "height": 900, "fov": 70, "id": "CAM_BACK_LEFT"},
        {"type": "sensor.camera.rgb", "x": -0.32, "y": 0.55, "z": 1.60,
         "roll": 0.0, "pitch": 0.0, "yaw": 110.0,
         "width": 1600, "height": 900, "fov": 70, "id": "CAM_BACK_RIGHT"},
        {"type": "sensor.other.imu", "x": -1.4, "y": 0.0, "z": 0.0,
         "roll": 0.0, "pitch": 0.0, "yaw": 0.0, "sensor_tick": 0.05, "id": "IMU"},
        {"type": "sensor.other.gnss", "x": -1.4, "y": 0.0, "z": 0.0,
         "roll": 0.0, "pitch": 0.0, "yaw": 0.0, "sensor_tick": 0.01, "id": "GPS"},
        {"type": "sensor.speedometer", "reading_frequency": 20, "id": "SPEED"},
    ]


def build_route_samples_from_global_plan(
    global_plan_world_coord: Iterable[Any],
    *,
    max_points: int = 20,
    default_speed_limit_mps: Optional[float] = 8.0,
) -> List[Bench2DriveRouteSample]:
    route_samples: List[Bench2DriveRouteSample] = []
    for index, item in enumerate(global_plan_world_coord):
        if index >= max_points:
            break
        if not isinstance(item, tuple) or len(item) < 1:
            continue
        position_m, yaw_rad = _read_transform_point(item[0])
        route_option = item[1] if len(item) > 1 else None
        route_samples.append(
            Bench2DriveRouteSample(
                waypoint_id="route-{0:04d}".format(index),
                position_m=position_m,
                yaw_rad=yaw_rad,
                lane_id=_route_option_to_lane_id(route_option),
                speed_limit_mps=default_speed_limit_mps,
            )
        )
    return route_samples


def build_sequence_id(step_index: int, input_data: Mapping[str, Any]) -> str:
    frame_id = _first_frame_id(input_data)
    if frame_id is None:
        return "b2d-step-{0:06d}".format(step_index)
    return "b2d-step-{0:06d}-frame-{1:06d}".format(step_index, frame_id)


def normalize_b2d_input(
    *,
    input_data: Mapping[str, Any],
    timestamp_s: float,
    step_index: int,
    hero_state: HeroStateSnapshot,
    global_plan_world_coord: Sequence[Any],
    sensor_layout: Sequence[Mapping[str, Any]],
    max_route_points: int = 20,
) -> Bench2DriveObservation:
    sequence_id = build_sequence_id(step_index, input_data)

    image_samples: List[Bench2DriveImageSample] = []
    for sensor in sensor_layout:
        if sensor.get("type") != "sensor.camera.rgb":
            continue
        sensor_id = str(sensor["id"])
        payload_tuple = input_data.get(sensor_id)
        if not isinstance(payload_tuple, tuple) or len(payload_tuple) < 2:
            continue
        height_px, width_px = _shape_of(payload_tuple[1])
        image_samples.append(
            Bench2DriveImageSample(
                sensor_id=sensor_id,
                camera_frame="camera_{0}".format(sensor_id.lower()),
                uri="memory://bench2drive/{0}/{1}".format(sequence_id, sensor_id),
                width_px=width_px,
                height_px=height_px,
                intrinsics={"fov_deg": sensor.get("fov")},
                extrinsics={
                    "x_m": sensor.get("x"),
                    "y_m": sensor.get("y"),
                    "z_m": sensor.get("z"),
                    "roll_deg": sensor.get("roll", 0.0),
                    "pitch_deg": sensor.get("pitch", 0.0),
                    "yaw_deg": sensor.get("yaw", 0.0),
                },
            )
        )

    imu_payload = input_data.get("IMU")
    linear_acceleration = hero_state.linear_acceleration_mps2
    angular_velocity = hero_state.angular_velocity_radps
    compass_rad = hero_state.yaw_rad
    if isinstance(imu_payload, tuple) and len(imu_payload) >= 2:
        imu_values = imu_payload[1]
        if len(imu_values) >= 6:
            linear_acceleration = tuple(_to_float(imu_values[i]) for i in range(3))
            angular_velocity = tuple(_to_float(imu_values[i]) for i in range(3, 6))
        if len(imu_values) >= 7:
            compass_rad = _to_float(imu_values[-1], hero_state.yaw_rad)

    speed_payload = input_data.get("SPEED")
    speed_mps = hero_state.speed_mps
    if isinstance(speed_payload, tuple) and len(speed_payload) >= 2:
        payload = speed_payload[1]
        if isinstance(payload, Mapping):
            speed_mps = _to_float(payload.get("speed"), hero_state.speed_mps)

    return Bench2DriveObservation(
        timestamp_s=float(timestamp_s),
        sequence_id=sequence_id,
        ego_position_m=hero_state.position_m,
        yaw_rad=hero_state.yaw_rad,
        speed_mps=speed_mps,
        linear_acceleration_mps2=linear_acceleration,
        angular_velocity_radps=angular_velocity,
        steering_angle_rad=hero_state.steering_angle_rad,
        throttle_pct=hero_state.throttle_pct,
        brake_pct=hero_state.brake_pct,
        gear=hero_state.gear,
        wheel_speed_mps=[speed_mps, speed_mps, speed_mps, speed_mps],
        images=image_samples,
        route=build_route_samples_from_global_plan(
            global_plan_world_coord,
            max_points=max_route_points,
        ),
        metadata={
            "source": "bench2drive_shell",
            "step_index": int(step_index),
            "compass_rad": compass_rad,
            "present_sensors": sorted(list(input_data.keys())),
        },
    )


def run_b2d_shell_tick(
    *,
    planner: Planner,
    input_data: Mapping[str, Any],
    timestamp_s: float,
    step_index: int,
    hero_state: HeroStateSnapshot,
    global_plan_world_coord: Sequence[Any],
    sensor_layout: Sequence[Mapping[str, Any]],
    max_route_points: int = 20,
    bridge_context: Optional[Mapping[str, Any]] = None,
) -> Bench2DriveShellTick:
    observation = normalize_b2d_input(
        input_data=input_data,
        timestamp_s=timestamp_s,
        step_index=step_index,
        hero_state=hero_state,
        global_plan_world_coord=global_plan_world_coord,
        sensor_layout=sensor_layout,
        max_route_points=max_route_points,
    )
    sensor_packet = build_sensor_packet_from_b2d(observation, bridge_context=bridge_context)
    action_cmd = planner.plan(sensor_packet)
    control = build_b2d_control_dict(action_cmd)
    return Bench2DriveShellTick(
        observation=observation,
        sensor_packet=sensor_packet,
        action_cmd=action_cmd,
        control=control,
    )
