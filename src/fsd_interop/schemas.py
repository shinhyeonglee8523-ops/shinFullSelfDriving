from dataclasses import asdict, dataclass, field
from typing import Any, Callable, Dict, List, Mapping, Optional, Union


def _copy_metadata(data: Optional[Mapping[str, Any]]) -> Dict[str, Any]:
    return dict(data or {})


@dataclass(frozen=True)
class ArtifactRef:
    uri: str
    format: str
    checksum: Optional[str] = None
    metadata: Dict[str, Any] = field(default_factory=dict)

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "ArtifactRef":
        return cls(
            uri=str(data["uri"]),
            format=str(data["format"]),
            checksum=data.get("checksum"),
            metadata=_copy_metadata(data.get("metadata")),
        )

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


@dataclass(frozen=True)
class Vector3:
    x: float
    y: float
    z: float

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "Vector3":
        return cls(x=float(data["x"]), y=float(data["y"]), z=float(data["z"]))

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


@dataclass(frozen=True)
class Rotation3:
    roll_rad: float
    pitch_rad: float
    yaw_rad: float

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "Rotation3":
        return cls(
            roll_rad=float(data["roll_rad"]),
            pitch_rad=float(data["pitch_rad"]),
            yaw_rad=float(data["yaw_rad"]),
        )

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


@dataclass(frozen=True)
class Pose3D:
    position_m: Vector3
    rotation: Rotation3

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "Pose3D":
        return cls(
            position_m=Vector3.from_dict(data["position_m"]),
            rotation=Rotation3.from_dict(data["rotation"]),
        )

    def to_dict(self) -> Dict[str, Any]:
        return {
            "position_m": self.position_m.to_dict(),
            "rotation": self.rotation.to_dict(),
        }


@dataclass(frozen=True)
class EgoState:
    pose: Pose3D
    speed_mps: float
    linear_velocity_mps: Vector3
    linear_acceleration_mps2: Vector3
    angular_velocity_radps: Vector3

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "EgoState":
        return cls(
            pose=Pose3D.from_dict(data["pose"]),
            speed_mps=float(data["speed_mps"]),
            linear_velocity_mps=Vector3.from_dict(data["linear_velocity_mps"]),
            linear_acceleration_mps2=Vector3.from_dict(data["linear_acceleration_mps2"]),
            angular_velocity_radps=Vector3.from_dict(data["angular_velocity_radps"]),
        )

    def to_dict(self) -> Dict[str, Any]:
        return {
            "pose": self.pose.to_dict(),
            "speed_mps": self.speed_mps,
            "linear_velocity_mps": self.linear_velocity_mps.to_dict(),
            "linear_acceleration_mps2": self.linear_acceleration_mps2.to_dict(),
            "angular_velocity_radps": self.angular_velocity_radps.to_dict(),
        }


@dataclass(frozen=True)
class IMUSample:
    linear_acceleration_mps2: Vector3
    angular_velocity_radps: Vector3

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "IMUSample":
        return cls(
            linear_acceleration_mps2=Vector3.from_dict(data["linear_acceleration_mps2"]),
            angular_velocity_radps=Vector3.from_dict(data["angular_velocity_radps"]),
        )

    def to_dict(self) -> Dict[str, Any]:
        return {
            "linear_acceleration_mps2": self.linear_acceleration_mps2.to_dict(),
            "angular_velocity_radps": self.angular_velocity_radps.to_dict(),
        }


@dataclass(frozen=True)
class CANBusSample:
    steering_angle_rad: float
    throttle_pct: float
    brake_pct: float
    gear: str
    wheel_speed_mps: List[float]

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "CANBusSample":
        return cls(
            steering_angle_rad=float(data["steering_angle_rad"]),
            throttle_pct=float(data["throttle_pct"]),
            brake_pct=float(data["brake_pct"]),
            gear=str(data["gear"]),
            wheel_speed_mps=[float(value) for value in data.get("wheel_speed_mps", [])],
        )

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


@dataclass(frozen=True)
class ImageSensorRef:
    sensor_id: str
    camera_frame: str
    uri: str
    width_px: int
    height_px: int
    intrinsics: Dict[str, Any] = field(default_factory=dict)
    extrinsics: Dict[str, Any] = field(default_factory=dict)

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "ImageSensorRef":
        return cls(
            sensor_id=str(data["sensor_id"]),
            camera_frame=str(data["camera_frame"]),
            uri=str(data["uri"]),
            width_px=int(data["width_px"]),
            height_px=int(data["height_px"]),
            intrinsics=_copy_metadata(data.get("intrinsics")),
            extrinsics=_copy_metadata(data.get("extrinsics")),
        )

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


@dataclass(frozen=True)
class RouteWaypoint:
    waypoint_id: str
    pose: Pose3D
    lane_id: Optional[str] = None
    speed_limit_mps: Optional[float] = None

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "RouteWaypoint":
        speed_limit = data.get("speed_limit_mps")
        return cls(
            waypoint_id=str(data["waypoint_id"]),
            pose=Pose3D.from_dict(data["pose"]),
            lane_id=data.get("lane_id"),
            speed_limit_mps=None if speed_limit is None else float(speed_limit),
        )

    def to_dict(self) -> Dict[str, Any]:
        return {
            "waypoint_id": self.waypoint_id,
            "pose": self.pose.to_dict(),
            "lane_id": self.lane_id,
            "speed_limit_mps": self.speed_limit_mps,
        }


@dataclass(frozen=True)
class SensorPacketV1:
    timestamp_ns: int
    sequence_id: str
    frame: str
    ego_state: EgoState
    imu: IMUSample
    can_bus: CANBusSample
    image_refs: List[ImageSensorRef]
    route: List[RouteWaypoint]
    metadata: Dict[str, Any] = field(default_factory=dict)
    schema_name: str = field(init=False, default="sensor_packet")
    schema_version: str = field(init=False, default="v1")

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "SensorPacketV1":
        return cls(
            timestamp_ns=int(data["timestamp_ns"]),
            sequence_id=str(data["sequence_id"]),
            frame=str(data["frame"]),
            ego_state=EgoState.from_dict(data["ego_state"]),
            imu=IMUSample.from_dict(data["imu"]),
            can_bus=CANBusSample.from_dict(data["can_bus"]),
            image_refs=[ImageSensorRef.from_dict(item) for item in data.get("image_refs", [])],
            route=[RouteWaypoint.from_dict(item) for item in data.get("route", [])],
            metadata=_copy_metadata(data.get("metadata")),
        )

    def to_dict(self) -> Dict[str, Any]:
        return {
            "schema_name": self.schema_name,
            "schema_version": self.schema_version,
            "timestamp_ns": self.timestamp_ns,
            "sequence_id": self.sequence_id,
            "frame": self.frame,
            "ego_state": self.ego_state.to_dict(),
            "imu": self.imu.to_dict(),
            "can_bus": self.can_bus.to_dict(),
            "image_refs": [item.to_dict() for item in self.image_refs],
            "route": [item.to_dict() for item in self.route],
            "metadata": _copy_metadata(self.metadata),
        }


@dataclass(frozen=True)
class OccupancyPacketV1:
    timestamp_ns: int
    sequence_id: str
    frame: str
    origin_m: Vector3
    resolution_m: float
    grid_size_xyz: List[int]
    horizon_s: float
    semantic_logits: ArtifactRef
    occupancy_mask: Optional[ArtifactRef] = None
    confidence_map: Optional[ArtifactRef] = None
    metadata: Dict[str, Any] = field(default_factory=dict)
    schema_name: str = field(init=False, default="occupancy_packet")
    schema_version: str = field(init=False, default="v1")

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "OccupancyPacketV1":
        mask = data.get("occupancy_mask")
        confidence = data.get("confidence_map")
        return cls(
            timestamp_ns=int(data["timestamp_ns"]),
            sequence_id=str(data["sequence_id"]),
            frame=str(data["frame"]),
            origin_m=Vector3.from_dict(data["origin_m"]),
            resolution_m=float(data["resolution_m"]),
            grid_size_xyz=[int(value) for value in data["grid_size_xyz"]],
            horizon_s=float(data["horizon_s"]),
            semantic_logits=ArtifactRef.from_dict(data["semantic_logits"]),
            occupancy_mask=None if mask is None else ArtifactRef.from_dict(mask),
            confidence_map=None if confidence is None else ArtifactRef.from_dict(confidence),
            metadata=_copy_metadata(data.get("metadata")),
        )

    def to_dict(self) -> Dict[str, Any]:
        return {
            "schema_name": self.schema_name,
            "schema_version": self.schema_version,
            "timestamp_ns": self.timestamp_ns,
            "sequence_id": self.sequence_id,
            "frame": self.frame,
            "origin_m": self.origin_m.to_dict(),
            "resolution_m": self.resolution_m,
            "grid_size_xyz": list(self.grid_size_xyz),
            "horizon_s": self.horizon_s,
            "semantic_logits": self.semantic_logits.to_dict(),
            "occupancy_mask": None if self.occupancy_mask is None else self.occupancy_mask.to_dict(),
            "confidence_map": None if self.confidence_map is None else self.confidence_map.to_dict(),
            "metadata": _copy_metadata(self.metadata),
        }


@dataclass(frozen=True)
class IntentWaypoint:
    x_m: float
    y_m: float
    t_s: float
    heading_rad: float

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "IntentWaypoint":
        return cls(
            x_m=float(data["x_m"]),
            y_m=float(data["y_m"]),
            t_s=float(data["t_s"]),
            heading_rad=float(data["heading_rad"]),
        )

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


@dataclass(frozen=True)
class IntentHypothesis:
    intent_id: str
    probability: float
    trajectory: List[IntentWaypoint]
    metadata: Dict[str, Any] = field(default_factory=dict)

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "IntentHypothesis":
        return cls(
            intent_id=str(data["intent_id"]),
            probability=float(data["probability"]),
            trajectory=[IntentWaypoint.from_dict(item) for item in data.get("trajectory", [])],
            metadata=_copy_metadata(data.get("metadata")),
        )

    def to_dict(self) -> Dict[str, Any]:
        return {
            "intent_id": self.intent_id,
            "probability": self.probability,
            "trajectory": [item.to_dict() for item in self.trajectory],
            "metadata": _copy_metadata(self.metadata),
        }


@dataclass(frozen=True)
class IntentPacketV1:
    timestamp_ns: int
    sequence_id: str
    horizon_s: float
    hypotheses: List[IntentHypothesis]
    metadata: Dict[str, Any] = field(default_factory=dict)
    schema_name: str = field(init=False, default="intent_packet")
    schema_version: str = field(init=False, default="v1")

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "IntentPacketV1":
        return cls(
            timestamp_ns=int(data["timestamp_ns"]),
            sequence_id=str(data["sequence_id"]),
            horizon_s=float(data["horizon_s"]),
            hypotheses=[IntentHypothesis.from_dict(item) for item in data.get("hypotheses", [])],
            metadata=_copy_metadata(data.get("metadata")),
        )

    def to_dict(self) -> Dict[str, Any]:
        return {
            "schema_name": self.schema_name,
            "schema_version": self.schema_version,
            "timestamp_ns": self.timestamp_ns,
            "sequence_id": self.sequence_id,
            "horizon_s": self.horizon_s,
            "hypotheses": [item.to_dict() for item in self.hypotheses],
            "metadata": _copy_metadata(self.metadata),
        }


@dataclass(frozen=True)
class WorldStateV1:
    timestamp_ns: int
    sequence_id: str
    occupancy: OccupancyPacketV1
    intent: IntentPacketV1
    latent_summary: Dict[str, Any]
    uncertainty: Dict[str, Any]
    metadata: Dict[str, Any] = field(default_factory=dict)
    schema_name: str = field(init=False, default="world_state")
    schema_version: str = field(init=False, default="v1")

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "WorldStateV1":
        return cls(
            timestamp_ns=int(data["timestamp_ns"]),
            sequence_id=str(data["sequence_id"]),
            occupancy=OccupancyPacketV1.from_dict(data["occupancy"]),
            intent=IntentPacketV1.from_dict(data["intent"]),
            latent_summary=_copy_metadata(data.get("latent_summary")),
            uncertainty=_copy_metadata(data.get("uncertainty")),
            metadata=_copy_metadata(data.get("metadata")),
        )

    def to_dict(self) -> Dict[str, Any]:
        return {
            "schema_name": self.schema_name,
            "schema_version": self.schema_version,
            "timestamp_ns": self.timestamp_ns,
            "sequence_id": self.sequence_id,
            "occupancy": self.occupancy.to_dict(),
            "intent": self.intent.to_dict(),
            "latent_summary": _copy_metadata(self.latent_summary),
            "uncertainty": _copy_metadata(self.uncertainty),
            "metadata": _copy_metadata(self.metadata),
        }


@dataclass(frozen=True)
class ActionCmdV1:
    timestamp_ns: int
    sequence_id: str
    mode: str
    target_speed_mps: Optional[float]
    throttle: float
    brake: float
    steer: float
    hand_brake: bool = False
    reverse: bool = False
    metadata: Dict[str, Any] = field(default_factory=dict)
    schema_name: str = field(init=False, default="action_cmd")
    schema_version: str = field(init=False, default="v1")

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "ActionCmdV1":
        target_speed = data.get("target_speed_mps")
        return cls(
            timestamp_ns=int(data["timestamp_ns"]),
            sequence_id=str(data["sequence_id"]),
            mode=str(data["mode"]),
            target_speed_mps=None if target_speed is None else float(target_speed),
            throttle=float(data["throttle"]),
            brake=float(data["brake"]),
            steer=float(data["steer"]),
            hand_brake=bool(data.get("hand_brake", False)),
            reverse=bool(data.get("reverse", False)),
            metadata=_copy_metadata(data.get("metadata")),
        )

    def to_dict(self) -> Dict[str, Any]:
        return {
            "schema_name": self.schema_name,
            "schema_version": self.schema_version,
            "timestamp_ns": self.timestamp_ns,
            "sequence_id": self.sequence_id,
            "mode": self.mode,
            "target_speed_mps": self.target_speed_mps,
            "throttle": self.throttle,
            "brake": self.brake,
            "steer": self.steer,
            "hand_brake": self.hand_brake,
            "reverse": self.reverse,
            "metadata": _copy_metadata(self.metadata),
        }


SchemaMessage = Union[
    SensorPacketV1,
    OccupancyPacketV1,
    IntentPacketV1,
    WorldStateV1,
    ActionCmdV1,
]

Parser = Callable[[Mapping[str, Any]], SchemaMessage]

_SCHEMA_REGISTRY: Dict[str, Parser] = {
    "sensor_packet": SensorPacketV1.from_dict,
    "occupancy_packet": OccupancyPacketV1.from_dict,
    "intent_packet": IntentPacketV1.from_dict,
    "world_state": WorldStateV1.from_dict,
    "action_cmd": ActionCmdV1.from_dict,
}


def serialize_message(message: SchemaMessage) -> Dict[str, Any]:
    return message.to_dict()


def deserialize_message(payload: Mapping[str, Any]) -> SchemaMessage:
    schema_name = payload.get("schema_name")
    if schema_name not in _SCHEMA_REGISTRY:
        raise KeyError("Unknown schema_name: {0}".format(schema_name))
    schema_version = payload.get("schema_version")
    if schema_version != "v1":
        raise ValueError("Unsupported schema_version: {0}".format(schema_version))
    parser = _SCHEMA_REGISTRY[schema_name]
    return parser(payload)
