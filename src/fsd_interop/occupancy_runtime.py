import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, Mapping, Optional, Protocol, Sequence

from .schemas import ArtifactRef, OccupancyPacketV1, SensorPacketV1, Vector3


class OccupancyProducer(Protocol):
    def produce(self, sensor_packet: SensorPacketV1) -> OccupancyPacketV1:
        ...

    def describe(self) -> Dict[str, Any]:
        ...


def _copy_metadata(data: Optional[Mapping[str, Any]]) -> Dict[str, Any]:
    return dict(data or {})


def _artifact_ref_from_uri(
    *,
    uri: str,
    fmt: str = "npz",
    metadata: Optional[Mapping[str, Any]] = None,
) -> ArtifactRef:
    return ArtifactRef(uri=uri, format=fmt, metadata=_copy_metadata(metadata))


def _format_uri_template(template: str, sensor_packet: SensorPacketV1) -> str:
    return str(template).format(
        sequence_id=sensor_packet.sequence_id,
        timestamp_ns=sensor_packet.timestamp_ns,
        frame=sensor_packet.frame,
    )


@dataclass(frozen=True)
class ImportedOccupancyProfile:
    profile_name: str
    producer_name: str
    world_pipeline_name: str = "imported_world_pipeline_v1"
    resolution_m: float = 0.5
    grid_size_xyz: Sequence[int] = (80, 80, 8)
    horizon_s: float = 3.0
    origin_m: Sequence[float] = (-10.0, -20.0, -2.0)
    semantic_classes: Sequence[str] = (
        "free",
        "vehicle",
        "pedestrian",
        "cyclist",
        "unknown",
    )
    semantic_logits_uri_template: str = "memory://imported_occupancy/{sequence_id}/semantic_logits.npz"
    occupancy_mask_uri_template: str = "memory://imported_occupancy/{sequence_id}/occupancy_mask.npz"
    confidence_map_uri_template: Optional[str] = "memory://imported_occupancy/{sequence_id}/confidence_map.npz"
    metadata: Mapping[str, Any] = field(default_factory=dict)

    def describe(self) -> Dict[str, Any]:
        return {
            "runtime_name": "imported",
            "profile_name": self.profile_name,
            "producer_name": self.producer_name,
            "world_pipeline_name": self.world_pipeline_name,
            "resolution_m": float(self.resolution_m),
            "grid_size_xyz": [int(value) for value in self.grid_size_xyz],
            "horizon_s": float(self.horizon_s),
            "origin_m": [float(value) for value in self.origin_m],
            "semantic_classes": list(self.semantic_classes),
            "metadata": _copy_metadata(self.metadata),
        }


def load_imported_occupancy_profile(path: str) -> ImportedOccupancyProfile:
    payload = json.loads(Path(path).read_text(encoding="utf-8"))
    return ImportedOccupancyProfile(
        profile_name=str(payload["profile_name"]),
        producer_name=str(payload["producer_name"]),
        world_pipeline_name=str(payload.get("world_pipeline_name", "imported_world_pipeline_v1")),
        resolution_m=float(payload.get("resolution_m", 0.5)),
        grid_size_xyz=tuple(int(value) for value in payload.get("grid_size_xyz", [80, 80, 8])),
        horizon_s=float(payload.get("horizon_s", 3.0)),
        origin_m=tuple(float(value) for value in payload.get("origin_m", [-10.0, -20.0, -2.0])),
        semantic_classes=tuple(payload.get("semantic_classes", ["free", "vehicle", "pedestrian", "cyclist", "unknown"])),
        semantic_logits_uri_template=str(payload["semantic_logits_uri_template"]),
        occupancy_mask_uri_template=str(payload["occupancy_mask_uri_template"]),
        confidence_map_uri_template=payload.get("confidence_map_uri_template"),
        metadata=_copy_metadata(payload.get("metadata")),
    )


@dataclass(frozen=True)
class ShadowOccupancyProducer:
    artifact_namespace: str = "memory://shadow_occupancy"
    resolution_m: float = 0.5
    grid_size_xyz: Sequence[int] = (80, 80, 8)
    horizon_s: float = 3.0
    semantic_classes: Sequence[str] = (
        "free",
        "vehicle",
        "pedestrian",
        "cyclist",
        "unknown",
    )

    def produce(self, sensor_packet: SensorPacketV1) -> OccupancyPacketV1:
        namespace = self.artifact_namespace.rstrip("/")
        metadata = {
            "producer": "shadow_occupancy_v1",
            "profile_name": "shadow-default",
            "source_sequence_id": sensor_packet.sequence_id,
        }
        return OccupancyPacketV1(
            timestamp_ns=sensor_packet.timestamp_ns,
            sequence_id=sensor_packet.sequence_id,
            frame=sensor_packet.frame,
            origin_m=Vector3(x=-10.0, y=-20.0, z=-2.0),
            resolution_m=float(self.resolution_m),
            grid_size_xyz=[int(v) for v in self.grid_size_xyz],
            horizon_s=float(self.horizon_s),
            semantic_logits=_artifact_ref_from_uri(
                uri="{0}/{1}/semantic_logits.npz".format(namespace, sensor_packet.sequence_id),
                metadata={"producer": "shadow_occupancy_v1"},
            ),
            occupancy_mask=_artifact_ref_from_uri(
                uri="{0}/{1}/occupancy_mask.npz".format(namespace, sensor_packet.sequence_id),
                metadata={"producer": "shadow_occupancy_v1"},
            ),
            confidence_map=_artifact_ref_from_uri(
                uri="{0}/{1}/confidence_map.npz".format(namespace, sensor_packet.sequence_id),
                metadata={"producer": "shadow_occupancy_v1"},
            ),
            metadata=metadata,
        )

    def describe(self) -> Dict[str, Any]:
        return {
            "runtime_name": "shadow",
            "profile_name": "shadow-default",
            "producer_name": "shadow_occupancy_v1",
            "world_pipeline_name": "shadow_world_pipeline_v1",
            "artifact_namespace": self.artifact_namespace,
            "resolution_m": float(self.resolution_m),
            "grid_size_xyz": [int(value) for value in self.grid_size_xyz],
            "horizon_s": float(self.horizon_s),
            "semantic_classes": list(self.semantic_classes),
        }


@dataclass(frozen=True)
class ImportedOccupancyProducer:
    profile: ImportedOccupancyProfile

    def produce(self, sensor_packet: SensorPacketV1) -> OccupancyPacketV1:
        metadata = _copy_metadata(self.profile.metadata)
        metadata.update(
            {
                "producer": self.profile.producer_name,
                "profile_name": self.profile.profile_name,
                "source_sequence_id": sensor_packet.sequence_id,
            }
        )
        return OccupancyPacketV1(
            timestamp_ns=sensor_packet.timestamp_ns,
            sequence_id=sensor_packet.sequence_id,
            frame=sensor_packet.frame,
            origin_m=Vector3(
                x=float(self.profile.origin_m[0]),
                y=float(self.profile.origin_m[1]),
                z=float(self.profile.origin_m[2]),
            ),
            resolution_m=float(self.profile.resolution_m),
            grid_size_xyz=[int(value) for value in self.profile.grid_size_xyz],
            horizon_s=float(self.profile.horizon_s),
            semantic_logits=_artifact_ref_from_uri(
                uri=_format_uri_template(self.profile.semantic_logits_uri_template, sensor_packet),
                metadata={"producer": self.profile.producer_name, "profile_name": self.profile.profile_name},
            ),
            occupancy_mask=_artifact_ref_from_uri(
                uri=_format_uri_template(self.profile.occupancy_mask_uri_template, sensor_packet),
                metadata={"producer": self.profile.producer_name, "profile_name": self.profile.profile_name},
            ),
            confidence_map=None
            if not self.profile.confidence_map_uri_template
            else _artifact_ref_from_uri(
                uri=_format_uri_template(self.profile.confidence_map_uri_template, sensor_packet),
                metadata={"producer": self.profile.producer_name, "profile_name": self.profile.profile_name},
            ),
            metadata=metadata,
        )

    def describe(self) -> Dict[str, Any]:
        return self.profile.describe()


def build_occupancy_producer(
    *,
    runtime_name: str = "shadow",
    profile_path: Optional[str] = None,
    artifact_namespace: str = "memory://shadow_occupancy",
) -> Any:
    runtime_key = str(runtime_name or "shadow").strip().lower()
    if runtime_key in {"shadow", "shadow_v1"}:
        return ShadowOccupancyProducer(artifact_namespace=artifact_namespace)
    if runtime_key in {"imported", "learned", "profile"}:
        if not profile_path:
            raise ValueError("Imported occupancy runtime requires a profile path.")
        return ImportedOccupancyProducer(load_imported_occupancy_profile(profile_path))
    raise ValueError("Unsupported occupancy runtime: {0}".format(runtime_name))
