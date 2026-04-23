import argparse
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Dict, List, Sequence, Tuple


def _distance_m(a: Sequence[float], b: Sequence[float]) -> float:
    return math.sqrt(
        ((float(a[0]) - float(b[0])) ** 2)
        + ((float(a[1]) - float(b[1])) ** 2)
        + ((float(a[2]) - float(b[2])) ** 2)
    )


def select_local_route_pairs(
    positions_xyz: Sequence[Sequence[float]],
    *,
    route_count: int,
    min_distance_m: float,
) -> List[Tuple[Tuple[float, float, float], Tuple[float, float, float]]]:
    selected: List[Tuple[Tuple[float, float, float], Tuple[float, float, float]]] = []
    points = [tuple(float(value) for value in point[:3]) for point in positions_xyz]

    for start_index, start in enumerate(points):
        for end_index in range(len(points) - 1, -1, -1):
            if start_index == end_index:
                continue
            end = points[end_index]
            if _distance_m(start, end) < float(min_distance_m):
                continue
            selected.append((start, end))
            if len(selected) >= int(route_count):
                return selected
    return selected


def build_local_route_xml_bytes(
    *,
    town: str,
    route_pairs: Sequence[Tuple[Sequence[float], Sequence[float]]],
) -> bytes:
    root = ET.Element("routes")
    for route_id, (start, end) in enumerate(route_pairs):
        route = ET.SubElement(root, "route", attrib={"id": str(route_id), "town": str(town)})
        weathers = ET.SubElement(route, "weathers")
        for percentage in ("0", "100"):
            ET.SubElement(
                weathers,
                "weather",
                attrib={
                    "route_percentage": percentage,
                    "cloudiness": "5.0",
                    "precipitation": "0.0",
                    "precipitation_deposits": "0.0",
                    "wetness": "0.0",
                    "wind_intensity": "10.0",
                    "sun_azimuth_angle": "-1.0",
                    "sun_altitude_angle": "45.0",
                    "fog_density": "2.0",
                },
            )
        waypoints = ET.SubElement(route, "waypoints")
        for point in (start, end):
            ET.SubElement(
                waypoints,
                "position",
                attrib={
                    "x": "{0:.1f}".format(float(point[0])),
                    "y": "{0:.1f}".format(float(point[1])),
                    "z": "{0:.1f}".format(float(point[2])),
                },
            )
        ET.SubElement(route, "scenarios")
    return ET.tostring(root, encoding="utf-8")


def write_local_route_pack(
    *,
    output_path: str,
    town: str,
    route_pairs: Sequence[Tuple[Sequence[float], Sequence[float]]],
) -> Dict[str, Any]:
    output = Path(output_path)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_bytes(build_local_route_xml_bytes(town=town, route_pairs=route_pairs))
    return {
        "output_path": str(output),
        "town": str(town),
        "route_count": len(route_pairs),
        "routes": [
            {
                "route_id": index,
                "start": [float(value) for value in route_pairs[index][0]],
                "end": [float(value) for value in route_pairs[index][1]],
                "distance_m": round(_distance_m(route_pairs[index][0], route_pairs[index][1]), 3),
            }
            for index in range(len(route_pairs))
        ],
    }


def build_local_route_pack(
    *,
    host: str,
    port: int,
    town: str,
    output_path: str,
    route_count: int = 2,
    min_distance_m: float = 80.0,
    load_world: bool = True,
) -> Dict[str, Any]:
    import carla

    client = carla.Client(host, int(port))
    client.set_timeout(20.0)
    world = client.load_world(town, reset_settings=False) if load_world else client.get_world()
    current_town = world.get_map().name.split("/")[-1]
    spawn_points = world.get_map().get_spawn_points()
    route_pairs = select_local_route_pairs(
        [
            (
                float(transform.location.x),
                float(transform.location.y),
                float(transform.location.z),
            )
            for transform in spawn_points
        ],
        route_count=route_count,
        min_distance_m=min_distance_m,
    )
    if not route_pairs:
        raise RuntimeError(
            "Unable to find route pairs for town {0} with min_distance_m={1}".format(current_town, min_distance_m)
        )
    summary = write_local_route_pack(output_path=output_path, town=current_town, route_pairs=route_pairs)
    summary.update(
        {
            "host": str(host),
            "port": int(port),
            "spawn_point_count": len(spawn_points),
            "load_world": bool(load_world),
        }
    )
    return summary


def main() -> int:
    parser = argparse.ArgumentParser(description="Build a local CARLA 0.9.16-compatible route pack.")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=30000)
    parser.add_argument("--town", default="Town10HD")
    parser.add_argument("--output", required=True)
    parser.add_argument("--route-count", type=int, default=2)
    parser.add_argument("--min-distance-m", type=float, default=80.0)
    parser.add_argument("--summary-output", default="")
    parser.add_argument("--no-load-world", action="store_true")
    args = parser.parse_args()

    summary = build_local_route_pack(
        host=args.host,
        port=args.port,
        town=args.town,
        output_path=args.output,
        route_count=args.route_count,
        min_distance_m=args.min_distance_m,
        load_world=not args.no_load_world,
    )
    text = json.dumps(summary, indent=2, sort_keys=True)
    print(text)
    if args.summary_output:
        Path(args.summary_output).write_text(text + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
