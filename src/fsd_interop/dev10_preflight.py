import argparse
import importlib.metadata
import json
import re
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Dict, List, Optional


def collect_route_towns(route_xml_path: str) -> List[str]:
    root = ET.parse(route_xml_path).getroot()
    towns = sorted({str(route.attrib.get("town", "")).strip() for route in root.findall("route") if route.attrib.get("town")})
    return [town for town in towns if town]


def collect_available_map_names(carla_root: str) -> List[str]:
    maps_dir = Path(carla_root) / "CarlaUE4" / "Content" / "Carla" / "Maps"
    if not maps_dir.exists():
        return []
    names = []
    for path in maps_dir.glob("*.umap"):
        stem = path.stem
        if stem.endswith("_Opt"):
            continue
        if stem.endswith("_BuiltData"):
            continue
        names.append(stem)
    return sorted(set(names))


def infer_simulator_version_from_root(carla_root: str) -> Optional[str]:
    match = re.search(r"0\.\d+\.\d+", str(carla_root))
    if match:
        return match.group(0)
    return None


def detect_client_carla_version() -> Optional[str]:
    try:
        return importlib.metadata.version("carla")
    except importlib.metadata.PackageNotFoundError:
        return None


def build_dev10_preflight(route_xml_path: str, carla_root: str) -> Dict[str, Any]:
    route_towns = collect_route_towns(route_xml_path)
    available_maps = collect_available_map_names(carla_root)
    simulator_version = infer_simulator_version_from_root(carla_root)
    client_version = detect_client_carla_version()
    missing_route_towns = [town for town in route_towns if town not in available_maps]

    blockers = []
    if client_version and simulator_version and client_version != simulator_version:
        blockers.append(
            "CARLA client/server version mismatch: client {0}, simulator {1}".format(client_version, simulator_version)
        )
    if missing_route_towns:
        blockers.append(
            "Route file requires unavailable towns: {0}".format(", ".join(missing_route_towns))
        )

    return {
        "route_xml_path": str(route_xml_path),
        "carla_root": str(carla_root),
        "client_carla_version": client_version,
        "simulator_version_hint": simulator_version,
        "route_towns": route_towns,
        "available_maps": available_maps,
        "missing_route_towns": missing_route_towns,
        "additional_maps_gate_pass": len(missing_route_towns) == 0,
        "gate_pass": len(blockers) == 0,
        "blockers": blockers,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Check whether the local stack can run Bench2Drive Dev10.")
    parser.add_argument("--routes", required=True, help="Path to the Dev10 routes XML.")
    parser.add_argument("--carla-root", required=True, help="CARLA installation root.")
    parser.add_argument("--output", default="", help="Optional JSON output path.")
    args = parser.parse_args()

    payload = build_dev10_preflight(route_xml_path=args.routes, carla_root=args.carla_root)
    text = json.dumps(payload, indent=2, sort_keys=True)
    print(text)
    if args.output:
        Path(args.output).write_text(text + "\n", encoding="utf-8")
    return 0 if payload["gate_pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
