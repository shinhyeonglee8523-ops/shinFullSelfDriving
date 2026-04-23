import xml.etree.ElementTree as ET
from pathlib import Path

from fsd_interop.local_route_pack import build_local_route_xml_bytes, select_local_route_pairs, write_local_route_pack


def test_select_local_route_pairs_respects_min_distance():
    pairs = select_local_route_pairs(
        [
            (0.0, 0.0, 0.0),
            (10.0, 0.0, 0.0),
            (120.0, 0.0, 0.0),
            (260.0, 0.0, 0.0),
        ],
        route_count=2,
        min_distance_m=80.0,
    )

    assert len(pairs) == 2
    assert pairs[0][0] == (0.0, 0.0, 0.0)
    assert pairs[0][1] == (260.0, 0.0, 0.0)


def test_build_local_route_xml_bytes_emits_routes_and_empty_scenarios():
    payload = build_local_route_xml_bytes(
        town="Town10HD",
        route_pairs=[((1.0, 2.0, 0.0), (100.0, 50.0, 0.0))],
    )
    root = ET.fromstring(payload)

    route = root.find("route")
    assert route is not None
    assert route.attrib["town"] == "Town10HD"
    assert len(route.find("waypoints").findall("position")) == 2
    assert route.find("scenarios") is not None


def test_write_local_route_pack_writes_summary():
    output_path = Path("E:/shinhyeong/.tmp_testdata/local_route_pack_routes.xml")
    output_path.parent.mkdir(parents=True, exist_ok=True)
    summary = write_local_route_pack(
        output_path=str(output_path),
        town="Town03",
        route_pairs=[((1.0, 2.0, 0.0), (200.0, 2.0, 0.0))],
    )

    assert output_path.exists()
    assert summary["route_count"] == 1
    assert summary["routes"][0]["distance_m"] == 199.0
