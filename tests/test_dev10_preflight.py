from pathlib import Path

from fsd_interop.dev10_preflight import build_dev10_preflight


def test_dev10_preflight_flags_missing_maps_and_version_mismatch(monkeypatch):
    root = Path("E:/shinhyeong/.tmp_testdata/dev10_preflight_case")
    maps_dir = root / "CARLA_0.9.16" / "CarlaUE4" / "Content" / "Carla" / "Maps"
    maps_dir.mkdir(parents=True, exist_ok=True)
    route_xml = root / "dev10.xml"
    route_xml.write_text(
        "<routes><route id='1' town='Town13' /><route id='2' town='Town01' /></routes>",
        encoding="utf-8",
    )
    (maps_dir / "Town01.umap").write_text("", encoding="utf-8")

    monkeypatch.setattr("fsd_interop.dev10_preflight.detect_client_carla_version", lambda: "0.9.15")
    payload = build_dev10_preflight(str(route_xml), str(root / "CARLA_0.9.16"))

    assert payload["gate_pass"] is False
    assert payload["missing_route_towns"] == ["Town13"]
    assert "client 0.9.15, simulator 0.9.16" in payload["blockers"][0]
