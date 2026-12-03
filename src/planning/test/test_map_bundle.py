from pathlib import Path
import pytest

from ap1_planning.map.bundle import MapOrigin, ProjectorType, load_map_bundle

FIXTURE_DIR = Path(__file__).parent / "fixtures" / "test_map_bundle"


def test_loads_local_fixture_bundle():
    cfg = load_map_bundle(FIXTURE_DIR)
    assert cfg.projector_type == ProjectorType.LOCAL
    assert cfg.osm_path == FIXTURE_DIR / "map.osm"
    assert cfg.projector_yaml_path == FIXTURE_DIR / "map_projector.yaml"
    assert cfg.map_origin is None


def test_supports_fallback_map_projector_info_yaml(tmp_path: Path):
    (tmp_path / "map.osm").write_text("<osm version='0.6'/>", encoding="utf-8")
    (tmp_path / "map_projector_info.yaml").write_text("projector_type: Local\n", encoding="utf-8")

    cfg = load_map_bundle(tmp_path)
    assert cfg.projector_type == ProjectorType.LOCAL
    assert cfg.projector_yaml_path == tmp_path / "map_projector_info.yaml"


def test_parses_local_cartesian_and_utm_with_origin(tmp_path: Path):
    (tmp_path / "map.osm").write_text("<osm version='0.6'/>", encoding="utf-8")
    (tmp_path / "map_projector.yaml").write_text(
        "projector_type: LocalCartesian\n"
        "map_origin:\n"
        "  latitude: 43.0096\n"
        "  longitude: -81.2737\n"
        "  altitude: 250.5\n",
        encoding="utf-8",
    )
    cfg = load_map_bundle(tmp_path)
    assert cfg.projector_type == ProjectorType.LOCAL_CARTESIAN
    assert cfg.map_origin == MapOrigin(43.0096, -81.2737, 250.5)

    (tmp_path / "map_projector.yaml").write_text(
        "projector_type: UTM\n"
        "map_origin:\n"
        "  latitude: 43.0096\n"
        "  longitude: -81.2737\n",
        encoding="utf-8",
    )
    cfg_utm = load_map_bundle(tmp_path)
    assert cfg_utm.projector_type == ProjectorType.UTM
    assert cfg_utm.map_origin == MapOrigin(43.0096, -81.2737, 0.0)


def test_raises_on_missing_files_or_origin_or_invalid_type(tmp_path: Path):
    with pytest.raises(FileNotFoundError):
        load_map_bundle(tmp_path / "missing")

    (tmp_path / "map.osm").write_text("<osm version='0.6'/>", encoding="utf-8")
    with pytest.raises(FileNotFoundError):
        load_map_bundle(tmp_path)

    (tmp_path / "map_projector.yaml").write_text(
        "projector_type: LocalCartesian\n", encoding="utf-8"
    )
    with pytest.raises(ValueError):
        load_map_bundle(tmp_path)

    (tmp_path / "map_projector.yaml").write_text("projector_type: MGRS\n", encoding="utf-8")
    with pytest.raises(ValueError):
        load_map_bundle(tmp_path)
