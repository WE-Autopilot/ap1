from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from pathlib import Path
from typing import Optional, Union

import yaml


class ProjectorType(str, Enum):
    LOCAL = "Local"
    LOCAL_CARTESIAN = "LocalCartesian"
    UTM = "UTM"


@dataclass(frozen=True)
class MapOrigin:
    latitude: float
    longitude: float
    altitude: float = 0.0


@dataclass(frozen=True)
class MapBundleConfig:
    bundle_dir: Path
    osm_path: Path
    projector_yaml_path: Path
    projector_type: ProjectorType
    map_origin: Optional[MapOrigin] = None


def _parse_projector_type(raw: object) -> ProjectorType:
    if not isinstance(raw, str):
        raise ValueError(f"Invalid projector_type {raw!r}: expected string.")
    try:
        return ProjectorType(raw)
    except ValueError as exc:
        raise ValueError(
            f"Unsupported projector_type {raw!r}. "
            "Expected one of: Local, LocalCartesian, UTM."
        ) from exc


def _parse_map_origin(raw: object) -> MapOrigin:
    if not isinstance(raw, dict):
        raise ValueError("Invalid 'map_origin' in projector YAML: expected a mapping.")
    if "latitude" not in raw or "longitude" not in raw:
        raise ValueError(
            "Invalid 'map_origin' in projector YAML: 'latitude' and 'longitude' are required."
        )
    altitude = raw.get("altitude", 0.0)
    if altitude is None:
        altitude = 0.0
    return MapOrigin(
        latitude=float(raw["latitude"]),
        longitude=float(raw["longitude"]),
        altitude=float(altitude),
    )


def load_map_bundle_files(
    osm_path: Union[str, Path],
    projector_yaml_path: Union[str, Path],
) -> MapBundleConfig:
    osm = Path(osm_path)
    proj = Path(projector_yaml_path)

    if not osm.is_file():
        raise FileNotFoundError(f"OSM map file does not exist: {osm}")
    if not proj.is_file():
        raise FileNotFoundError(f"Projector YAML file does not exist: {proj}")

    try:
        with proj.open("r", encoding="utf-8") as fh:
            data = yaml.safe_load(fh)
    except yaml.YAMLError as exc:
        raise ValueError(f"Failed to parse projector YAML '{proj}': {exc}") from exc

    if not isinstance(data, dict):
        raise ValueError(f"Projector YAML must be a key-value mapping: {proj}")
    if "projector_type" not in data:
        raise ValueError(f"Missing required 'projector_type' in projector YAML: {proj}")

    projector_type = _parse_projector_type(data["projector_type"])
    raw_origin = data.get("map_origin")
    origin = _parse_map_origin(raw_origin) if raw_origin is not None else None

    if projector_type != ProjectorType.LOCAL and origin is None:
        raise ValueError(
            f"Projector type '{projector_type.value}' requires 'map_origin' "
            f"(latitude, longitude) in: {proj}"
        )

    return MapBundleConfig(
        bundle_dir=osm.parent,
        osm_path=osm,
        projector_yaml_path=proj,
        projector_type=projector_type,
        map_origin=origin,
    )


def load_map_bundle(bundle_dir: Union[str, Path]) -> MapBundleConfig:
    directory = Path(bundle_dir)
    if not directory.is_dir():
        raise FileNotFoundError(
            f"Map bundle directory does not exist or is not a directory: {directory}"
        )

    osm_path = directory / "map.osm"
    if not osm_path.is_file():
        raise FileNotFoundError(f"Map bundle is missing 'map.osm': {osm_path}")

    projector_path = directory / "map_projector.yaml"
    if not projector_path.is_file():
        fallback_path = directory / "map_projector_info.yaml"
        if fallback_path.is_file():
            projector_path = fallback_path
        else:
            raise FileNotFoundError(
                "Map bundle is missing 'map_projector.yaml' (and fallback "
                f"'map_projector_info.yaml') in: {directory}"
            )

    cfg = load_map_bundle_files(osm_path, projector_path)
    return MapBundleConfig(
        bundle_dir=directory,
        osm_path=cfg.osm_path,
        projector_yaml_path=cfg.projector_yaml_path,
        projector_type=cfg.projector_type,
        map_origin=cfg.map_origin,
    )
