#!/usr/bin/env python3
"""Validate a ROS 2 map YAML and its PGM occupancy image."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import sys
from typing import Any

# This tool also runs before the first ROS workspace build.
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws/src/xunsheng_acoustics"))
from xunsheng_acoustics.map_assets import load_metadata, read_raster  # noqa: E402


def read_pgm_header(path: Path) -> tuple[str, int, int, int]:
    """Return header values only for maps the runtime can load."""
    width, height, _ = read_raster(path)
    return "P5", width, height, 255


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def validate_map(yaml_path: Path) -> dict[str, Any]:
    yaml_path = yaml_path.resolve()
    if not yaml_path.is_file():
        raise FileNotFoundError(f"map YAML does not exist: {yaml_path}")

    metadata = load_metadata(yaml_path)
    resolution = float(metadata["resolution"])
    origin = metadata["origin"]
    image_path = (yaml_path.parent / str(metadata["image"])).resolve()
    if not image_path.is_file():
        raise FileNotFoundError(f"map image does not exist: {image_path}")

    magic, width, height, max_value = read_pgm_header(image_path)
    return {
        "yaml": str(yaml_path),
        "image": str(image_path),
        "mode": str(metadata["mode"]),
        "resolution_m_per_pixel": resolution,
        "origin": [float(value) for value in origin],
        "width_pixels": width,
        "height_pixels": height,
        "width_m": width * resolution,
        "height_m": height * resolution,
        "pgm_magic": magic,
        "pgm_max_value": max_value,
        "yaml_sha256": sha256(yaml_path),
        "image_sha256": sha256(image_path),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map_yaml", type=Path)
    parser.add_argument("--json", action="store_true", help="emit JSON")
    args = parser.parse_args()
    report = validate_map(args.map_yaml)
    if args.json:
        print(json.dumps(report, ensure_ascii=False, indent=2))
    else:
        print(
            "Map OK: "
            f"{report['width_pixels']}x{report['height_pixels']} px, "
            f"{report['width_m']:.2f}x{report['height_m']:.2f} m"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
