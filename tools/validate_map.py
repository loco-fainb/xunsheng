#!/usr/bin/env python3
"""Validate a ROS 2 map YAML and its PGM occupancy image."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
from typing import Any

import yaml


REQUIRED_KEYS = {
    "image",
    "mode",
    "resolution",
    "origin",
    "negate",
    "occupied_thresh",
    "free_thresh",
}


def _next_pgm_token(stream: Any) -> bytes:
    """Read one whitespace-delimited PGM token while skipping comments."""
    token = bytearray()
    while True:
        byte = stream.read(1)
        if not byte:
            break
        if byte == b"#":
            stream.readline()
            if token:
                break
            continue
        if byte.isspace():
            if token:
                break
            continue
        token.extend(byte)
    if not token:
        raise ValueError("unexpected end of PGM header")
    return bytes(token)


def read_pgm_header(path: Path) -> tuple[str, int, int, int]:
    """Return PGM magic, width, height, and maximum sample value."""
    with path.open("rb") as stream:
        magic = _next_pgm_token(stream).decode("ascii")
        if magic not in {"P2", "P5"}:
            raise ValueError(f"unsupported PGM magic {magic!r}; expected P2 or P5")
        width = int(_next_pgm_token(stream))
        height = int(_next_pgm_token(stream))
        max_value = int(_next_pgm_token(stream))
        if width <= 0 or height <= 0:
            raise ValueError("PGM dimensions must be positive")
        if not 0 < max_value <= 65535:
            raise ValueError("PGM maximum sample value must be in 1..65535")
        if magic == "P5":
            bytes_per_sample = 1 if max_value < 256 else 2
            payload = stream.read()
            expected = width * height * bytes_per_sample
            if len(payload) != expected:
                raise ValueError(
                    f"PGM payload is {len(payload)} bytes; expected {expected}"
                )
    return magic, width, height, max_value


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

    metadata = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
    if not isinstance(metadata, dict):
        raise ValueError("map YAML root must be a mapping")

    missing = sorted(REQUIRED_KEYS - metadata.keys())
    if missing:
        raise ValueError(f"map YAML is missing keys: {', '.join(missing)}")

    resolution = float(metadata["resolution"])
    if resolution <= 0:
        raise ValueError("map resolution must be positive")

    origin = metadata["origin"]
    if not isinstance(origin, list) or len(origin) != 3:
        raise ValueError("map origin must contain [x, y, yaw]")

    free_thresh = float(metadata["free_thresh"])
    occupied_thresh = float(metadata["occupied_thresh"])
    if not 0.0 <= free_thresh < occupied_thresh <= 1.0:
        raise ValueError("thresholds must satisfy 0 <= free < occupied <= 1")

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
