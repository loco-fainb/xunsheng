"""Validate the map formats supported by the acoustic geometry and CLI."""

import math
from pathlib import Path

import yaml


def load_metadata(path):
    """Read a non-negated, axis-aligned trinary occupancy map description."""
    data = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    if not isinstance(data, dict):
        raise ValueError('map YAML root must be a mapping')
    required = {'image', 'mode', 'resolution', 'origin', 'negate', 'occupied_thresh',
                'free_thresh'}
    if missing := required.difference(data):
        raise ValueError(f"map YAML is missing keys: {', '.join(sorted(missing))}")
    if not isinstance(data['image'], str) or not data['image'].strip():
        raise ValueError('map image must be a non-empty path')
    if data['mode'] != 'trinary' or data['negate'] != 0:
        raise ValueError('expected mode trinary and negate 0')
    origin = data['origin']
    if not isinstance(origin, list) or len(origin) != 3:
        raise ValueError('map origin must contain [x, y, yaw]')
    for value in [*origin, data['resolution'], data['free_thresh'], data['occupied_thresh']]:
        if type(value) not in (int, float) or not math.isfinite(value):
            raise ValueError('map geometry and thresholds must be finite numbers')
    if origin[2] != 0:
        raise ValueError('rotated map origins are not supported')
    if data['resolution'] <= 0:
        raise ValueError('map resolution must be positive')
    if not 0 <= data['free_thresh'] < data['occupied_thresh'] <= 1:
        raise ValueError('thresholds must satisfy 0 <= free < occupied <= 1')
    return data


def _token(stream):
    token = bytearray()
    while True:
        byte = stream.read(1)
        if not byte:
            raise ValueError('unexpected end of PGM header')
        if byte == b'#' and not token:
            stream.readline()
        elif byte.isspace():
            if token:
                return bytes(token)
        else:
            token.extend(byte)


def read_raster(path):
    """Read one 8-bit P5 raster, consuming exactly one separator after maxval."""
    with Path(path).open('rb') as stream:
        if _token(stream) != b'P5':
            raise ValueError('expected binary P5 PGM')
        dimensions = [_token(stream) for _ in range(3)]
        if not all(value.isdigit() for value in dimensions):
            raise ValueError('invalid PGM dimensions or maximum sample value')
        width, height, maximum = map(int, dimensions)
        if width <= 0 or height <= 0 or maximum != 255:
            raise ValueError('expected positive dimensions and PGM maximum 255')
        pixels = stream.read()
    if len(pixels) != width * height:
        raise ValueError(f'PGM payload is {len(pixels)} bytes, expected {width * height}')
    return width, height, pixels
