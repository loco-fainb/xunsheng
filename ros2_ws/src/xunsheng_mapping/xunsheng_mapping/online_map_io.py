"""Serialize the online OccupancyGrid snapshot without a map-server process."""

import math
from pathlib import Path

import numpy as np
import yaml


def save_occupancy_grid(message, output_prefix):
    """Write a trinary PGM/YAML pair from one live OccupancyGrid message."""
    if message is None or message.info.width <= 0 or message.info.height <= 0:
        raise ValueError('a non-empty online OccupancyGrid is required')
    width, height = int(message.info.width), int(message.info.height)
    data = np.asarray(message.data, dtype=np.int16)
    if data.size != width * height:
        raise ValueError('OccupancyGrid data length does not match its dimensions')
    grid = data.reshape(height, width)
    pixels = np.full(grid.shape, 205, dtype=np.uint8)
    pixels[(grid >= 0) & (grid <= 19)] = 254
    pixels[grid >= 65] = 0
    # PGM rows begin at the top, while OccupancyGrid row zero is at its origin.
    raster = np.flipud(pixels).tobytes()
    output_prefix = Path(output_prefix)
    output_prefix.parent.mkdir(parents=True, exist_ok=True)
    image_name = output_prefix.name + '.pgm'
    with (output_prefix.parent / image_name).open('wb') as stream:
        stream.write(f'P5\n{width} {height}\n255\n'.encode('ascii'))
        stream.write(raster)
    q = message.info.origin.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                     1 - 2 * (q.y * q.y + q.z * q.z))
    metadata = {
        'image': image_name,
        'mode': 'trinary',
        'resolution': float(message.info.resolution),
        'origin': [float(message.info.origin.position.x),
                   float(message.info.origin.position.y), yaw],
        'negate': 0,
        'occupied_thresh': 0.65,
        'free_thresh': 0.196,
    }
    yaml_path = output_prefix.with_suffix('.yaml')
    yaml_path.write_text(yaml.safe_dump(metadata, sort_keys=False), encoding='utf-8')
    return yaml_path
