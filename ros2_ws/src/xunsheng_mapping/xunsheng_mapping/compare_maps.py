"""Score an online map against a hidden reference map after offline alignment."""

import argparse
import json
import math
from pathlib import Path

import numpy as np
import yaml


def load_trinary_map(yaml_path):
    """Load a trinary PGM occupancy map as free, occupied, and unknown cells."""
    yaml_path = Path(yaml_path)
    metadata = yaml.safe_load(yaml_path.read_text(encoding='utf-8'))
    if metadata.get('mode') != 'trinary' or metadata.get('negate') != 0:
        raise ValueError(f'{yaml_path}: expected a non-negated trinary map')
    image_path = yaml_path.parent / metadata['image']
    with image_path.open('rb') as stream:
        tokens = []
        while len(tokens) < 4:
            token = bytearray()
            while True:
                value = stream.read(1)
                if not value:
                    raise ValueError(f'{image_path}: incomplete PGM header')
                if value == b'#' and not token:
                    stream.readline()
                elif value.isspace():
                    if token:
                        tokens.append(bytes(token))
                        break
                else:
                    token.extend(value)
        magic, width, height, maximum = tokens
        if magic != b'P5' or maximum != b'255':
            raise ValueError(f'{image_path}: expected 8-bit binary P5 PGM')
        raster = stream.read()
    width, height = int(width), int(height)
    if len(raster) != width * height:
        raise ValueError(f'{image_path}: raster size mismatch')
    gray = np.frombuffer(raster, dtype=np.uint8).reshape(height, width)
    occupancy = 1.0 - gray.astype(np.float32) / 255.0
    state = np.full(gray.shape, -1, dtype=np.int8)
    state[occupancy <= float(metadata['free_thresh'])] = 0
    state[occupancy >= float(metadata['occupied_thresh'])] = 1
    return metadata, state


def compare_maps(reference_yaml, online_yaml, initial_pose):
    """Compare maps after using the known robot start pose only for offline alignment.

    The SLAM map frame is assumed to begin at the robot's initial frame. The
    reference map and initial world pose are evaluation-only inputs. They are
    never passed to mapping, exploration, or navigation nodes.
    """
    reference, ref = load_trinary_map(reference_yaml)
    online, mapped = load_trinary_map(online_yaml)
    resolution = float(reference['resolution'])
    if not math.isclose(float(online['resolution']), resolution, abs_tol=1e-9):
        raise ValueError('reference and online map resolutions must match')
    start_x, start_y, start_yaw = map(float, initial_pose)
    ref_origin = reference['origin']
    online_origin = online['origin']
    ref_h, ref_w = ref.shape
    online_h, online_w = mapped.shape
    row, col = np.indices((ref_h, ref_w), dtype=np.float64)
    world_x = float(ref_origin[0]) + (col + 0.5) * resolution
    world_y = float(ref_origin[1]) + (ref_h - row - 0.5) * resolution
    dx, dy = world_x - start_x, world_y - start_y
    cos_yaw, sin_yaw = math.cos(start_yaw), math.sin(start_yaw)
    local_x = cos_yaw * dx + sin_yaw * dy
    local_y = -sin_yaw * dx + cos_yaw * dy
    online_col = np.floor((local_x - float(online_origin[0])) / resolution).astype(int)
    online_row = online_h - 1 - np.floor(
        (local_y - float(online_origin[1])) / resolution
    ).astype(int)
    inside = ((online_row >= 0) & (online_row < online_h)
              & (online_col >= 0) & (online_col < online_w))
    prediction = np.full(ref.shape, -1, dtype=np.int8)
    prediction[inside] = mapped[online_row[inside], online_col[inside]]
    ref_known = ref >= 0
    pred_known = prediction >= 0
    evaluated = ref_known & pred_known
    ref_occ = ref == 1
    pred_occ = prediction == 1
    tp = int(np.count_nonzero(evaluated & ref_occ & pred_occ))
    fp = int(np.count_nonzero(evaluated & ~ref_occ & pred_occ))
    fn = int(np.count_nonzero(evaluated & ref_occ & ~pred_occ))
    tn = int(np.count_nonzero(evaluated & ~ref_occ & ~pred_occ))
    occupied_union = tp + fp + fn
    free_union = tn + fp + fn
    total_ref_known = int(np.count_nonzero(ref_known))
    known_coverage = int(np.count_nonzero(evaluated)) / max(total_ref_known, 1)
    return {
        'reference_map': str(Path(reference_yaml)),
        'online_map': str(Path(online_yaml)),
        'offline_alignment_initial_pose': [start_x, start_y, start_yaw],
        'resolution_m': resolution,
        'reference_known_cells': total_ref_known,
        'jointly_known_cells': int(np.count_nonzero(evaluated)),
        'known_space_coverage': known_coverage,
        'occupied_iou': tp / occupied_union if occupied_union else None,
        'free_iou': tn / free_union if free_union else None,
        'known_cell_accuracy': (tp + tn) / max(tp + fp + fn + tn, 1),
        'occupied_precision': tp / (tp + fp) if tp + fp else None,
        'occupied_recall': tp / (tp + fn) if tp + fn else None,
        'confusion': {'occupied_true_positive': tp, 'occupied_false_positive': fp,
                      'occupied_false_negative': fn, 'free_true_negative': tn},
    }


def main(argv=None):
    """Write an offline map-comparison JSON report."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('reference_map', type=Path)
    parser.add_argument('online_map', type=Path)
    parser.add_argument('--initial-pose', nargs=3, type=float, required=True,
                        metavar=('X', 'Y', 'YAW'))
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    report = compare_maps(args.reference_map, args.online_map, args.initial_pose)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    print(json.dumps(report, indent=2))
