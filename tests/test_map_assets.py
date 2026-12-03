from pathlib import Path

import pytest

from tools.validate_map import read_pgm_header, validate_map


PROJECT_ROOT = Path(__file__).resolve().parents[1]
MAP_YAML = PROJECT_ROOT / "existing_map" / "apartment_v9_furnished_map.yaml"


def test_existing_map_metadata_and_dimensions():
    report = validate_map(MAP_YAML)

    assert report["mode"] == "trinary"
    assert report["resolution_m_per_pixel"] == pytest.approx(0.05)
    assert report["origin"] == pytest.approx([-1.5, -3.2, 0.0])
    assert report["width_pixels"] == 333
    assert report["height_pixels"] == 278
    assert report["width_m"] == pytest.approx(16.65)
    assert report["height_m"] == pytest.approx(13.90)


def test_pgm_parser_rejects_truncated_binary_payload(tmp_path):
    broken = tmp_path / "broken.pgm"
    broken.write_bytes(b"P5\n2 2\n255\n\x00\x01")

    with pytest.raises(ValueError, match="payload"):
        read_pgm_header(broken)
