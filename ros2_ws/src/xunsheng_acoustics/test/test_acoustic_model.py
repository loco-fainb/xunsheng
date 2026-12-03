"""Unit tests for the seeded acoustic probability model."""

from dataclasses import asdict
from pathlib import Path

import pytest
from xunsheng_acoustics.map_geometry import PropagationFeatures
from xunsheng_acoustics.model import AcousticModel, wrap_angle
import yaml


def _model():
    config_path = Path(__file__).parents[1] / 'config' / 'acoustic_model.yaml'
    return AcousticModel(yaml.safe_load(config_path.read_text(encoding='utf-8')))


def test_observation_is_exactly_reproducible_by_id():
    features = PropagationFeatures('nlos', 4.0, 5)
    first = _model().sample(47, features, True, 2.9, 0.1, 0.2, 0.0)
    second = _model().sample(47, features, True, 2.9, 0.1, 0.2, 0.0)
    assert asdict(first) == asdict(second)


@pytest.mark.parametrize('condition', ['los', 'nlos'])
def test_public_values_stay_in_contract_ranges(condition):
    model = _model()
    features = PropagationFeatures(condition, 7.5, condition == 'nlos')
    for observation_id in range(200):
        sample = model.sample(observation_id, features, True, -3.0)
        assert 0.0 <= sample.quality <= 1.0
        assert 0.0 <= sample.detection_probability <= 1.0
        assert len(sample.peaks) <= 3
        assert sample.detected == bool(sample.peaks)
        for peak in sample.peaks:
            assert -3.141593 <= peak.bearing_rad < 3.141593
            assert 0.0 <= peak.strength <= 1.0
            assert 0.0 <= peak.confidence <= 1.0


def test_angle_wrap_is_half_open():
    assert wrap_angle(3.141592653589793) == pytest.approx(-3.141592653589793)
    assert wrap_angle(5.0 * 3.141592653589793) == pytest.approx(
        -3.141592653589793
    )
