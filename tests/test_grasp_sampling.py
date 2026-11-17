"""Checks for the configured object-placement regions."""

from types import SimpleNamespace

import numpy as np
import pytest

from h1_2_wbc.tasks.grasp_sampling import sample_xy


@pytest.mark.parametrize("shape", ["rectangle", "ellipse"])
def test_samples_stay_in_configured_region(shape):
    region = SimpleNamespace(
        shape=shape, center=[0.2, -0.3], half_extents=[0.1, 0.05], radii=[0.1, 0.05]
    )
    rng = np.random.default_rng(123)
    points = np.array([sample_xy(region, rng) for _ in range(200)])
    normalized = (points - region.center) / region.radii
    if shape == "rectangle":
        assert np.all(np.abs(normalized) <= 1)
    else:
        assert np.all(np.sum(normalized**2, axis=1) <= 1)


def test_invalid_region_is_rejected():
    region = SimpleNamespace(shape="ellipse", center=[0.2, -0.3], radii=[0.1, 0])
    with pytest.raises(ValueError, match="radii"):
        sample_xy(region, np.random.default_rng(0))
