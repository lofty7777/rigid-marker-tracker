from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from rigid_tracker.targets import load_target


@pytest.fixture(scope="session")
def target():
    return load_target(Path(__file__).parents[1] / "configs" / "demo_target.json")


@pytest.fixture(scope="session")
def camera_matrix():
    return np.array(
        [[850.0, 0.0, 640.0], [0.0, 850.0, 360.0], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )


@pytest.fixture(scope="session")
def no_distortion():
    return np.zeros((5, 1), dtype=np.float64)
