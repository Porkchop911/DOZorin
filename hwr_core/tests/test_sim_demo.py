"""The demo's vectorised lidar has to see what the plain simulator sees."""
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / "tools"))
from sim2d import Sim2D  # noqa: E402
from sim_demo import FastSim, coverage, lab_world, Run  # noqa: E402


def test_vectorised_scan_matches_the_simulator():
    world = lab_world()
    for x, y, yaw in ((-2.6, 1.1, -0.5), (2.2, -1.6, 2.2), (0.2, 0.0, 0.0)):
        angles, slow = Sim2D(world, x=x, y=y, yaw=yaw).scan()
        fast_angles, fast = FastSim(world, x=x, y=y, yaw=yaw).scan()
        assert np.allclose(angles, fast_angles)
        # rounding at a cell edge may move a hit by one ray step (2.5 cm)
        assert np.mean(np.abs(slow - fast) < 0.026) > 0.99


def test_one_look_around_maps_the_visible_part():
    run = Run(seed=1)
    before = coverage(run)
    run.look_around()
    assert coverage(run) > max(before, 0.4)
    assert run.error()[0] < 0.10
