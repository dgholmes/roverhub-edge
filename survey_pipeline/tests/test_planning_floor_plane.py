"""planning_grid.py fits the floor plane where the robot walked first.

The 2026-12-16 COEX B1 survey: levelled to 0.012 deg on the server, yet its
whole cloud held enough returns below the floor (glass, polished stone) that
the robot's own whole-cloud plane fit called the map "still tilted after
levelling" and refused the planning grid."""
import importlib.util
import math
import sys
from pathlib import Path

import numpy as np

_PATH = Path(__file__).resolve().parents[1] / "map_prep" / "planning_grid.py"
sys.path.insert(0, str(_PATH.parent))  # it imports its siblings by bare name, as the pipeline loads it
_spec = importlib.util.spec_from_file_location("planning_grid_under_test", _PATH)
pg = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(pg)


def _scene(seed=0):
    rng = np.random.default_rng(seed)
    floor = np.column_stack([rng.uniform(0, 20, 60_000), rng.uniform(0, 6, 60_000), rng.normal(-0.75, 0.01, 60_000)])
    # Reflections: a sloped sheet of returns below and beyond the floor, over a far bigger area.
    xy = rng.uniform([-60, -40], [80, 60], (400_000, 2))
    junk = np.column_stack([xy, -3.0 - 0.45 * xy[:, 0] + rng.normal(0, 0.05, len(xy))])
    t = np.linspace(0, 1, 400)
    track = np.column_stack([t * 100, 1 + 18 * t, 3 + 0.5 * np.sin(t * 20), np.zeros_like(t)])
    return np.vstack([floor, junk]), track


def test_the_walked_floor_mask_keeps_the_floor_under_the_path_only():
    cloud, track = _scene()
    mask = pg.walked_floor_mask(cloud, track)
    kept = cloud[mask]
    assert len(kept) > 40_000
    assert np.abs(kept[:, 2] + 0.75).max() < 1.3  # the band below the lidar, not the junk far down
    assert pg.walked_floor_mask(cloud, None).sum() == 0


def test_a_floor_with_junk_below_is_level_when_fitted_where_the_robot_walked():
    cloud, track = _scene()
    whole = pg.fit_floor_plane(cloud)
    walked = pg.fit_floor_plane(cloud[pg.walked_floor_mask(cloud, track)])
    assert whole is None or whole["tilt_deg"] > 5.0  # the trap
    assert walked is not None and walked["tilt_deg"] < 0.2
    assert math.isclose(walked["c"], -0.75, abs_tol=0.05)
