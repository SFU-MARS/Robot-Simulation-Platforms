"""The ground-truth probe is offline and never supplies controls to M5."""
import numpy as np
import pytest

from benchmarks.loss_probe import best_clearance, turn_paths
from benchmarks.loss_summary import summarize
from nav_core.sim.world import Box, World


def test_turn_paths_include_start_and_use_body_frame():
    paths = turn_paths()
    assert paths.shape == (237, 41, 2)
    np.testing.assert_array_equal(paths[:, 0], 0.)
    np.testing.assert_allclose(paths[1, -1], [2., 0.])
    np.testing.assert_allclose(paths[2, -1], [np.sin(2), 1-np.cos(2)])
    world = World([Box((.1, .6), (1., .1), 0.)])
    z = np.array([1., 2., np.pi/2])
    assert best_clearance(z, paths[1:2], world, .1, .05) == pytest.approx(.05)
    assert best_clearance(z, paths, world, .1, .05) > .05


def test_loss_selects_dense_crossing_and_last_prior_turn():
    def row(t, h, dense, gap, slack):
        return dict(t=t, h_mm=h, dense_mm=dense, turn_gap_mm=gap, slack_mm=slack, map_delta_mm=-t, world_min_mm=1., rect_min_mm=2.)
    records = [row(0, 2., None, 4., .1), row(.05, .8, .01, 2.5, -.1),
               row(.1, .2, -.01, .1, -.2), row(.15, -.01, -.1, 8., .1)]
    result = summarize(records)
    assert result['loss'] == records[2]
    assert result['last_strict_s'] == result['last_turn_s'] == 0.
    assert result['worst_scene_change_mm'] == -.1


def test_same_point_probe_checks_world_and_grid_on_model_preferred_path():
    from benchmarks.loss_probe import geometry_at_contact
    from nav_core.mapping import OccupancyGrid
    grid = OccupancyGrid([0., 0.], [.6, .6], .2)
    grid.passes[:] = 1
    grid.hits[1, 1] = 3
    world = World([Box((.3, .3), (.1, .1), 0.)])
    points = np.array([[.3, .3], [.2, .3], [.05, .3], [.15, .3]])
    margins = np.array([[.02, .05], [.1, .08]])
    result = geometry_at_contact(grid, world, points, margins, 1., .03)
    assert result['xy_m'] == [.15, .3]
    assert result['world_mm'] == pytest.approx(20.)
    assert result['cell_square_mm'] == pytest.approx(20.)
    assert result['cell_center_mm'] == pytest.approx(120.)
    assert result['rectangle_mm'] == pytest.approx(80.)
    # A thin boundary can have positive distance again deep inside the obstacle.
    points[2:] = [[.18, .3], [.3, .3]]
    result = geometry_at_contact(grid, world, points, margins, 1., .03)
    assert result['sample'] == 0
    assert result['world_mm'] == pytest.approx(-10.)
    assert result['min_rectangle_to_sample_mm'] == pytest.approx(100.)


def test_dense_chord_detects_thin_rectangle_between_positive_endpoints():
    from types import SimpleNamespace
    from benchmarks.loss_probe import geometry_at_contact
    from nav_core.mapping import OccupancyGrid
    grid = OccupancyGrid([0., 0.], [.6, .6], .2)
    world = World([Box((.3, .3), (.1, .1), 0.)])
    points = np.array([[.166, .3], [.171, .3]])
    scene = SimpleNamespace(margin=lambda xy: np.abs(xy[:, 0]-.1685)-.0005)
    result = geometry_at_contact(grid, world, points, np.array([[.002, .002]]), 1., .03, scene)
    assert result['min_rectangle_to_sample_mm'] == pytest.approx(2.)
    assert result['chord_min_mm'] == pytest.approx(-.5)
    assert result['continuous_lower_mm'] == pytest.approx(-.55625)
