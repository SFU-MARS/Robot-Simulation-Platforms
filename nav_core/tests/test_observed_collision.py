import numpy as np
import pytest
from nav_core.mapping.occupancy import OccupancyGrid
from nav_core.mapping.collision import occupied_cell_level


def test_closed_square_and_circular_footprint_not_center_dilation():
    grid = OccupancyGrid([0, 0], [3, 3], 1.)
    grid.hits[0, 0] = 1
    xy = np.array([[.5, .5], [1., .5], [1.2, .5], [1.12, 1.16], [1.3, 1.4]])
    np.testing.assert_allclose(occupied_cell_level(grid, xy, .2), [-.7, -.2, 0., 0., .3], atol=1e-15)


def test_unknown_gap_is_not_filled_and_footprint_applied_once():
    grid = OccupancyGrid([0, 0], [5, 1], 1.)
    grid.hits[0, [0, 4]] = 1
    assert occupied_cell_level(grid, [2.5, .5], .2) == pytest.approx(1.3)
    assert occupied_cell_level(grid, [1.3, .5], .2) > 0


def test_translation_and_units():
    grid = OccupancyGrid([0, 0], [3, 3], 1.)
    grid.hits[1, 2] = 1
    xy = np.array([[1.4, 1.2], [2.7, 1.6], [3.4, 2.5]])
    ref = occupied_cell_level(grid, xy, .3)
    shifted = OccupancyGrid([-3., 7.], [.3, .3], .1)
    shifted.hits[1, 2] = 1
    np.testing.assert_allclose(occupied_cell_level(shifted, xy*.1+[-3, 7], .03), ref*.1, atol=1e-14)


def test_empty_map_and_invalid_radius():
    grid = OccupancyGrid([0, 0], [1, 1], .1)
    assert np.isinf(occupied_cell_level(grid, [0., 0.], .1))
    with pytest.raises(ValueError):
        occupied_cell_level(grid, [0., 0.], -.1)
