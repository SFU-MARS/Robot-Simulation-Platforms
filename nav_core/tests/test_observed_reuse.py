import numpy as np
import pytest

from nav_core.mapping import OccupancyGrid
from nav_core.mapping.collision import occupied_cell_level
from nav_core.mapping.reuse import OccupiedLevelCache


def fixture():
    grid = OccupancyGrid((0., 0.), (1., 1.), .1)
    x, y = np.meshgrid(np.linspace(-.2, 1.2, 17), np.linspace(-.1, 1.1, 19))
    return grid, np.stack((x, y), -1), OccupiedLevelCache()


def test_evidence_and_unknown_free_changes_reuse_exact_geometry():
    grid, xy, cache = fixture();grid.hits[4, 4] = 1
    a, _ = cache.update(grid, xy, .12)
    grid.hits[4, 4] += 3;grid.passes[0, 0] = 2
    b, info = cache.update(grid, xy, .12)
    assert a is b and info['mode'] == 'reuse' and info['evaluated_cells'] == 0
    with pytest.raises(ValueError):b[0, 0] = 99


def test_additions_are_bitwise_equal_to_rebuild():
    grid, xy, cache = fixture();grid.hits[4, 4] = 1
    cache.update(grid, xy, .12)
    grid.hits[2, 7] = 1;grid.hits[8, 2] = 1
    level, info = cache.update(grid, xy, .12)
    assert info['mode'] == 'additions_only' and info['evaluated_cells'] == 2
    np.testing.assert_array_equal(level, occupied_cell_level(grid, xy, .12))


def test_deletion_via_new_free_evidence_rebuilds_instead_of_retaining_old_min():
    grid, xy, cache = fixture();grid.hits[4, 4] = grid.hits[8, 8] = 1
    old, _ = cache.update(grid, xy, .12)
    grid.passes[4, 4] = 10
    level, info = cache.update(grid, xy, .12)
    assert info['mode'] == 'rebuild' and info['removed_cells'] == 1
    assert np.any(level > old)
    np.testing.assert_array_equal(level, occupied_cell_level(grid, xy, .12))


@pytest.mark.parametrize('change', ['footprint', 'query', 'origin', 'resolution'])
def test_geometry_contract_change_invalidates_cache(change):
    grid, xy, cache = fixture();grid.hits[4, 4] = 1
    cache.update(grid, xy, .12);radius = .12
    if change == 'footprint':radius = .15
    if change == 'query':xy = xy + .03
    if change == 'origin':grid.origin = grid.origin + .1
    if change == 'resolution':grid.res = .15
    level, info = cache.update(grid, xy, radius)
    assert info['mode'] == 'rebuild'
    np.testing.assert_array_equal(level, occupied_cell_level(grid, xy, radius))


def test_empty_map_stays_empty_and_can_grow_again():
    grid, xy, cache = fixture()
    level, _ = cache.update(grid, xy, .12)
    assert np.isposinf(level).all()
    grid.hits[4, 4] = 1
    level, info = cache.update(grid, xy, .12)
    assert info['mode'] == 'additions_only' and np.isfinite(level).all()


def test_new_cell_can_leave_sampled_ell_unchanged_but_is_retained_for_later_deletion():
    grid, _, cache = fixture();grid.hits[0, 0] = 1
    xy=np.array([[.05,.05],[.08,.07]])
    old, first=cache.update(grid,xy,.12)
    grid.hits[9,9]=1
    same, info=cache.update(grid,xy,.12)
    np.testing.assert_array_equal(same,old)
    assert not info['ell_changed'] and info['revision']==first['revision']
    grid.passes[0,0]=10
    changed, info=cache.update(grid,xy,.12)
    assert info['mode']=='rebuild' and info['removed_cells']==1
    assert np.all(changed>old)
    np.testing.assert_array_equal(changed,occupied_cell_level(grid,xy,.12))
