"""Regression cases for the development-only face tolerance and offline geometry probe."""
import numpy as np
import pytest

from benchmarks.qbot_geometry import box_edges, disk_clearance, primitive_scene, span
from experiments.filter_batch import worlds
from nav_core.mapping import Face, OccupancyGrid, extract_obstacles
from nav_core.mapping.obstacles import _run_faces
from nav_core.robots import load_profile
from nav_core.safety import make_filter


def test_span_uses_contiguous_interior_and_excludes_contact():
    assert span([-1, 0, 1, 1, 1, 0, 1, 1]) == 2
    assert span([0, -1, 0]) == 0
    assert span([1, 1, 1]) == 2


def test_disk_distance_uses_cell_edges_and_segment_endpoints():
    grid = OccupancyGrid([0, 0], [1, 1], .1)
    grid.hits[0, 0] = 1
    face = Face(1, np.array([.1, 0]), np.array([.1, .1]), np.array([1, 0]))
    cells, fitted = disk_clearance(grid, [face], np.array([[.4, .5], [.2, .05]]), .08)
    np.testing.assert_allclose(cells, [.42, .02])
    np.testing.assert_allclose(fitted, cells)


def test_partial_wall_end_preserves_passage_with_one_cell_fit():
    # Lower wall of gap0.7. A 4 cm return on the far side affects the simplified chord.
    pts = np.array([[-.06, -1.78], [-.06, -.52], [-.06, -.48], [-.06, -.44], [-.06, -.40],
                    [-.06, -.36], [-.04, -.34], [0, -.34], [.04, -.34], [.06, -.36], [.06, -.4]])

    def free(z):
        return float(abs(z[0]) > .06 or z[1] > -.34)

    faces, _ = _run_faces(pts, False, free, .04, .04, .285, np.deg2rad(20))
    assert max(max(a[1], b[1]) for a, b, _ in faces) < .055  # opposite inflated boundary


def test_box_reference_and_tolerance_forwarding(v0_4d, monkeypatch):
    p = load_profile('qbot')
    world = worlds(p)['gap0.7']['w']
    grid = OccupancyGrid.from_profile(p)
    seen = []

    def capture(grid, **kw):
        seen.append(kw['tol'])
        return extract_obstacles(grid, **kw)

    monkeypatch.setattr('nav_core.safety.scene.extract_obstacles', capture)
    for tol in (None, 1.0):
        gate = make_filter(p, 'hj_cbf', v0_4d, face_tol_cells=tol, unknown='free', corners=False)
        gate.scene(np.zeros(4), grid)
    assert seen == [None, .04]
    for tol in (0, -1, np.inf, np.nan):
        with pytest.raises(ValueError, match='face_tol_cells'):
            make_filter(p, 'hj_cbf', v0_4d, face_tol_cells=tol)
    model = primitive_scene(gate, box_edges(world, p.footprint_radius))
    assert model.margin(np.zeros((1, 2)))[0] * p.units.length == pytest.approx(.065)
    assert model.hj_margin(np.zeros((1, 4)))[0] > 0


@pytest.mark.parametrize('angle', [0, .37, -1.2])
def test_short_wall_support_survives_partial_return(angle):
    """A shared endpoint and changes behind the visible lip should not rotate its supporting line."""
    c, s = np.cos(angle), np.sin(angle)
    rot = np.array([[c, s], [-s, c]])
    tip = np.array([[-.06, -1.78], [-.06, -.4], [-.06, -.36], [-.04, -.34], [0, -.34],
                    [.04, -.34], [.06, -.36]])

    def free(z):
        x, y = z @ rot.T
        return float(abs(x) > .06 or y > -.34)

    for last in ([.06, -.40], [.04, -.38]):
        pts = np.vstack([tip, last]) @ rot
        args = (pts, False, free, .04, .06, .285, np.deg2rad(20))
        before, _ = _run_faces(*args)
        fitted, _ = _run_faces(*args, short_face_support=True)
        assert len(fitted) == len(before) == 2
        a, b, normal = fitted[-1]
        np.testing.assert_allclose(normal @ rot.T, [0, 1], atol=1e-8)
        np.testing.assert_allclose((np.array([a, b]) @ rot.T)[:, 1], [-.055, -.055], atol=1e-8)
        assert np.max((pts - a) @ normal) <= -.285 + 1e-9


def test_short_support_requires_contiguous_evidence():
    from nav_core.mapping.obstacles import _supported_line
    pts = np.array([[0., 0], [.04, 0], [.08, 0], [.12, 0]])
    a, b, n = pts[0], np.array([.13, -.02]), np.array([0., 1.])
    # One intervening sample assigned to another edge breaks the evidence.
    assert _supported_line(a, b, n, pts, np.array([True, True, False, True]), .04, .285) is None
    owned = np.array([False, True, True, False])
    # a lies on the contour and may be shared with the previous face.
    assert _supported_line(a, b, n, pts, owned, .04, .285) is not None
    assert _supported_line(a, b, n, pts, owned, .04, 0.) is None


def test_fixed_state_changes_distinguish_raw_and_repaired_loss():
    from benchmarks.fit_trade import changes
    ds = [{}, {'geometry': dict(raw_mm=-2, prior_raw_mm=13, prior_full_mm=12), 'risk': {'h_mm': -3}},
          {'geometry': dict(raw_mm=2, prior_raw_mm=2, prior_full_mm=1), 'risk': {'h_mm': -1}}]
    a, b = changes(ds)
    assert a['raw_loss'] and a['full_loss'] and not a['window_loss']
    assert b['window_loss'] and not b['raw_loss'] and b['full_drop'] == 2


def test_rotated_gap_probe_uses_paired_map(v0_4d):
    from benchmarks.fit_probe import FITS, probe
    p = load_profile('qbot')
    gates = {k: make_filter(p, 'hj_cbf', v0_4d, corners=False, **kw) for k, kw in FITS.items()}
    args = p, gates, worlds(p)['gap0.7']['w'], .7, 15, 310, .01
    rows = list(probe(*args))
    assert list(probe(*args)) == rows
    assert len(rows) == 3
    assert all(0 <= r['missed_by_both'] <= r['false_open'] <= 2 for r in rows)
    assert all(0 <= r['false_block'] <= r['blocked_by_either'] <= 25 for r in rows)


@pytest.mark.parametrize('flag', [['--short-face-support'], ['--noise-std', '.01'], ['--face-tol-cells', '1'],
                                  ['--geometry-audit'], ['--dev-manifest', 'another.json']])
def test_geometry_experiments_cannot_override_test(monkeypatch, tmp_path, flag):
    import sys
    from benchmarks.run import main
    from benchmarks.scenarios import ROOT
    monkeypatch.setattr(sys, 'argv', ['run', '--robot', 'qbot', '--split', 'test', '--config',
                                      str(ROOT/'study.yaml'), '--methods', 'M5', '--out', str(tmp_path/'run'), *flag])
    with pytest.raises(SystemExit) as error:
        main()
    assert error.value.code == 2 and not (tmp_path/'run').exists()


def test_fit_diagnostics_do_not_change_trajectory(v0_4d, tmp_path):
    import json
    import yaml
    from benchmarks.run import episode
    from benchmarks.scenarios import ROOT
    p = load_profile('qbot')
    case = json.loads((ROOT/'scenarios/qbot_dev.json').read_text())['cases'][24]
    cfg = yaml.safe_load((ROOT/'study.yaml').read_text())
    cfg['safety']['short_face_support'] = True
    results = []
    for audit in (False, True):
        episode(p, worlds(p)[case['world']], case, dict(cfg, t_max=.3, noise_std=.01, geometry_audit=audit),
                'mppi', 'M4', v0_4d, tmp_path)
        results.append(json.loads((tmp_path/'qbot_dev_024_M4.json').read_text()))
    assert results[0]['trajectory'] == results[1]['trajectory']
    first, second, _ = results[1]['decisions']
    assert first['geometry']['prior_raw_mm'] is None
    assert second['geometry']['raw_mm'] == pytest.approx(second['risk']['h_mm'])
