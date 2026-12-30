"""Small deterministic parity and decision-branch checks for A1.4 P0."""
from pathlib import Path
import shutil
from types import SimpleNamespace

import numpy as np
import pytest

from benchmarks.a14_p0_local import build, check_boxes, check_plane
from benchmarks.a14_query_classes import classify
from benchmarks.a14_query_simd import build_simd
from benchmarks.a14_window import Cpu


def test_branch_for_mismatched_action():
    row = dict(window='5', full='7', choice_full_slack='-0.01', fails_rule='1')
    assert classify(row) == 'margin'
    assert classify(dict(row, window='7')) == 'fallback'
    assert classify(dict(row, window='0', full='0', choice_full_slack='0.002')) == 'nominal'
    with pytest.raises(AssertionError):
        classify(dict(row, fails_rule='0'))


def test_scalar_simd_endpoint_bits(tmp_path):
    info = Path('/proc/cpuinfo')
    if not shutil.which('g++') or not info.exists() or 'avx2' not in info.read_text():
        pytest.skip('The query audit needs g++ and AVX2')
    if not Path('benchmarks/a14_cpu.cpp').is_file():
        pytest.skip('Run the audit from nav_core')
    rng = np.random.default_rng(802)
    nx, ny, nv, nt = shape = (16, 34, 4, 10)
    op = SimpleNamespace(shape=shape, bt=.2, bv=.21, dx=.05, dy=.05,
                         cx=rng.uniform(-.15, .15, (nv,nt)), cy=rng.uniform(-.2, .2, (nv,nt)))
    pairs = []
    for make in (build, build_simd):
        out = tmp_path/make.__name__
        out.mkdir()
        pairs.append([Cpu(lib, None, op, {}) for lib in make(out)])
    # The final box spans multiple vector lanes, a scalar tail and the heading seam.
    b = np.empty((256, 8), dtype=np.int32)
    b[:3] = 1, nx-1, 1, ny-1, 0, nt, 0, nv
    b[3:19] = 1, nx-2, 2, ny-3, -3, 6, 0, nv-1
    b[19:] = 3, nx-4, 5, ny-6, -1, 3, 1, nv-1
    x, y, v, t = np.indices(shape)
    ids = np.flatnonzero((x>=3)&(x<nx-4)&(y>=5)&(y<ny-6)&
                         ((t+1)%nt<4)&(v>=1)&(v<nv-1)).astype(np.int32)
    check_boxes(b, shape, ids)
    for scale in (.018, 1e-39):
        plane = rng.uniform(-scale, scale, shape[:2]).astype(np.float32)
        check_plane(pairs[0][0], plane)
        for n in (3,4,21,256):
            for scalar, vector in zip(*pairs):
                a, b_out = [cpu.solve(plane, None, None, b[:n], ids, 1)[0]
                            for cpu in (scalar, vector)]
                assert np.isfinite(a).all()
                np.testing.assert_array_equal(a.view('u4'), b_out.view('u4'))
