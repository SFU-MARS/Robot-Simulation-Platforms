"""Local checks for the positive-speed profile, the cluster handoff and the matched fit study."""
import json
import tarfile
from types import SimpleNamespace

import numpy as np
import pytest

from benchmarks.forward_qbot import forward_profile
from benchmarks.run import common_study, options
from experiments.filter_batch import worlds
from nav_core.robots import load_profile
from nav_core.sim import run_episode
from scripts.forward_v0 import bundle, check_config, validate_table


def test_profile_and_normalization():
    p, cfg = check_config()
    original = load_profile('qbot')
    assert p.phys == forward_profile(original).phys
    assert (p.sensor, p.map, p.footprint_radius, p.ctrl_dt, p.world) == (
        original.sensor, original.map, original.footprint_radius, original.ctrl_dt, original.world)
    assert p.base_value != original.base_value
    assert cfg['grid_min'][2] == cfg['dynamics_params']['vMin'] == .125
    assert cfg['grid_points'] == [385, 385, 11, 36]
    world = worlds(p)['arena']['w']
    planner = SimpleNamespace(control=lambda *args: np.array([-.5, 0.]))
    ep = run_episode(p, world, [-1.2,0.,0.], [1.2,-1.2], planner, t_max=.2)
    np.testing.assert_allclose(ep.traj[:, 3], .1)
    with pytest.raises(ValueError, match='speed'):
        run_episode(p, world, [-1.2,0.,0.,0.], [1.2,-1.2], planner, t_max=.2)


def test_packaged_solver(tmp_path):
    path = tmp_path/'job.tar.gz'
    bundle(path)
    with tarfile.open(path) as archive:
        names = archive.getnames()
        assert {'fast_brt/cli.py', 'fast_brt/__main__.py', 'compute_forward_v0.sh',
                'HJ_local_update/dynamics/dubins_4d.py'} <= set(names)
        assert all(s.endswith(('.py','.json','.sh')) for s in names)
        assert json.load(archive.extractfile('v0_dubins_4d_forward.json')) == check_config()[1]


def test_table_mismatch():
    _, cfg = check_config()
    n = np.array([3,3,2,4])
    cfg['grid_points'] = n.tolist()
    lo = np.array(cfg['grid_min'])
    value = SimpleNamespace(n=n, lo=lo, dx=(cfg['grid_max']-lo)/(n-[1,1,1,0]), periodic=[3],
                            dynamics=cfg['dynamics'], dynamics_params=cfg['dynamics_params'],
                            encoding='linear', alpha=20., horizon=cfg['lookback_length'],
                            meta=dict(solver='odp', accuracy='low', target_set_mode='brt'),
                            data=np.arange(np.prod(n), dtype=np.float32).reshape(n))
    validate_table(value, cfg)
    value.dynamics_params = dict(value.dynamics_params, vMin=-.25)
    with pytest.raises(ValueError, match='unexpected table'):
        validate_table(value, cfg)


def test_support_shifted_differs_only_in_feedback():
    mean = common_study()
    assert mean.pop('executed_feedback') == 'mean'
    cfg = common_study(feedback='shifted')
    assert cfg == mean
    for method in ('M4', 'M5'):
        _, kw = options(cfg, 'burger', method)
        assert kw['short_face_support'] and kw['primitive_extension']
        assert kw.get('window_extension', False) == (method=='M5')


def test_last_is_matched_for_both_filters():
    last = common_study(feedback='last')
    assert last.pop('executed_feedback') == 'last'
    assert last == common_study(feedback='shifted')
    with pytest.raises(ValueError):
        common_study(feedback='other')


def test_forward_install_rejects_wrong_digest_and_existing_file(tmp_path, monkeypatch):
    from hashlib import sha256
    from scripts import forward_v0

    p = SimpleNamespace(base_value='tables/test.npz')
    monkeypatch.setattr(forward_v0, 'ROOT', tmp_path)
    monkeypatch.setattr(forward_v0, 'check_config', lambda: (p, {}))
    checks = []
    monkeypatch.setattr(forward_v0, 'verify', lambda path: checks.append(path.read_bytes()))
    src = tmp_path/'test.npz'
    src.write_bytes(b'job output')
    record = tmp_path/'test.npz.sha256'
    record.write_text('wrong  test.npz\n')
    with pytest.raises(ValueError, match='SHA-256'):
        forward_v0.install(tmp_path)
    assert not checks and not (tmp_path/p.base_value).exists()
    record.write_text(sha256(src.read_bytes()).hexdigest()+'  test.npz\n')
    forward_v0.install(tmp_path)
    assert checks == [src.read_bytes()]
    with pytest.raises(FileExistsError):
        forward_v0.install(tmp_path)
    assert (tmp_path/p.base_value).read_bytes() == src.read_bytes()
