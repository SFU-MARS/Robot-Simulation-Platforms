"""Prepare an isolated ODP job and verify its result before installing the new QBot primitive."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import tarfile
import tempfile

import numpy as np

from nav_core.robots import ROBOTS_DIR, load_profile
from nav_core.safety import load_v0, make_filter

ROOT = ROBOTS_DIR.parent
CONFIG = ROBOTS_DIR/'v0_dubins_4d_forward.json'
PROFILE = 'qbot_forward'


def check_config():
    p = load_profile(PROFILE).require_ready()
    cfg = json.loads(CONFIG.read_text())
    u = p.units
    vmin = float(u.speed_to_model(p.phys['v_min']))
    amax = float(u.accel_to_model(p.phys['a_max']))
    expected = dict(vMin=vmin, vMax=1., wMax=1., aMax=amax, uMode='max')
    if (cfg['dynamics'] != 'dubins_4d' or cfg['dynamics_params'] != expected or
            not 0 < vmin < 1 or cfg['grid_min'][2] != vmin or cfg['grid_max'][2] != 1. or
            cfg['periodic_dims'] != [3] or cfg['target_set_mode'] != 'brt'):
        raise ValueError('forward profile and V0 speed grid or parameter mismatch')
    dx = (np.array(cfg['grid_max'])-cfg['grid_min'])/(np.array(cfg['grid_points'])-[1,1,1,0])
    bound = .8/np.sum([1., 1., amax, 1.]/dx)
    steps = cfg['lookback_length']/cfg['t_step']
    if not 0 < cfg['t_step'] <= bound or not np.isclose(steps, round(steps)):
        raise ValueError('invalid CFL step or horizon')
    return p, cfg


def bundle(dest):
    check_config()
    fast = ROOT/'fast-brt'
    if not (fast/'HJ_local_update/dynamics/dubins_4d.py').is_file():
        raise FileNotFoundError('initialize the fast-brt/HJ_local_update submodule')
    dest.parent.mkdir(parents=True, exist_ok=True)
    script = Path(__file__).with_name('compute_forward_v0.sh')
    with tarfile.open(dest, 'w:gz', format=tarfile.GNU_FORMAT) as archive:
        for path in [CONFIG, script]:
            archive.add(path, arcname=path.name)
        for folder in ('fast_brt', 'HJ_local_update'):
            for path in sorted((fast/folder).rglob('*.py')):
                if path.is_file() and not path.is_symlink() and not any(
                        part.startswith('.') for part in path.relative_to(fast).parts):
                    archive.add(path, arcname=str(path.relative_to(fast)))
    print('ODP bundle', dest)


def validate_table(v, cfg):
    if (v.dynamics != cfg['dynamics'] or v.dynamics_params != cfg['dynamics_params']
            or v.encoding != 'linear' or v.alpha != 20 or v.meta.get('accuracy') != 'low'
            or v.meta.get('target_set_mode') != 'brt' or v.meta.get('solver') != 'odp'
            or v.horizon != cfg['lookback_length'] or v.periodic != cfg['periodic_dims']
            or not np.array_equal(v.n, cfg['grid_points']) or not np.array_equal(v.lo, cfg['grid_min'])
            or not np.allclose(v.lo+v.dx*(v.n-[1,1,1,0]), cfg['grid_max'], atol=1e-10, rtol=0)
            or v.data.dtype != np.float32 or not np.isfinite(v.data).all() or np.ptp(v.data) <= 0):
        raise ValueError('unexpected table, grid, dynamics, solver or values')


def verify(path):
    p, cfg = check_config()
    v = load_v0(path.resolve())
    validate_table(v, cfg)
    make_filter(p, 'hj_cbf', v, corners=False, primitive_extension=True)
    print('Verified', path, v.data.shape, v.dynamics_params)


def install(folder):
    p, _ = check_config()
    dest = ROOT/p.base_value
    src = folder/dest.name
    expected, name = (folder/(dest.name+'.sha256')).read_text().split()
    if name != dest.name:
        raise ValueError('unexpected checksum filename')
    dest.parent.mkdir(exist_ok=True, parents=True)
    # Validate the exact bytes that will be installed. Never replace an existing table.
    with tempfile.TemporaryDirectory(dir=dest.parent) as tmp:
        staged = Path(tmp)/dest.name
        shutil.copyfile(src, staged)
        h = hashlib.sha256()
        with staged.open('rb') as f:
            for chunk in iter(lambda: f.read(1 << 20), b''):
                h.update(chunk)
        if h.hexdigest() != expected:
            raise ValueError('SHA-256 mismatch')
        verify(staged)
        os.link(staged, dest)
    print('Installed', dest)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    op = ap.add_mutually_exclusive_group(required=True)
    op.add_argument('--bundle', type=Path, help='write a tar.gz containing the solver sources and forward config')
    op.add_argument('--install', type=Path, help='directory containing the .npz and .npz.sha256 from mars-14')
    op.add_argument('--verify', action='store_true', help='reload the installed profile table')
    args = ap.parse_args()
    if args.bundle:
        bundle(args.bundle)
    elif args.install:
        install(args.install)
    else:
        verify(ROOT/load_profile(PROFILE).base_value)
