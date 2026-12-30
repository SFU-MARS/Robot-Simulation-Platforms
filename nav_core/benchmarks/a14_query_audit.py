"""A1.4. Fixed-K comparison of CPU query windows to the identical full-grid operator.
Run from nav_core. No plant, no GPU, no changes to the solver or the archive.
"""
import argparse
import csv
import hashlib
import json
from collections import defaultdict
from pathlib import Path

import numpy as np

from benchmarks.a12_nav_pilot import make_nominal
from benchmarks.a14_window import Cpu, controller, obs, pick, prepare, scene_inputs


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def solve(cpu, plane, boxes, ids, threads):
    nodes, _ = cpu.solve(plane, None, None, boxes, ids, threads)
    assert np.isfinite(nodes).all()
    return nodes


def audit_case(case, paths, args):
    g, op, p, v0, _ = scene_inputs(case, (2, 1, 1))
    cpu = Cpu(args.lib, g, op, v0.dynamics_params)
    L = p.units.length
    world = obs.scene(case)['w']
    xy = np.stack(np.meshgrid(*g.axes()[:2], indexing='ij'), -1).reshape(-1, 2)*L
    dist = np.min([b.distance(xy) for b in world.boxes], 0)
    plane = ((dist-p.footprint_radius)/L).reshape(op.shape[:2]).astype(np.float32)
    assert op.center_weight_min > 0
    planner = make_nominal(p, 'pursuit')
    records = []
    with controller(p) as gate:
        for path in paths:
            group = path.parent.name
            for j, row in enumerate(json.loads(path.read_text())['rows']):
                x = np.array(row['x'])
                z = x*np.array([L, L, 1., L/p.units.time])
                u = [0., 0.] if group == 'sudden' else np.atleast_1d(planner.control(z, np.array(case['goal']))).tolist()
                q = prepare(gate, g, dict(state=z.tolist(), nominal=u))
                ids, back = np.unique(q['indices'].ravel(), return_inverse=True)
                w = q['w']
                np.testing.assert_allclose(w.sum(axis=-1), 1., atol=1.e-12, rtol=0)
                assert w.min() >= -1.e-12
                records.append((group, j, row, x, ids.astype(np.int32), back.reshape(q['indices'].shape), w))
    if not records:
        return
    union = np.unique(np.concatenate([a[4] for a in records]))
    for K in args.steps:
        # For a fixed scene and ell-start the entire K-sweep field is independent of the query.
        whole = cpu.boxes(records[0][3], union, K, 0, 0, full=True)
        ref = solve(cpu, plane, whole, union, args.threads)
        for group, j, row, x, ids, back, w in records:
            v = ref[np.searchsorted(union, ids)]
            h = w @ v[back].astype(float)
            a = pick(h, .04/L)
            # Complete rectangular stencil closure for a small K as a positive control.
            if K == 16:
                rect = cpu.boxes(x, ids, K, K, K)
                rect[:, 6] = 0
                rect[:, 7] = op.shape[2]
                np.testing.assert_array_equal(solve(cpu, plane, rect, ids, args.threads), v)
            for m, mt in ((2, 1), (8, 2)):
                b = cpu.boxes(x, ids, K, m, mt)
                small = solve(cpu, plane, b, ids, args.threads)
                ht = w @ small[back].astype(float)
                at = pick(ht, .04/L)
                archived = row['arms'][f'ell|{m},{mt}|{K}']
                err = (ht-h)*L
                slack = h[1:]*L - .8*h[0]*L - .008
                st = ht[1:]*L - .8*ht[0]*L - .008
                yield dict(case=case['id'], group=group, row=j, K=K, m=m, mt=mt,
                           archive_same=int(archived[0]==at), archive_abs=abs(ht[0]*L-archived[3]),
                           reference40=row['ref'], full=a, window=at, changed=int(a!=at),
                           h_full=h[0]*L, h_window=ht[0]*L, min_delta=err.min(), max_delta=err.max(),
                           max_node_abs=np.max(np.abs(small.astype(float)-v))*L,
                           max_slack_abs=np.abs(st-slack).max(),
                           choice_full_slack=slack[at] if at>=0 else None,
                           choice_window_slack=st[at] if at>=0 else None,
                           fails_rule=int(at>=0 and slack.max()>=0 and slack[at]<0),
                           lost_rule=int(a>=0 and slack.max()>=0 and st[a]<0),
                           sign_change=int(np.any((ht>0)!=(h>0))))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', required=True, type=Path)
    ap.add_argument('--lib', type=Path, default=Path('outputs/a14-window/cpu.so'))
    ap.add_argument('--steps', type=int, nargs='+', default=[16, 64, 128, 256])
    ap.add_argument('--threads', type=int, default=8)
    args = ap.parse_args()
    args.out.mkdir(exist_ok=False, parents=True)
    source = Path('outputs/a14-heldout/scenes.json')
    cases = {c['id']: c for c in json.loads(source.read_text())['cases']}
    paths = defaultdict(list)
    files = [source, args.lib, Path(__file__), Path('benchmarks/a14_cpu.cpp'), Path('benchmarks/a14_window.py')]
    for group in ('sudden', 'path'):
        for path in sorted(Path('outputs/a14-window', group).glob('*.json')):
            paths[path.stem].append(path)
            files.append(path)
    manifest = dict(steps=args.steps, threads=args.threads, sha256={str(f):digest(f) for f in files})
    (args.out/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
    with (args.out/'paired.csv').open('x') as f:
        writer = None
        for name in sorted(paths):
            rows = list(audit_case(cases[name], paths[name], args))
            if not rows:
                continue
            if writer is None:
                writer = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator='\n')
                writer.writeheader()
            writer.writerows(rows)
            f.flush()
            print(name,len(rows),'action changes',sum(r['changed'] for r in rows),flush=True)


if __name__ == '__main__':
    main()
