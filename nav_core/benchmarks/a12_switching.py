"""Offline seed coverage on the P3 pairs. No scheduling or publication changes."""
from argparse import ArgumentParser
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from benchmarks.a12_gap import pair, full, grid, obs, CudaJacobi, rectangles_plane, sha, write_json
from benchmarks.a12_native import read
from benchmarks.a_theory_validation import digest_array
from fast_brt.theory_reference import MonotoneReference
from HJ_local_update.common.leaking import get_leaking_set

INTERIOR = np.s_[1:-1, 1:-1]


def switch_mask(owner, op: MonotoneReference):
    """Does any neighbor with a nonzero stencil coefficient have a different owner?"""
    i = INTERIOR
    h = owner[i]
    mask = np.zeros_like(owner, dtype=bool)
    cross = mask[i]
    cross |= (op.cx > 0) & (owner[2:, 1:-1] != h)
    cross |= (op.cx < 0) & (owner[:-2, 1:-1] != h)
    cross |= (op.cy > 0) & (owner[1:-1, 2:] != h)
    cross |= (op.cy < 0) & (owner[1:-1, :-2] != h)
    if op.bt:
        for shift in (-1, 1):
            cross |= np.roll(h, shift, axis=-1) != h
    if op.bv:
        d = h[:, :, 1:] != h[:, :, :-1]
        cross[:, :, 1:] |= d
        cross[:, :, :-1] |= d
    return mask


def diagnose(op, terms, fields, joint, terminal_seed):
    union = np.minimum(*fields)
    ell = np.minimum(*terms)
    separate = np.minimum(*(op.step_numpy(w, t) for w, t in zip(fields, terms)))
    together = op.step_numpy(union, ell)
    delta = separate - together
    assert delta.min() >= -1e-12
    owner = fields[1] < fields[0]
    masks = dict(terminal=terminal_seed,
                 value=get_leaking_set(fields, None, SimpleNamespace(pDim=[3])),
                 switch=switch_mask(owner, op))
    # Check exact replication of the winning face's stencil using the joint cap.
    # Independent evaluations on nearly equal fields can invert order by roundoff.
    outside = ~masks['switch']
    winning = np.where(owner, op.step_numpy(fields[1], ell), op.step_numpy(fields[0], ell))
    assert np.array_equal(together[outside], winning[outside])
    fringe = delta[outside]
    print('outside:', fringe.min(), fringe.max(), np.count_nonzero(fringe), flush=True)
    assert fringe.max() == 0
    interaction = delta[INTERIOR] > 1e-10
    residual = abs(union[INTERIOR] - together[INTERIOR]) > 1e-10
    miss = (union[INTERIOR] > 0) & (joint[INTERIOR] <= 0)
    stats = dict(nonzero_outside=int(np.count_nonzero(fringe)), min_outside=float(fringe.min()),
                 n=int(miss.size), interaction=int(interaction.sum()), residual=int(residual.sum()),
                 miss=int(miss.sum()), masks={})
    for key, mask in masks.items():
        region = mask[INTERIOR]
        stats['masks'][key] = dict(nodes=int(region.sum()),
            hit=int((interaction & region).sum()), residual=int((residual & region).sum()),
            miss=int((miss & region).sum()))
    return stats


def run(library, prior, out):
    if not __debug__:
        raise ValueError('enable assertions')
    out.mkdir(exist_ok=False)
    gpu = CudaJacobi(library)
    base = read(prior)
    assert sha(library) == base['gpu']
    rows = []
    for name in ['burger_A15', 'qbot_forward_A15']:
        g, c, p, _ = grid(name)
        _, _, v0 = obs.worker_inputs(p.name, p.sensor.range)
        for old in base['rows']:
            if old['robot'] != p.name:
                continue
            angle, gap = old['angle'], old['gap']
            faces = pair(v0, angle, gap)
            planes = [rectangles_plane(g, f.rectangles(), v0.alpha) for f in faces]
            solutions = []
            for plane, check in zip(planes + [np.minimum(*planes)], old['checks']):
                ell, w, lo = full(gpu, c, plane)
                assert digest_array(ell) == check['ell'] and digest_array(w) == check['field']
                assert abs(w-lo).max() <= 1e-8
                solutions.append((ell, w))
            terms, exact = map(list, zip(*solutions[:2]))
            seed = get_leaking_set(terms, None, SimpleNamespace(pDim=[3]))
            raw = [obs.grid_min_value(v0, g, f).reshape(c.op.shape) for f in faces]
            item = dict(robot=p.name, angle=angle, gap=gap)
            for kind, fields in [('ideal', exact), ('raw', raw)]:
                row = diagnose(c.op, terms, fields, solutions[-1][1], seed)
                assert row['miss'] == old[kind]['miss']
                item[kind] = row
            rows.append(item)
            write_json(out/f'{p.name}_{angle}_{gap}.json', item)
            print(len(rows), p.name, angle, gap, flush=True)
    assert len(rows) == 48
    import HJ_local_update.common.leaking as leaking
    write_json(out/'switch.json', dict(rows=rows, prior=sha(prior), source=sha(Path(__file__)),
                                       leaking=sha(Path(leaking.__file__))))


if __name__ == '__main__':
    parser = ArgumentParser()
    for key in ('library', 'prior', 'out'):
        parser.add_argument('--'+key, type=Path, required=True)
    run(**vars(parser.parse_args()))
