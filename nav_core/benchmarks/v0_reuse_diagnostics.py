"""Selected-case lower-order witnesses and fallback-removal controls.

Separate from the initializer-only main benchmark. No runtime changes.
"""
import argparse
import json
from pathlib import Path

import numpy as np

from benchmarks.a_scenarios import load_profile
from benchmarks.run import worker_inputs
from benchmarks.a_v0_reuse import problem, by_mask
from benchmarks.a_theory_validation import comparison, write_json


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--cases', nargs='+', default=['burger_A09','qbot_forward_A04'])
    args = ap.parse_args()
    root = Path('benchmarks/results/experiment_a/v0_reuse')
    records = []
    for name in args.cases:
        old = json.loads((Path('benchmarks/results/experiment_a/theory_validation')/(name+'.json')).read_text())
        original = json.loads((root/(name+'.json')).read_text())
        p, _, v0 = worker_inputs(old['robot'], load_profile(old['robot']).sensor.range)
        g, faces, ell, op = problem(old, v0)
        with np.load(root/(name+'.npz')) as a:
            U, J, W, inside = [a[k].copy() for k in ('U','joint','union','inside')]
        interior = np.ones(ell.shape, bool);interior[[0,-1]]=False;interior[:,[0,-1]]=False
        idx = np.unravel_index(np.argmin(np.where(interior,U,np.inf)),U.shape)
        state_indices = idx if len(g.shape)==4 else (idx[0],idx[1],idx[-1])
        state = [float(a[i]) for a,i in zip(g.axes(),state_indices)]
        # m = min ell is an invariant lower bound of the monotone reference.
        # U<m is therefore an actual lower-order counterexample independent
        # of treating an approximate joint iterate as exact J.
        witness = dict(index=list(map(int,idx)), model_state=state, U=float(U[idx]),
                       ell_min=float(ell.min()), U_minus_ell_min=float(U[idx]-ell.min()),
                       interpolated_winner=bool(inside[idx]),
                       below_bound_count=int(np.sum(interior & (U < ell.min()-1e-12))))
        reset = np.where(inside,U,ell)
        reset[[0,-1]]=ell[[0,-1]];reset[:,[0,-1]]=ell[:,[0,-1]]
        levels=[];Q=reset.copy()
        masks=dict(all=np.ones(ell.shape,bool),interpolated_winner=interior&inside,
                   fallback_winner=interior&~inside)
        for tol in (1e-6,1e-8):
            Q,stats=op.solve(Q,ell,tol=tol,budget=30000,mode='full_g')
            levels.append(dict(tolerance=tol,stats=stats,comparison=by_mask(Q,J,masks)))
        record=dict(id=name,witness=witness,
                    baseline=original['levels'][-1]['comparison']['all'],
                    fallback_reset=dict(description='Set U=ell only where the original min-winning face used fallback. Diagnostic; no proof of J<=U.',
                    levels=levels, changed_nodes=int(np.sum(interior&~inside&(U!=ell)))),
                    reference='Archived joint iterate at 1e-6, not exact J; tighter trial residual is not a reference-error bound.')
        records.append(record)
        print(name,json.dumps(record),flush=True)
    write_json(root/'diagnostics.json',dict(date='2026-12-23',cases=records))


if __name__=='__main__':main()
