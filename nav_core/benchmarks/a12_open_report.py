"""Summarize matched open-loop publications and candidate diagnostics."""
import argparse
from collections import Counter
from pathlib import Path
from statistics import median

import numpy as np

from benchmarks.a12_native import read
from benchmarks.a_theory_validation import sha, write_json


def phase_summary(trials):
    queries = [q for t in trials for q in t['stream']['queries']]
    changed = [q for t in trials for q in t['stream']['queries']
               if q['scan'] and t['scans'][q['scan']]['geometry']['ell_changed']]
    jobs = [j for t in trials for j in t['stream']['jobs']]
    scans = [s for t in trials for s in t['scans'][1:] if s['geometry']['ell_changed']]
    latency = [j['latency_s'] for j in jobs if j['status']=='published' and j['stats']['action']!='reuse']
    return dict(queries=dict(Counter(q['status'] for q in queries)),
                changed_ticks=len(changed), changed_available=sum(q['status']=='available' for q in changed),
                all_published=all(t['all_published'] for t in trials),
                publications=len(latency), late=sum(v>.1 for v in latency),
                jitter_max_s=max(q['jitter_s'] for q in queries), latency_s=latency,
                median_s=median(latency), max_s=max(latency),
                median_frontend_s={k:median(s[k] for s in scans) for k in (
                    'ready_s','dynamics_s','raycast_s','mapping_s','geometry_s')},
                startup_median_s=median(t['boot']['total_s'] for t in trials))


def report(folder, analysis, native):
    accepted = read(folder/'acceptance.json')
    assert accepted['numerical'] and all(sha(folder/k)==v for k,v in accepted['hashes'].items())
    protocol = read(folder/'protocol.json')
    assert all(sha(f)==h for f,h in protocol['inputs'].items())
    assert sha(native/'acceptance.json') in protocol['inputs'].values()
    diag = read(analysis)
    assert diag['source']==sha('benchmarks/a12_candidate.py')
    assert diag['library'] in protocol['inputs'].values()
    summary = {}
    for name in protocol['cases']:
        data = diag['cases'][name]
        initial = data['boot']
        adds = data['additions']
        for a in adds:
            assert a['repaired']['negative_residual']<=a['candidate']['negative_residual']
            assert a['repaired']['certified'] and a['final']['certified']
        deterministic = read(folder/f'{name}_deterministic.json')
        assert deterministic['boot']['raw']==read(native/name/'inputs.json')['events'][0]['raw_sha']
        for a in adds:
            assert a['W'] in [r['W'] for r in deterministic['audits']]
        trials = [[read(folder/f'{name}_p{phase}_{rep}.json') for rep in range(protocol['repeats'])]
                  for phase in protocol['phases_ms']]
        for t in [deterministic]+sum(trials, []):
            assert all(r['audit']['passed'] and r['audit']['certificate']['certified'] for r in t['audits'])
        with np.load(native/name/'coefficients.npz') as z:
            alpha = float(np.min(np.maximum(abs(z['cx']), abs(z['cy']))))
            m = max(read(native/name/'inputs.json')['contract']['grid']['shape'][:2])-2
        summary[name] = dict(boot=initial, additions=len(adds),
            residual_log10_factor=float(np.log10(m)-m*np.log10(alpha)),
            max_sweep_allowance=max(a['sweep_allowance'] for a in adds),
            max_witness_allowance=max(a['witness_allowance'] for a in adds),
            candidate_signs=sum(a['candidate_signs'] for a in adds),
            candidate_max_abs=max(a['candidate_max_abs'] for a in adds),
            phases={str(p):phase_summary(t) for p,t in zip(protocol['phases_ms'],trials) if t})
    return summary


if __name__=='__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--run', type=Path, required=True)
    ap.add_argument('--native', type=Path, required=True)
    ap.add_argument('--out', type=Path, required=True)
    args = ap.parse_args()
    if not __debug__:
        raise RuntimeError('enable assertions')
    analysis = args.run/'candidate/diagnostics.json'
    data = report(args.run/'open', analysis, args.native)
    args.out.mkdir(parents=True, exist_ok=False)
    write_json(args.out/'summary.json', dict(cases=data, candidate=sha(analysis),
               open_loop=sha(args.run/'open/acceptance.json'), source=sha(__file__)))

