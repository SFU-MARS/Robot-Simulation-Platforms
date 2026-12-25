"""Summarize audited A1.2 replay costs and plot them; no PDE solves."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from benchmarks.a12_warm_update import OUT, BASE
from benchmarks.a12_observation import SELECTED
from benchmarks.a_theory_validation import sha, write_json


def report(out):
    accepted=json.loads((out/'acceptance.json').read_text());assert accepted['all_passed']
    results=[]
    for name in SELECTED:
        full=json.loads((out/(name+'_full.json')).read_text())['events']
        sparse=json.loads((out/(name+'_sparse.json')).read_text())['events']
        paired=[(f,s) for f,s in zip(full,sparse) if f['action']=='warm_update' and not f['synthetic_deletion']]
        assert all(f['tag']==s['tag'] for f,s in paired)
        def seconds(which):
            return [p[0]['cold']['stats']['seconds'] if which=='cold' else
                    p[0 if which=='full' else 1]['warm']['stats']['seconds'] for p in paired]
        def work(stage,phase):return sum(p[stage]['warm']['stats'][phase]['evaluations'] for p in paired)
        real=[r for r in full if not r['synthetic_deletion']]
        original=json.loads((BASE/(name+'_trace.json')).read_text())['events']
        scans=[(i,r) for i,r in enumerate(real) if original[i]['action']=='scan']
        with np.load(BASE/(name+'_slices.npz')) as z:
            rebuild_cells=sum(int(z['occ_'+str(i)].sum()) for i in range(len(real)))
            scan_rebuild_cells=sum(int(z['occ_'+str(i)].sum()) for i,r in scans)
        cell_work=sum(r['geometry']['evaluated_cells'] for r in real)
        audits=[r for r in accepted['cases'] if r['case']==name]
        initial=[e['initial_certificate']['positive_residual'] for r in audits if r['stage']=='full'
                 for e in r['events'] if e['initial_certificate'] is not None and not e['synthetic_deletion']]
        r=dict(case=name,changed_scan_updates=len(paired),
               solver_seconds={k:dict(median=float(np.median(seconds(k))),minimum=min(seconds(k)),maximum=max(seconds(k)))
                               for k in ['cold','full','sparse']},
               sparse_full_update_work_ratio={phase:work(1,phase)/work(0,phase) for phase in ['max','min']},
               geometry=dict(real_events=len(real),rebuild_cell_evaluations=rebuild_cells,cached_cell_evaluations=cell_work,
                             actual_scans=len(scans),scan_rebuild_cell_evaluations=scan_rebuild_cells,
                             scan_cached_cell_evaluations=sum(r['geometry']['evaluated_cells'] for i,r in scans),
                             unchanged=sum(r['geometry']['mode']=='reuse' for r in real),
                             additions_only=sum(r['geometry']['mode']=='additions_only' for r in real),
                             cache_seconds=sum(r['geometry_seconds'] for r in real),
                             rebuild_seconds=sum(r['geometry_rebuild_seconds'] for r in real)),
               initial_positive_residual_range=[min(initial),max(initial)],
               max_abs=max(e['max_abs'] for ar in audits for e in ar['events']),
               max_residual=max(e['residual'] for ar in audits for e in ar['events']),
               deletion=dict(removed_cells=full[-1]['geometry']['removed_cells'],
                             full_seconds=full[-1]['warm']['stats']['seconds'],sparse_seconds=sparse[-1]['warm']['stats']['seconds'],
                             full_max_sweeps=full[-1]['warm']['stats']['max']['sweeps'],
                             full_min_sweeps=full[-1]['warm']['stats']['min']['sweeps']))
        results.append(r)
    fig,axes=plt.subplots(1,2,figsize=(13,5.5))
    x=np.arange(len(results));width=.24
    for j,(key,label,color) in enumerate([('cold','ell-start cold','#186a86'),('full','Previous field: full','#8d329e'),('sparse','Previous field: sparse','#d56b1c')]):
        axes[0].bar(x+(j-1)*width,[r['solver_seconds'][key]['median'] for r in results],width,label=label,color=color)
    axes[0].set(yscale='log',ylabel='Median solver time (s)',title='Changed-scan updates; initial frame excluded')
    axes[0].axhline(.1,color='#b7313c',ls='--',lw=1,label='0.1 s scan period')
    axes[0].legend(fontsize=8)
    for j,(phase,color) in enumerate([('max','#d56b1c'),('min','#186a86')]):
        axes[1].bar(x+(j-.5)*.32,[r['sparse_full_update_work_ratio'][phase] for r in results],.32,color=color,label=phase+' phase')
    axes[1].axhline(1,color='gray',ls='--',lw=1)
    axes[1].set(ylabel='Sparse / full update-node evaluations',title='Same initializer and bitwise-identical result',ylim=(0,1.1))
    axes[1].legend(fontsize=9)
    labels=['Burger A09','Burger A15','forward-only\nQBot A04','forward-only\nQBot A15']
    for ax in axes:ax.set_xticks(x,labels,rotation=12);ax.grid(axis='y',alpha=.15)
    fig.suptitle('A1.2 | BLOCKING replay, not online real-time',fontsize=15)
    fig.text(.5,.02,'Same snapshots, grid and accuracy. Two workers per stage; JIT / reference I/O excluded.\n'
             'Node counts are update evaluations; certificate checks and queue/audit overhead remain. Deletion controls are reported separately.',ha='center',fontsize=9)
    fig.tight_layout(rect=(0,.1,1,.95));fig.savefig(out/'cost_comparison.png',dpi=165);plt.close(fig)
    summary=dict(cases=results,all_passed=True,events_per_arm=sum(len(r['events']) for r in accepted['cases'] if r['stage']=='full'),
                 real_events_per_arm=sum(r['geometry']['real_events'] for r in results),
                 deletion_controls_per_arm=len(results),source_sha256=sha(__file__),
                 acceptance_sha256=sha(out/'acceptance.json'),figure_sha256=sha(out/'cost_comparison.png'),
                 scope='Blocking replay; not real-time. First-frame V0 costs inherited. Cold comparison is an ablation only.')
    write_json(out/'comparison.json',summary)
    for r in results:print(r['case'],r['solver_seconds'],flush=True)


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--out',type=Path,default=OUT)
    report(ap.parse_args().out)
