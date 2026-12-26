"""Reload A1.2 Linux artifacts, verify lineage and summarize matched timings."""
import argparse
from collections import Counter
from pathlib import Path
from statistics import median

import numpy as np

from benchmarks import a12_acceleration as acc, a12_observation as obs
from benchmarks.a12_native import read
from benchmarks.a_theory_validation import digest_array, sha, write_json


def verify_case(root, name):
    meta,g,c,p = acc.load_case(root/'native',name)
    trace = root/'paired'/(name+'.json')
    assert sha(trace)==read(root/'paired/acceptance.json')['hashes'][name]
    rows = read(trace)['events']
    events = meta['events']
    assert len(rows)==len(events)+1
    seen = {}
    previous = old = None
    for i,r in enumerate(rows):
        deletion = i==len(events)
        target = events[0] if deletion else events[i]
        assert r['key']==target['key'] and r['synthetic_deletion']==deletion
        ell, seed, J, low, _ = acc.snapshot(root/'native'/name,target)
        point = obs.model_query(p,np.array((events[-1] if deletion else target)['state']))
        if r['action']=='reuse':
            assert not deletion
            W = seen[r['key']]
        else:
            file = root/'paired'/(name+'_'+r['tag']+'.npz')
            assert sha(file)==r['arrays_sha256']
            with np.load(file) as z:
                W,B = z['W'],z['B']
                assert digest_array(B)==r['B'] and digest_array(z['warm_W'])==r['warm_W']
                if previous is None:
                    acc.bitwise(seed,z['warm_W'])
                else:
                    assert acc.warm.evaluate(z['warm_B'],z['warm_W'],J,low,ell,c.op,g,point)['passed']
            assert digest_array(seed if previous is None else previous)==r['seed']
            assert c.check(B,ell)['certified'] and np.max(low-B)<=1e-12
            if r['action']=='inherit':
                assert np.all(ell<=old) and r['frontier']['up']['sweeps']==0
                acc.bitwise(np.minimum(previous,ell),B)
            elif deletion:
                assert np.any(ell>old) and r['frontier']['up']['sweeps']>0
            assert r['full_frontier_equal']
        audit = acc.reuse.evaluate(W,ell,J,low,c.op,c,g,point)
        assert digest_array(W)==r['W'] and audit==r['audit'] and audit['passed']
        assert audit['certificate']['positive_residual']==0
        assert audit['certificate']['negative_residual']<=obs.SETTINGS['method_tolerance']
        seen[r['key']] = W
        old, previous = ell, W
    return rows


def summarize(root, name, rows):
    adds = [r for r in rows if r['action']=='inherit']
    dense = sum(r['dense']['down']['evaluations'] for r in adds)
    active = sum(r['frontier']['down']['evaluations'] for r in adds)
    changed = sum(r['frontier']['down']['changed'] for r in adds)
    timing = root/('timing_a15' if name=='qbot_forward_A15' else 'timing_full')
    paired = read(timing/(name+'.json'))
    assert paired['tag']==adds[0]['tag'] and paired['input_sha256']==adds[0]['arrays_sha256']
    assert paired['converged'] and paired['bitwise']
    med = paired['median_s']
    run = read(root/'async_warm'/(name+'.json'))
    assert run['passed'] and run['max_backlog']<=2
    assert all(a['audit']['passed'] for a in run['audits'])
    assert all((q['value'] is not None)==(q['status']=='available') for q in run['queries'])
    return dict(case=name, actions=dict(Counter(r['action'] for r in rows)),
                max_abs=max(r['audit']['comparison']['max_abs'] for r in rows),
                max_residual=max(r['audit']['residual_F'] for r in rows),
                max_bracket=max(r['audit']['reference_bracket'] for r in rows),
                max_query_error=max(r['audit']['query']['error'] for r in rows),
                signs=sum(r['audit']['comparison'][k] for r in rows for k in ('miss','extra')),
                min_changed_fraction=changed/dense, min_evaluated_fraction=active/dense,
                median_add_s={k:median(r[k]['seconds'] for r in adds)
                              for k in ('cold','warm_dense','warm_frontier','dense','frontier')},
                median_gpu_min_including_transfers_s=median(
                    r['frontier']['down']['gpu_with_transfers_s'] for r in adds),
                matched_min_s=med, tag=paired['tag'], repeats=len(paired['methods']['cpu_sparse']),
                speedup=med['cpu_sparse']/med['gpu_frontier'],
                cpu_dense_probe_s=paired['dense_probe']['median_s'],
                published=run['published'], late=run['late'], superseded=run['superseded'],
                max_backlog=run['max_backlog'], max_jitter_s=max(q['jitter_s'] for q in run['queries']),
                max_field_age_s=max(q['field_age_s'] for q in run['queries']),
                publication_latency_s=[j['latency_s'] for j in run['jobs'] if 'latency_s' in j],
                queries=dict(Counter(q['status'] for q in run['queries'])))


def chart(rows, out):
    import matplotlib.pyplot as plt
    fig,axes = plt.subplots(1,2,figsize=(12,4.5))
    x = np.arange(len(rows))
    for i,(k,label,color) in enumerate([('cpu_sparse','CPU sparse','#526379'),
                                      ('gpu_frontier','CUDA frontier','#007c79')]):
        vals = [1000*r['matched_min_s'][k] for r in rows]
        bars = axes[0].bar(x+(i-.5)*.36,vals,.36,color=color,label=label)
        axes[0].bar_label(bars,fmt='%.0f',padding=3,fontsize=8)
    axes[0].set(yscale='log',ylim=(10,600000),title='First addition · min phase (ms, log scale)')
    for i,(k,label,color) in enumerate([('cold','Cold','#526379'),('warm_frontier','Warm','#977647'),
                                       ('frontier','Inherit','#007c79')]):
        axes[1].bar(x+(i-1)*.24,[1000*r['median_add_s'][k] for r in rows],.24,color=color,label=label)
    axes[1].axhline(100,color='#b44848',ls='--',lw=1,label='100 ms')
    axes[1].set(yscale='log',ylim=(10,10000),title='All additions · CUDA solver median (ms, log scale)')
    for ax in axes:
        ax.set_xticks(x,['Burger A09','Burger A15','Fwd QBot A04','Fwd QBot A15'])
        ax.tick_params(labelsize=9)
        ax.legend(ncol=2,fontsize=8,loc='upper left')
        ax.grid(axis='y',alpha=.18)
    fig.suptitle('A1.2   /   mars-13 · Ryzen 9 5950X and RTX 3080',fontsize=14)
    fig.text(.5,.03,'Paired min uses identical B, three repeats except QBot A15 (one).   Single replay medians exclude startup, sensing and independent evaluation.',ha='center',fontsize=9)
    fig.tight_layout(rect=(0,.07,1,.97))
    fig.savefig(out/'timing.png',dpi=160)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--run',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    args = ap.parse_args()
    if not __debug__:
        raise RuntimeError('assertions required')
    root = args.run
    control = read(root/'paired/acceptance.json')
    assert control['passed'] and control['events']==28
    assert control['protocol']==obs.signature(read(root/'paired/protocol.json'))
    for stage in ['paired','timing_full','timing_a15','async_warm']:
        protocol = read(root/stage/'protocol.json')
        assert all(sha(f)==s for f,s in protocol['inputs'].items())
    args.out.mkdir(parents=True,exist_ok=False)
    rows = []
    for name in obs.SELECTED:
        values = summarize(root,name,verify_case(root,name))
        print(values,flush=True)
        rows.append(values)
    chart(rows,args.out)
    hashes = {str(p.relative_to(root)):sha(p) for stage in
              ('paired','timing_full','timing_a15','async_warm','native')
              for p in (root/stage).glob('*.json')}
    write_json(args.out/'summary.json',dict(cases=rows, files=hashes, report_sha256=sha(__file__),
               scope='Frozen fixed-grid numerical validation and timed replay. No controller.'))


if __name__=='__main__':
    main()
