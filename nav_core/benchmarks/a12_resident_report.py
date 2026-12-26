"""Check the recorded input digests and summarize GPU-resident replay artifacts."""
import argparse
from collections import Counter
from pathlib import Path
from statistics import median

import numpy as np

from benchmarks.a12_native import read
from benchmarks.a_theory_validation import digest_array, sha, write_json


def verify(folder):
    meta = read(folder/'acceptance.json')
    assert meta.get('passed') or meta.get('audited')
    assert all(sha(folder/name)==h for name,h in meta['hashes'].items())
    protocol = read(folder/'protocol.json')
    assert all(sha(f)==h for f,h in protocol['inputs'].items())
    return protocol


def summarize(root, name, stream):
    paired = root/'paired'
    audit = read(paired/(name+'_audit.json'))
    timing = read(paired/(name+'_timing.json'))
    split_rows = audit['split50']
    for row in split_rows:
        if 'stats' in row:
            path = paired/(name+'_'+row['tag']+'_split.npz')
            assert sha(path) == row['arrays_sha256']
            with np.load(path) as z:
                B, W = z['B'], z['W']
            assert digest_array(W)==row['W'] and digest_array(B)==row['B']
            assert np.all(W<=B)
        assert digest_array(W)==row['W']
    candidates = [r['stats'] for r in split_rows if r['action']=='inherit']
    totals = {}
    for method, rows in audit.items():
        checks = [r['audit'] for r in rows]
        assert all(a['passed'] and a['certificate']['positive_residual']==0 for a in checks)
        assert all(a['comparison']['miss']==a['comparison']['extra']==0 for a in checks)
        totals[method] = dict(events=len(checks), max_residual=max(a['residual_F'] for a in checks),
                              max_abs=max(a['comparison']['max_abs'] for a in checks),
                              evaluations=sum(r['stats']['down']['evaluations'] for r in rows
                                              if r['action']=='inherit'))
    latency = {}
    for method in stream['methods']:
        trials = [read(root/'async'/f'{name}_{method}_{i}.json') for i in range(stream['repeats'])]
        queries = [q for t in trials for q in t['queries']]
        jobs = [j for t in trials for j in t['jobs']]
        delays = [j['latency_s'] for j in jobs if j['status']=='published' and j['stats']['action']!='reuse']
        after = [q for q in queries if q['desired'] in {r['tag'] for r in split_rows if r['action']=='inherit'}]
        latency[method] = dict(queries=dict(Counter(q['status'] for q in queries)),
                               changed_available=sum(q['status']=='available' for q in after),
                               changed_ticks=len(after), max_jitter_s=max(q['jitter_s'] for q in queries),
                               max_backlog=max(j['backlog'] for j in jobs),
                               published=sum(t['published'] for t in trials),
                               superseded=sum(t['superseded'] for t in trials),
                               late=sum(t['late'] for t in trials), changed_latency_s=delays,
                               published_by_50ms=sum(d <= .05 for d in delays),
                               published_by_80ms=sum(d <= .08 for d in delays),
                               changed_median_s=median(delays), changed_max_s=max(delays))
    return dict(case=name, validation=totals, median_s=timing['median_s'],
                per_event_s=timing['per_event'], async_results=latency,
                repair_sweeps=[s.get('repair', {}).get('sweeps',0) for s in candidates],
                candidate_violations=[s['candidate']['violating_nodes'] for s in candidates],
                candidate_residuals=[s['candidate']['positive_residual'] for s in candidates],
                phase_median_s={m:{k:median(r['stats'][k]['seconds'] for r in timing['runs']
                                           if r['method']==m and k in r['stats'])
                                   for k in ('down','nearest','repair')
                                   if any(r['method']==m and k in r['stats'] for r in timing['runs'])}
                                for m in ('compact50','split50')})


def chart(rows, out):
    import matplotlib.pyplot as plt
    from matplotlib.ticker import ScalarFormatter
    fig, (ax, right) = plt.subplots(1,2,figsize=(12.6,5.2),gridspec_kw={'width_ratios':[1.55,1]})
    labels = ['Burger A09','Burger A15','QBot A04','QBot A15']
    x = np.arange(len(rows))
    methods = [('previous','Prior GPU','#8795a8'), ('gather10','Resident 10%','#496589'),
               ('compact50','Compact 50%','#007f73'), ('split50','Split 50%','#b96118')]
    for i,(m,label,color) in enumerate(methods):
        values = [1000*r['median_s'][m] for r in rows]
        bars = ax.bar(x+(i-1.5)*.22, values, .205, color=color, label=label)
        ax.bar_label(bars,fmt='%.0f',padding=3,fontsize=8)
        if i>=2:
            for j,r in enumerate(rows):
                v = np.array(r['async_results'][m]['changed_latency_s'])*1000
                right.scatter(j+(i-2.5)*.25+np.linspace(-.07,.07,len(v)), v,
                              s=17, c=color, alpha=.75)
    for axis in (ax,right):
        axis.set(yscale='log',ylim=(10,4000),xticks=x,xticklabels=labels)
        axis.set_yticks([10,30,100,300,1000,3000])
        axis.yaxis.set_major_formatter(ScalarFormatter())
        axis.tick_params(labelsize=9)
        axis.grid(axis='y',alpha=.2)
        axis.set_axisbelow(True)
        axis.axhline(100,color='#a13241',linestyle='--',linewidth=1)
    ax.set_title('Blocking solver  /  median per addition (ms)',loc='left')
    right.set_title('Asynchronous publication latency (ms)',loc='left')
    fig.suptitle('A1.2    ·    RTX 3080    /    fixed-grid local update',fontsize=15,y=.98)
    fig.legend(*ax.get_legend_handles_labels(),loc='upper center',bbox_to_anchor=(.5,.92),ncol=4,frameon=False)
    fig.text(.5,.035,'Dashed line = 100 ms. Dots include queueing for changed scans. Frozen observations, preinitialized, no sensing or controller.',ha='center',fontsize=9)
    fig.tight_layout(rect=(0,.07,1,.85))
    fig.savefig(out/'publication.png',dpi=155)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--run', type=Path, required=True)
    ap.add_argument('--out', type=Path, required=True)
    args = ap.parse_args()
    if not __debug__:
        raise ValueError('enable assertions')
    paired = verify(args.run/'paired')
    stream = verify(args.run/'async')
    assert paired['cases'] == stream['cases']
    rows = [summarize(args.run, name, stream) for name in paired['cases']]
    args.out.mkdir(parents=True, exist_ok=False)
    if paired['cases'] == ['burger_A09','burger_A15','qbot_forward_A04','qbot_forward_A15']:
        chart(rows, args.out)
    write_json(args.out/'summary.json', dict(cases=rows, source=sha(__file__),
               paired=sha(args.run/'paired/acceptance.json'), stream=sha(args.run/'async/acceptance.json')))


if __name__ == '__main__':
    main()

