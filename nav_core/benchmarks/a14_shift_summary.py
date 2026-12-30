"""Summarize the A1.4 shifted lower and upper runs. Never re-use a result directory."""
import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


def summarize(path):
    with (path/'decisions.csv').open() as f:
        data = list(csv.DictReader(f))
    stats = []
    for group in ('sudden', 'path', 'all'):
        for n in sorted({int(r['steps']) for r in data}):
            rows = [r for r in data if int(r['steps']) == n and group in ('all', r['group'])]
            assert len({(r['group'], r['case'], r['row']) for r in rows}) == len(rows)
            def col(name):
                return np.array([float(r[name]) if r[name] else np.nan for r in rows])
            s, d, a = col('shared'), col('separate'), col('full')
            yes, alt = np.isfinite(s), np.isfinite(d)
            assert np.all(s[yes]==a[yes]) and np.all(s[alt]==d[alt])
            ms = col('partial_ms')
            stats.append(dict(group=group, n=n, samples=len(rows), nominal=sum(a==0),
                              intervention=sum(a>0), abstain=sum(a<0), shared=sum(yes),
                              separate=sum(alt), nominal_resolved=sum(yes & (a==0)),
                              intervention_resolved=sum(yes & (a>0)), unresolved=sum(~yes),
                              wrong=sum(yes & (a!=s)), direct_mismatch=sum(a!=col('naive')),
                              median_ms=round(np.median(ms),2), p99_ms=round(np.percentile(ms,99),2),
                              max_ms=round(max(ms),2), over40=sum(ms>40),
                              median_width=round(np.median(col('width')),6)))
    with (path/'summary.csv').open('x') as f:
        writer = csv.DictWriter(f, fieldnames=list(stats[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(stats)
    sub = [s for s in stats if s['group']=='all']
    x = np.arange(len(sub))
    fig, (left, right) = plt.subplots(1, 2, figsize=(10, 3.8), layout='constrained')
    for ax in (left, right):
        ax.spines[['top','right']].set_visible(False)
        ax.set_xticks(x, [str(r['n']) for r in sub])
        ax.set_xlabel('Sweeps per bound (two runs)')
        ax.set_axisbelow(True)
        ax.grid(axis='y', color='#eeeeee')
    for key, color, offset in [('nominal','#197764',-.18),('intervention','#c46131',.18)]:
        left.bar(x+offset,[100*r[key+'_resolved']/max(r[key],1) for r in sub],.36,
                 label=f"{key.capitalize()} (N={sub[0][key]})",color=color)
    left.set(ylabel='Resolved within class (%)',ylim=(0,105),title='Same action as the 256-step full grid')
    left.legend(frameon=False,fontsize=9)
    right.axhline(40,color='#c46131',ls=':',label='40 ms')
    right.plot(x,[r['p99_ms'] for r in sub],'o-',label='P99',color='#253d63')
    right.plot(x,[r['median_ms'] for r in sub],'o-',label='Median',color='#197764')
    right.set(ylabel='Partial latency (ms)',ylim=(0,None),title='CPU prototype, excluding sensing and fallback')
    right.legend(frameon=False,fontsize=9)
    with (path/'coverage.png').open('xb') as f:
        fig.savefig(f,format='png',dpi=165)
    plt.close(fig)


if __name__=='__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    summarize(ap.parse_args().src)
