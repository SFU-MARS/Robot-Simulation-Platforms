"""Archive the P2.5/P2.6 measurements and rebuild tables and plots without a GPU."""
from argparse import ArgumentParser
import gzip
from hashlib import sha256
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


def metrics(rows):
    result = {}
    for a in rows[0]['arms']:
        r = [z['arms'][a] for z in rows]
        t = np.array([x['ms'] for x in r])
        result[a] = dict(n=len(r),median=float(np.median(t)),p95=float(np.percentile(t,95)),
                         maximum=float(t.max()),over50=int(sum(t>50)),over100=int(sum(t>100)),
                         changed=sum(x['index']!=z['ref'] for x,z in zip(r,rows)),
                         max_deviation=max(x.get('deviation',0.) for x in r),
                         expanded=sum(x['full_at'] is not None for x in r))
    return result


def plot(traces,counts,out):
    fig,axes = plt.subplots(1,2,figsize=(11.6,4.5),layout='constrained')
    for scan,color in [('10','#07665c'),('11','#a14630')]:
        trace = traces[scan]['AdaptiveGuard']
        x = [r['k'] for r in trace]
        y = [r['best'][0] for r in trace]
        axes[0].plot(x,y,'.-',lw=1.8,color=color,label='Scan '+scan)
        axes[0].scatter(x[-1],y[-1],s=55,color=color)
        axes[0].annotate(str(x[-1]),(x[-1],y[-1]),xytext=(-3,10),
                         textcoords='offset points',ha='center',color=color)
    ax = axes[0]
    ax.set_yscale('symlog',linthresh=.0001)
    ax.set_ylim(top=.0006)
    ax.axhline(0,color='#445566',ls='--',lw=1)
    ax.set(xlabel='Jacobi sweeps',ylabel='Largest lower bound on action slack')
    ax.set_title('A   When can any action pass?',loc='left')
    ax.legend(loc='lower right',frameon=False)
    ax = axes[1]
    arms = ['LocalOrdered','AdaptiveOrdered','Cap25','Cap50','Cap100','AdaptiveGuard','LocalGuard']
    for i,a in enumerate(arms):
        row = counts[a]
        ax.plot([row['median'],row['p95']],[i,i],lw=2.6,color='#b4c5cd')
        for k,c in [('median','#07665c'),('p95','#a14630')]:
            ax.scatter(row[k],i,color=c,label=k if not i else None,zorder=3)
    ax.set_yticks(range(len(arms)),arms)
    ax.invert_yaxis()
    ax.axvline(100,color='#445566',ls='--',lw=1)
    ax.set_xlabel('Decision time (ms)')
    ax.set_title('B   Map change and intervention (42)',loc='left')
    ax.legend(loc='lower right',frameon=False,ncol=2,fontsize=9)
    ax.set_ylim(len(arms)+.25,-.6)
    for ax in axes:
        ax.spines[['top','right']].set_visible(False)
        ax.grid(axis='x',alpha=.16)
    fig.savefig(out/'tails.png',dpi=170)
    plt.close(fig)


def report(src,out):
    out.mkdir(exist_ok=False,parents=True)
    hashes = {}
    def load(name):
        path = src/(name+'.json.gz')
        data = gzip.decompress(path.read_bytes()) if path.exists() else (src/name/'results.json').read_bytes()
        hashes[name] = sha256(data).hexdigest()
        (out/path.name).write_bytes(gzip.compress(data,mtime=0))
        return json.loads(data)['cases']
    replay,stress,block = map(load,('replay','stress','block'))
    rows = [z for c in replay.values() for z in c['rows']]
    difficult = [z for z in rows if z['changed'] and z['ref']>0]
    assert len(rows)==757 and len(difficult)==42
    assert all(len(a['trials'])==3 and np.median(a['trials'])==a['ms']
               for r in rows for a in r['arms'].values())
    summary = dict(hashes=hashes,all=metrics(rows),hard=metrics(difficult),
                   modified=metrics([z for z in rows if z['ref']>0]),
                   stress={k:metrics([z for name,v in stress.items() if k in name for z in v['rows']])
                           for k in ('burger','qbot')},
                   feedback={k:{a:t['summary'] for a,t in case['arms'].items()} for k,case in block.items()},
                   cold_checks=sum(len(v['checked']) for v in block.values()),
                   residual=max(c['residual'] for v in block.values() for c in v['checked'].values()))
    assert sum(v['GlobalOrdered']['n'] for v in summary['stress'].values())==157
    plot(replay['qbot_forward_A15']['traces'],summary['hard'],out)
    (out/'summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')


if __name__=='__main__':
    ap = ArgumentParser(description=__doc__)
    for name in ('src','out'):
        ap.add_argument('--'+name,type=Path,required=True)
    report(**vars(ap.parse_args()))
