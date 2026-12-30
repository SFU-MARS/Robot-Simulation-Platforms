"""Derive P2.1–P2.4 statistics and latency plots from four sealed logs."""
from argparse import ArgumentParser
import hashlib
import json
from pathlib import Path
import matplotlib.pyplot as plt
import numpy as np

ARMS = ('TwoOrdered','LocalOrdered','LocalGuard')


def stats(ms):
    return dict(n=len(ms),median=float(np.median(ms)),p95=float(np.percentile(ms,95)),
                maximum=max(ms),over50=sum(t>50 for t in ms),over100=sum(t>100 for t in ms))


def measure(rows,arms):
    out = {}
    for a in arms:
        r = [v['arms'][a] for v in rows]
        diff = [d['excess'] for d,v in zip(r,rows) if d['index']!=v['ref']]
        out[a] = dict(**stats([d['ms'] for d in r]),changed_action=len(diff),
                      median_extra=float(np.median(diff)) if diff else None,
                      zero=sum(d['k']==0 for d in r),full_box=sum(d['k']>256 for d in r))
    return out


def figure(hard,changes,out):
    fig,axes = plt.subplots(1,2,figsize=(11.4,4.7),layout='constrained')
    for ax,rows,title in zip(axes,(hard,changes),('A   Modified stress queries','B   Map change and intervention')):
        ax.axvline(100,ls='--',lw=1.3,color='#974310')
        ax.axvspan(100,500,color='#fff3e4')
        for a,name,color in zip(ARMS,('Full grid + Two','Local + Two','Local + Two + Guard'),
                                 ('#596a84','#007668','#9e3666')):
            t = np.sort([v['arms'][a]['ms'] for v in rows])
            ax.step(np.r_[.25,t,500],np.r_[100,np.arange(len(t)-1,-1,-1)*100/len(t),0],
                    where='post',lw=2.2,label=name,color=color)
        ax.set(xscale='log',xlim=(.25,500),ylim=(-1,103),xlabel='Time from ready map to action (ms)')
        ax.set_xticks([.5,1,5,10,50,100,300],['0.5','1','5','10','50','100','300'])
        ax.set_title(f'{title}  (n = {len(rows)})',loc='left',pad=10,fontsize=12)
        ax.grid(axis='y',alpha=.18)
        ax.spines[['top','right']].set_visible(False)
    axes[0].set_ylabel('Queries still undecided (%)')
    axes[0].legend(loc='lower left',frameon=False,fontsize=9)
    fig.savefig(out/'latency.png',dpi=180)
    plt.close(fig)


def main(src,out):
    out.mkdir(exist_ok=False,parents=True)
    files = {}
    def load(name):
        data = (src/(name+'.json')).read_bytes()
        files[name] = hashlib.sha256(data).hexdigest()
        return json.loads(data)
    audit = load('audit')['rows']
    paired = load('paired')['cases']
    hard = load('interventions')['rows']
    feed = load('feedback')['cases']
    summary = dict(inputs=files,work={},paired={},stress={},feedback={})
    assert sum(len(v['answers']) for v in audit.values())==984
    assert sum(t['scans'] for t in feed.values())==380
    for key,row in hard.items():
        answers = [x for x in audit[key]['answers'] if x['ref']>0 and x['group']=='stress']
        assert len(answers)==len(row['samples'])
        for q,t in zip(answers,row['samples']):
            assert q['id']==t['id'] and q['ref']==t['ref']
        for engine in ('dense','two','local'):
            for policy in ('ordered','guard','any'):
                r = [x[engine][policy] for x in answers]
                d = summary['work'].setdefault(engine+'_'+policy,dict(n=0,total=0,baseline=0,changed=0))
                d['n'] += len(r)
                d['total'] += sum(z['evaluations'] for z in r)
                d['baseline'] += len(r)*audit[key]['reference_work']
                d['changed'] += sum(x['ref']!=v['index'] for x,v in zip(answers,r))
                d['ratio'] = d['total']/d['baseline']
    for robot in ('burger','qbot','all'):
        samples = [x for k,row in hard.items() if robot in k or robot=='all' for x in row['samples']]
        summary['stress'][robot] = dict(measure(samples,ARMS),
            fallback=sum(x['fallback'] for x in samples),combined=stats([x['combined_ms'] for x in samples]))
        if robot=='all':
            assert len(samples)==157
            break
        for group in ('event','modified'):
            z = [v['samples'][group] for name,data in paired.items() if robot in name
                 for v in data.values() if v['kind']=='addition']
            summary['paired'][robot+'_'+group] = {a:stats([float(np.median([t['ms'] for t in v['trials'][a]]))
                                                   for v in z]) for a in z[0]['trials']}
    rows = [q for case in feed.values() for q in case['rows']]
    assert len(rows)==757
    changes = [v for v in rows if v['changed'] and v['ref']>0]
    assert len(changes)==42
    for group,items in dict(all=rows,modified=[v for v in rows if v['ref']>0],
                            nominal=[v for v in rows if v['ref']==0],infeasible=[v for v in rows if v['ref']<0],
                            changed_modified=changes,changed=[v for v in rows if v['changed']],
                            warm=[v for case in feed.values() for v in case['rows'][1:]]).items():
        summary['feedback'][group] = measure(items,(*ARMS,'LocalAny'))
    figure(samples,changes,out)
    (out/'summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')


if __name__=='__main__':
    ap = ArgumentParser(description=__doc__)
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    main(**vars(ap.parse_args()))
