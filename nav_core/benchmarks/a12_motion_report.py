"""Reload A1.2 startup, restart, motion, and HJ-CBF diagnostics."""
import argparse
from collections import Counter
from pathlib import Path
from statistics import median

from benchmarks.a12_native import read
from benchmarks.a12_observation import SELECTED
from benchmarks.a_theory_validation import sha, write_json


def check(folder):
    gate = read(folder/'acceptance.json')
    assert gate.get('numerical') or gate.get('passed')
    assert all(sha(folder/k)==v for k,v in gate['hashes'].items())
    protocol = read(folder/'protocol.json')
    assert all(sha(k)==v for k,v in protocol['inputs'].items())
    return protocol


def motion(row):
    stream = row['stream']
    queries = stream['queries']
    jobs = stream['jobs']
    assert all(a['audit']['passed'] for a in row['audits'])
    assert all(q['decision'] is None for q in queries if q['status'] in
               ('different_problem','expired','mapping_pending'))
    assert all(q['age_s']<=.1 for q in queries if q['status']=='available')
    assert all(q['backlog']<=2 for q in queries)
    times = [j['latency_s'] for j in jobs if j['status']=='published' and j['stats']['action']!='reuse']
    return dict(**row['summary'], status=dict(Counter(q['status'] for q in queries)),
                changed_median_s=median(times) if times else None,
                last_tick_ms=queries[-1]['ms'], changed_publication_s=times,
                worst_response_s=max(q['response_s'] for q in queries))


def collect(root, name):
    a = read(root/'ablate'/(name+'.json'))
    b = read(root/'restart'/(name+'.json'))
    init = {r['method']:dict(legacy_max=r['legacy'].get('up',0),
            legacy_min=r['legacy'].get('down',0),strict_max=r['shifted_max'],
            strict_min=r['shifted_min']) for r in a['startup']['records']}
    assert all(r['audit']['passed'] for r in b['checks'].values())
    assert all(r['audit']['passed'] for r in a['startup']['validation'].values())
    for k,row in b['checks'].items():
        if k.startswith('split_'):
            assert a['paired']['matched'][k[6:]][1]==row['W']
    return dict(case=name, startup_s=a['startup']['median_s'], startup_sweeps=init,
                gpu_s=a['paired']['median'], additions_s=b['median_s'],
                event_s=b['medians'], frontend_s=read(root/'coast'/(name+'_frontend.json'))['median'],
                **{mode:motion(read(root/'coast'/(name+'_'+mode+'.json'))) for mode in ('shadow','feedback')})


def plot(data, out):
    import numpy as np
    import matplotlib.pyplot as plt
    fig,axes = plt.subplots(1,2,figsize=(12,4.4))
    for ax,key,title,cols in [
        (axes[0],'startup_s','First scan · from prepared arrays',
         [('union','Primitive + max/min','#486c90'),('ell_matched','ell + max/min','#a4b7cc'),
          ('ell_direct','ell + strict min','#077865')]),
        (axes[1],'additions_s','Subsequent additions · ready device buffers',
         [('restart','Restart from ell','#077865'),('split','Previous field + Split','#b5601c')])]:
        for k,(method,label,color) in enumerate(cols):
            vals = [1000*r[key][method] for r in data]
            bars = ax.bar(np.arange(4)+(k-(len(cols)-1)/2)*.26, vals,.245,color=color,label=label)
            ax.bar_label(bars,fmt='%.0f',padding=2,fontsize=8)
        ax.set(yscale='log',ylim=(10,9000),ylabel='Median solver time (ms, log)',
               xticks=np.arange(4),xticklabels=['Burger A09','Burger A15','Fwd A04','Fwd A15'])
        ax.set_title(title,fontsize=12)
        ax.set_axisbelow(True)
        ax.grid(axis='y',alpha=.2)
        ax.legend(fontsize=8,loc='upper left',ncol=len(cols),frameon=False)
    fig.text(.5,.03,'RTX 3080 · three repeats · Fwd = forward-only QBot · different startup and addition protocols · excludes sensing and placement',ha='center',fontsize=9)
    fig.tight_layout(rect=(0,.07,1,1))
    fig.savefig(out/'ablation.png',dpi=150)
    plt.close(fig)


def intervention(root, protocol):
    import numpy as np
    from benchmarks import a12_motion as sim
    name = 'burger_A09'
    row = read(root/'approach'/(name+'_feedback.json'))
    result = motion(row)
    failed = [q for q in row['stream']['queries'] if q['status']=='infeasible']
    if not failed:
        return result
    q = failed[0]
    g,c,p,_ = sim.native.grid(name)
    case = next(k for k in sim.ol.obs.load()['cases'] if k['id']==name)
    sensor = sim.ol.Sensor(g,p,case,{})
    sensor.state = lambda t: np.array(row['scans'][round(10*t)]['state'])
    for i in range(q['scan']+1):
        s = sensor.observe(i,0.)
        assert sensor.scans[-1][1]['map_hash']==row['scans'][i]['map_hash']
    ref = root/'full/full.so'
    assert sha(ref) in protocol['inputs'].values()
    ell,j,low = sim.full(sim.acc.CudaJacobi(ref),c,s.plane)
    assert np.max(abs(j-low))<=1e-8
    h = sim.ol.obs.checked_query(g,j,sim.ol.obs.model_query(p,np.array(q['state'])))
    assert abs(h-q['reference']['h'])<1e-12
    points = np.linspace(-p.model.w_max,p.model.w_max,4097)[:,None]
    states = np.tile(q['state'],(len(points),1))
    nxt = p.model.step_batch(states,points,.05)
    nxt[:,:2] /= p.units.length
    hn = sim.Field(g,j).hj_margin(nxt)
    slack = hn-.8*h
    assert abs(float(max(slack[::512]))-q['reference']['slack'])<1e-12
    result['dense'] = dict(ms=q['ms'],h=h,required=.8*h,peak=float(max(hn)),
                           feasible=int(np.sum(slack>=0)),total=len(points),
                           peak_slack=float(max(slack)),argmax=float(points[slack.argmax(),0]))
    return result


if __name__=='__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--run',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    args = ap.parse_args()
    if not __debug__:
        raise RuntimeError('enable assertions')
    stages = ('ablate','restart','coast')
    for stage in stages:
        assert check(args.run/stage)['cases']==SELECTED
    approach = check(args.run/'approach')
    assert approach['cases']==['burger_A09']
    extended = intervention(args.run,approach)
    print(extended)
    rows = [collect(args.run,name) for name in SELECTED]
    args.out.mkdir(parents=True,exist_ok=False)
    write_json(args.out/'summary.json',dict(cases=rows,approach=extended,report=sha(__file__),
               hashes={stage:sha(args.run/stage/'acceptance.json') for stage in (*stages,'approach')}))
    plot(rows,args.out)

