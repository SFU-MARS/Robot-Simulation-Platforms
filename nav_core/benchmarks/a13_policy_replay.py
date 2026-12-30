"""Rotated locked-input timing with independent histories and post-hoc reference checks."""
from argparse import ArgumentParser
from contextlib import ExitStack, closing
from pathlib import Path
import numpy as np

from benchmarks.a13_adaptive import close_enough, request, scales
from benchmarks.a13_locked import inputs
from benchmarks.a13_timing import (BASE, Bounds, cases, controller, obs, prepare,
                                    provenance, read, reference, sha, write_json)

ARMS = dict(LocalOrdered=('local',0), LocalGuard=('local',None), GlobalOrdered=('global',0),
            AdaptiveOrdered=('adaptive',0), Cap25=('adaptive',.25), Cap50=('adaptive',.5),
            Cap100=('adaptive',1.), AdaptiveGuard=('adaptive',None))


def validate(r,q,scale,ref,slack,cost,rho):
    i = r['index']
    assert (i<0)==(ref<0) and (i==0)==(ref==0)
    if i<0:
        assert max(slack)<0 and r['edge']<0 and r['command'] is None
        return
    actions = q['actions'].reshape(len(slack),-1)
    assert slack[i]>=0 and r['edge']>=0 and r['command']==actions[i].tolist()
    if rho==0:
        assert i==ref
    if rho is not None:
        assert close_enough(actions[i],actions[[ref]],scale,rho)
    r.update(slack=float(slack[i]),excess=float(cost[i]-cost[ref]),
             deviation=float(np.max(np.abs(actions[i]-actions[ref])/scale)))


def sessions(stack,lib,op):
    return {a:stack.enter_context(closing(Bounds(lib,op))) for a in ARMS}


def run_row(s,gate,g,plane,z,idx,slack,cost,n,*,fork=False,traces=None):
    q = prepare(gate,g,z)
    row = dict(ref=idx,arms={})
    shift = n%len(s)
    for arm in list(s)[shift:]+list(s)[:shift]:
        schedule,rho = ARMS[arm]
        trace = None if traces is None else traces.setdefault(arm,[])
        r = request(s[arm],gate,g,plane,z,schedule,rho,frozen=fork,trace=trace)
        validate(r,q,scales(gate),idx,slack,cost,rho)
        row['arms'][arm] = r
    return row


def locked(args,name):
    data = read(args.locked/(name+'.json'))
    path = args.locked/(name+'.npz')
    assert sha(path)==data['sha']
    assert data['log']==read(BASE.parent/'live.json')['logs'][name+'_4.json']
    prior = read(BASE.parent.parent/'a13_decisions/feedback.json')['cases'][name]['rows']
    with np.load(path) as f:
        planes = f['planes']
    g,c,p,_,_ = inputs(name)
    rows = []
    traces = {}
    with controller(p) as gate:
        for rep in range(args.repeats):
            with ExitStack() as stack:
                s = sessions(stack,args.library,c.op)
                for n,z in enumerate(data['rows']):
                    plane = planes[z['scan']]
                    row = run_row(s,gate,g,plane,z,z['ref'],z['slack'],z['cost'],n+rep*3)
                    assert z['ref']==prior[n]['ref'] and z['ms']==prior[n]['ms']
                    for a in ('LocalOrdered','LocalGuard'):
                        for k in ('index','k','edge'):
                            assert row['arms'][a][k]==prior[n]['arms'][a][k],(name,n,a,k)
                    if not rep:
                        rows.append(dict(row,scan=z['scan'],tick=z['ms'],changed=z['changed']))
                    for a,item in row['arms'].items():
                        old = rows[n]['arms'][a]
                        assert all(item[f]==old[f] for f in ('index','k','edge','full_at'))
                        old.setdefault('trials',[]).append(item['ms'])
            print(name,rep,len(rows),flush=True)
        if name=='qbot_forward_A15':
            with ExitStack() as stack:
                s = sessions(stack,args.library,c.op)
                for n,z in enumerate(data['rows']):
                    if z['scan']>=10 and z['changed']:
                        t = traces[str(z['scan'])] = {}
                    else:
                        t = None
                    check = run_row(s,gate,g,planes[z['scan']],z,z['ref'],z['slack'],z['cost'],n,traces=t)
                    assert all(check['arms'][a]['k']==rows[n]['arms'][a]['k'] for a in s)
    for row in rows:
        for item in row['arms'].values():
            item['ms'] = float(np.median(item['trials']))
    return dict(rows=rows,log=data['log'],traces=traces)


def stress(args,name):
    g,c,p,items = cases(args.run,name)
    rows = []
    with controller(p) as gate, ExitStack() as stack:
        s = sessions(stack,args.library,c.op)
        for item in items:
            if item['kind']=='deletion':
                continue
            for z in item['probes']:
                if z['group']!='stress' or item['kind']!='addition':
                    continue
                ref,slack,cost = reference(gate,g,item['j'],z,prepare(gate,g,z))
                if ref>0:
                    r = run_row(s,gate,g,item['plane'],z,ref,slack,cost,len(rows),fork=True)
                    rows.append(dict(r,id=z['id'],key=item['tag']))
            for a,b in s.items():
                request(b,gate,g,item['plane'],item['probes'][0],*ARMS[a],frozen=True)
                b.save()
    print(name,'stress',len(rows),flush=True)
    return dict(rows=rows)


def sources(lib):
    files = [Path(__file__).with_name('a13_'+stem+'.py') for stem in
             ('adaptive','locked','policy_replay','timing')]
    return {**provenance(lib),**{f.name:sha(f) for f in files}}


if __name__=='__main__':
    ap = ArgumentParser(description=__doc__)
    for flag in ('out','library','run','locked'):
        ap.add_argument('--'+flag,type=Path,required=flag in ('out','library'))
    ap.add_argument('--repeats',type=int,default=3)
    args = ap.parse_args()
    if not __debug__ or bool(args.run)==bool(args.locked) or args.repeats<1:
        raise ValueError('enable assertions and choose one dataset')
    args.out.mkdir(exist_ok=False,parents=True)
    results = {}
    for name in reversed(obs.SELECTED):
        results[name] = (locked if args.locked else stress)(args,name)
        write_json(args.out/(name+'.json'),results[name])
    assert sum(len(d['rows']) for d in results.values())==(757 if args.locked else 157)
    write_json(args.out/'results.json',dict(cases=results,arms=ARMS,sources=sources(args.library)))
