"""P2.4 warm single-request timing and locked-input feedback replay."""
from argparse import ArgumentParser
from contextlib import ExitStack, closing
import os
from pathlib import Path
from time import perf_counter
import numpy as np

from benchmarks import a12_native as native
from benchmarks.a12_m79 import Regions, Placement, CertificateOperator, digest_array
from benchmarks.a13_decisions import (cases, audit, obs, sha, read, write_json, BASE,
                                     Bounds, controller, prepare, reference, provenance)
from fast_brt.a12_placement import terminal_start

ARMS = {'DenseOrdered':(False,False,'ordered'), 'TwoOrdered':(False,True,'ordered'),
        'TwoGuard':(False,True,'guard'), 'BoxOrdered':(True,False,'ordered'),
        'LocalOrdered':(True,True,'ordered'), 'LocalGuard':(True,True,'guard'),
        'LocalAny':(True,True,'any')}


def full_solver(args, c, p, pack, seed=None):
    _,_,v0 = obs.worker_inputs(p.name,p.sensor.range)
    low = min(c.lower,min(0.,float(v0.data.min()))-v0.l_ref/2-1.)
    return Regions(args.two,CertificateOperator(c.op,low),np.zeros(c.op.shape) if seed is None else seed,
                   method=10,pack=pack), v0


def request(session, gate, g, plane, probe, arm, frozen):
    local,two,policy = ARMS[arm]
    start = perf_counter()
    session.seed(plane,frozen=frozen)
    q = prepare(gate,g,probe)
    result = session.solve([q],local=local,two=two,policies=(policy,))[0]
    if policy not in result:
        raise ArithmeticError('undecided at budget, requires full solve')
    r = result[policy]
    i = r['index']
    command = np.atleast_1d(q['actions'][i]).tolist() if i>=0 else None
    return dict(ms=1000*(perf_counter()-start),command=command,index=i,k=r['k'],edge=r['edge'])


def validate(r, arm, ref, slack, cost):
    i = r['index']
    assert (i<0)==(ref<0)
    policy = ARMS[arm][2]
    if policy=='ordered' or (policy=='guard' and ref==0):
        assert i==ref
    if i>=0:
        assert slack[i]>=0
        r.update(slack=float(slack[i]),excess=float(cost[i]-cost[ref]))


def paired(args, name, base):
    g,c,p,items = cases(args.run,name)
    arms = ['FullTwo',*ARMS]
    out = {}
    with controller(p) as gate:
        for rep in range(-1,3):
            with ExitStack() as stack:
                ref = stack.enter_context(full_solver(args,c,p,.08 if 'qbot' in name else 0.,items[0]["ell"])[0])
                sessions = {a:stack.enter_context(closing(Bounds(args.library,c.op))) for a in ARMS}
                for n,item in enumerate(items):
                    if item['kind']=='deletion':
                        continue
                    key = item['tag']
                    modified = next(z for z in item['probes'] if z['group']=='stress'
                                    and z['decisions']['M0']['modified'] and not z['decisions']['M0']['failed'])
                    probes = {'modified':modified,'event':item['probes'][0]}
                    plane = item['plane']
                    row = out.setdefault(key,dict(kind=item['kind'],samples={}))
                    off = (n+rep)%len(arms)
                    for position,arm in enumerate(arms[off:]+arms[:off]):
                        if arm=='FullTwo':
                            start = perf_counter()
                            _,field,_ = ref.update(plane)
                            ms = 1000*(perf_counter()-start)
                            assert digest_array(field)==base[key]['arms']["Two"]["hash"], key
                        for group,z in probes.items():
                            if arm=='FullTwo':
                                start = perf_counter()
                                dec = audit.motion.decision(gate,g,field,np.array(z['state']),np.array(z['nominal']))
                                r = dict(ms=ms+1000*(perf_counter()-start),solve_ms=ms,command=dec['command'])
                                assert r['command']==z['decisions']['M0']['command']
                            else:
                                r = request(sessions[arm],gate,g,plane,z,arm,True)
                                if group=='event':
                                    sessions[arm].save()
                            idx,slack,cost = reference(gate,g,item['j'],z,prepare(gate,g,z))
                            assert (idx>0 if group=='modified' else idx==0)
                            if arm!='FullTwo':
                                validate(r,arm,idx,slack,cost)
                            sample = row['samples'].setdefault(group,dict(id=z['id'],ref=idx,trials={}))
                            trials = sample['trials'].setdefault(arm,[])
                            if rep>=0:
                                if trials:
                                    assert trials[0]['command']==r['command']
                                trials.append(dict(**r,position=position))
            print(name,rep,flush=True)
    return out


def feedback(args,name,logs):
    path = args.live/(name+'_4.json')
    assert sha(path)==logs[path.name]
    log = read(path)
    g,c,p,_ = native.grid(name)
    contract = obs.signature(dict(grid=obs.contract(g,c.op,p.units.length),
        coefficients={k:digest_array(v) for k,v in native.coefficients(c).items()}))
    case = next(x for x in obs.load()['cases'] if x['id']==name)
    sensor = audit.motion.Motion(g,p,case,contract)
    checks = {a['source']:a['hash'] for a in log['checks']}
    full,v0 = full_solver(args,c,p,0.)
    prev = None
    rows = []
    arms = ['TwoOrdered','LocalOrdered','LocalGuard','LocalAny']
    with ExitStack() as stack:
        gate = stack.enter_context(controller(p))
        stack.enter_context(full)
        table = stack.enter_context(Placement(full,g,v0))
        sessions = {a:stack.enter_context(closing(Bounds(args.library,c.op))) for a in arms}
        for i,scan in enumerate(log['scans']):
            sensor.captures[i] = np.array(scan['state'])
            snap = sensor.observe(i,0.)
            assert snap.key==scan['key'] and sensor.scans[-1][1]['map_hash']==scan['map_hash']
            changed = prev!=snap.key
            if changed:
                if prev is None:
                    faces = gate.scene(np.array(snap.state),sensor.occ).faces
                    if len(faces):
                        table.place(faces)
                    else:
                        terminal_start(full)
                start = perf_counter()
                _,field,_ = full.update(snap.plane)
                elapsed = 1000*(perf_counter()-start)
                key = digest_array(field)
                assert key==checks[f's{i:02d}'], (name,i,key)
                prev = snap.key
            for z in (a for a in log['queries'] if a['scan']==i):
                assert log['scans'][int(z['source'][1:])]['key']==snap.key
                q = prepare(gate,g,z)
                idx,slack,cost = reference(gate,g,field,z,q)
                cmd = np.atleast_1d(q['actions'][idx]).tolist() if idx>=0 else None
                assert cmd==(z['decision']['step'] or {}).get('command')
                row = dict(ms=z['ms'],scan=i,changed=changed,ref=idx,solve_ms=elapsed if changed else 0.,
                           negative=z['decision']['h']<0,arms={})
                n = len(rows)%len(arms)
                for a in arms[n:]+arms[:n]:
                    r = request(sessions[a],gate,g,snap.plane,z,a,False)
                    validate(r,a,idx,slack,cost)
                    row['arms'][a] = r
                rows.append(row)
                changed = False
    assert len(rows)==len(log['queries'])
    print(name,len(rows),flush=True)
    return dict(rows=rows,scans=len(log['scans']),source=logs[path.name])


def main(args):
    if not __debug__:
        raise ValueError('enable assertions')
    args.out.mkdir(exist_ok=False,parents=True)
    meta = dict(sources={**provenance(args.library),args.two.name:sha(args.two),
                         Path(__file__).name:sha(Path(__file__))},cpu=sorted(os.sched_getaffinity(0)))
    results = {}
    base = read(BASE)['rows']
    for name in obs.SELECTED:
        if args.live:
            item = feedback(args,name,read(BASE.parent/'live.json')['logs'])
        else:
            item = paired(args,name,base)
        write_json(args.out/(name+'.json'),item)
        results[name] = item
    write_json(args.out/('feedback.json' if args.live else 'paired.json'),dict(cases=results,**meta))


if __name__=='__main__':
    ap = ArgumentParser(description=__doc__)
    for flag in ('run','library','two','out','live'):
        ap.add_argument('--'+flag,type=Path,required=flag!='live')
    main(ap.parse_args())
