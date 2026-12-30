"""All modified addition probes. Compare ordered requests and a 64-sweep cold fallback."""
from argparse import ArgumentParser
from contextlib import closing, ExitStack
from pathlib import Path
from time import perf_counter
import numpy as np

from benchmarks.a13_timing import (obs, cases, controller, Bounds, request, validate, full_solver,
                                   audit, prepare, reference, terminal_start, digest_array,
                                   sha, provenance, write_json)


def experiment(args, name):
    g,c,p,items = cases(args.run,name)
    arms = ['TwoOrdered','LocalOrdered','LocalGuard']
    rows = {}
    with ExitStack() as stack:
        gate = stack.enter_context(controller(p))
        sessions = {a:stack.enter_context(closing(Bounds(args.library,c.op))) for a in arms}
        trial = stack.enter_context(closing(Bounds(args.library,c.op)))
        for item in items:
            if item['kind']=='deletion':
                continue
            plane, event = item['plane'],item['probes'][0]
            if item['kind']=='addition':
                # One timed terminal-start fallback per revision. Equivalent for every miss
                # on the same map. Do not feed its field back into the bounds.
                with full_solver(args,c,p,0.)[0] as full:
                    start = perf_counter()
                    terminal_start(full)
                    _,w,stats = full.update(plane)
                    cold = 1000*(perf_counter()-start)
                    diff = float(np.abs(w-item['j']).max())
                    assert diff<=1e-8
                    row = rows[item['tag']] = dict(cold_ms=cold,hash=digest_array(w),max_abs=diff,
                        residual=stats['final']['residual_F'],samples=[])
                for z in item['probes']:
                    if z['group']!='stress':
                        continue
                    q = prepare(gate,g,z)
                    idx,slack,cost = reference(gate,g,item['j'],z,q)
                    if idx<=0:
                        continue
                    sample = dict(id=z['id'],ref=idx,arms={})
                    n = len(row['samples'])%len(arms)
                    for a in arms[n:]+arms[:n]:
                        r = request(sessions[a],gate,g,plane,z,a,True)
                        validate(r,a,idx,slack,cost)
                        sample['arms'][a] = r
                    start = perf_counter()
                    trial.seed(plane,frozen=True)
                    qr = prepare(gate,g,z)
                    early = trial.solve([qr],local=True,two=True,policies=('ordered',),budget=64)[0]
                    if early:
                        command = np.atleast_1d(qr['actions'][early['ordered']['index']]).tolist()
                    else:
                        command = audit.motion.decision(gate,g,w,np.array(z['state']),np.array(z['nominal']))['command']
                    elapsed = 1000*(perf_counter()-start)
                    assert command==z['decisions']['M0']['command']
                    assert bool(early)==(sample['arms']['LocalOrdered']['k']<=64)
                    sample.update(fallback=not early,budget_ms=elapsed,combined_ms=elapsed+(0 if early else cold))
                    row['samples'].append(sample)
                print(item['tag'],len(row['samples']),round(cold,2),flush=True)
            for arm,b in [*sessions.items(),('LocalOrdered',trial)]:
                request(b,gate,g,plane,event,arm,True)
                b.save()
    return rows


if __name__=='__main__':
    parser = ArgumentParser(description=__doc__)
    for flag in ('run','library','two','out'):
        parser.add_argument('--'+flag,type=Path,required=True)
    args = parser.parse_args()
    if not __debug__:
        raise ValueError('enable assertions')
    args.out.mkdir(exist_ok=False,parents=True)
    data = {k:v for name in obs.SELECTED for k,v in experiment(args,name).items()}
    assert sum(len(v['samples']) for v in data.values())==157
    files = [Path(__file__),Path(__file__).with_name('a13_timing.py'),args.two]
    write_json(args.out/'interventions.json',dict(rows=data,sources={
        **provenance(args.library),**{f.name:sha(f) for f in files}}))
