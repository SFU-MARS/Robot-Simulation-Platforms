"""P2.1–P2.3 paired offline audits of current-map step decisions."""
from argparse import ArgumentParser
from contextlib import closing
from pathlib import Path
import numpy as np

from benchmarks.a13_bounds import Bounds, controller, prepare, POLICIES, RADII
from benchmarks.a13_query import BASE, CHECKPOINTS, cases, audit, obs, sha, read, write_json


def reference(gate,g,field,probe,q):
    vals = audit.motion.Field(g,field).hj_margin(q['states'])
    slack = vals[1:]-.8*vals[0]
    good = np.flatnonzero(slack>=0)
    ref = int(good[0]) if len(good) else -1
    actions = q['actions'].reshape(len(slack),-1)
    if 'decisions' in probe:
        prior = probe['decisions']['M0']
        assert prior['h']==vals[0] and prior['slack']==slack.max()
        assert prior['command']==(actions[ref].tolist() if ref>=0 else None)
    scales = np.atleast_1d(gate.controls_to_phys(
        (np.ones(1) if gate.plant_model is None else gate.plant_model.u_high)[None])[0])
    cost = np.sum(((actions-actions[0])/scales)**2, axis=1)
    return ref, slack, cost


def check(answer, ref, slack, cost):
    for policy in POLICIES:
        r = answer[policy]
        i = r['index']
        if policy=='ordered' or ref<0 or (policy=='guard' and ref==0):
            assert i==ref, (answer,ref)
        assert i>=0 or ref<0
        if i>=0:
            assert slack[i]>=0
            r.update(slack=float(slack[i]),excess_cost=float(cost[i]-cost[ref]))
        else:
            assert slack.max()<0
    return answer


def audit_case(library,g,c,p,items,base):
    rows = {}
    with controller(p) as gate, closing(Bounds(library,c.op)) as dense, closing(
            Bounds(library,c.op)) as sparse:
        for item in items:
            if item['kind']=='deletion':
                continue
            key = item['tag']
            plane = item['plane']
            probes = item['probes']
            assert probes[0]['group']=='event'
            qs = [prepare(gate,g,z) for z in probes]
            # All counterfactual queries start from the same previous ordered event.
            local = []
            for q in qs:
                sparse.seed(plane,frozen=True)
                local.append(sparse.solve([q],local=True,two=True,record=True)[0])
            full = []
            for b,two in [(dense,False),(sparse,True)]:
                b.seed(plane,frozen=True)
                full.append(b.solve(qs,two=two,record=True,capture=True))
            d,t = dense.read(),sparse.read()
            assert np.array_equal(d.view(np.uint64), t.view(np.uint64))
            for arm in (d[...,0], d[...,1]):
                assert np.array_equal(arm[[0,-1]],item['ell'][[0,-1]])
                assert np.array_equal(arm[:,[0,-1]],item['ell'][:,[0,-1]])
            # M0 is approximate. Report rather than enforce exact inclusion.
            outside = max(0.,float(np.max(d[...,0]-item['j'])),float(np.max(item['j']-d[...,1])))
            del d,t
            results = []
            for j,(probe,q) in enumerate(zip(probes,qs)):
                ref,slack,cost = reference(gate,g,item['j'],probe,q)
                a,b = full[0][j],full[1][j]
                for policy in POLICIES:
                    assert all(a[policy][f]==b[policy][f] for f in ['k','edge','index'])
                results.append(dict(group=probe['group'],id=probe['id'],ref=ref,
                                    dense=check(a,ref,slack,cost), two=check(b,ref,slack,cost),
                                    local=check(local[j],ref,slack,cost)))
            rows[key] = dict(kind=item['kind'],reference_work=base[key]['arms']['Two']['n'],
                             outside_m0=outside,answers=results)
            print(key,len(results),outside,results[0]['local']['guard']['k'],flush=True)
    return rows


def provenance(library):
    return {f.name:sha(f) for f in [Path(__file__),library,BASE,
            *(Path(__file__).with_name('a13_'+s) for s in ['bounds.cu','bounds.py','query.py'])]}


def main(run,library,out):
    if not __debug__:
        raise ValueError('enable assertions')
    out.mkdir(exist_ok=False,parents=True)
    base = read(BASE)['rows']
    rows = {}
    for name in obs.SELECTED:
        batch = audit_case(library,*cases(run,name),base)
        write_json(out/(name+'.json'),batch)
        rows.update(batch)
    write_json(out/'audit.json',dict(rows=rows,sources=provenance(library),
                                    checkpoints=CHECKPOINTS,radii=RADII))


if __name__=='__main__':
    parser = ArgumentParser(description=__doc__)
    for flag in ('run','library','out'):
        parser.add_argument('--'+flag,type=Path,required=True)
    main(**vars(parser.parse_args()))
