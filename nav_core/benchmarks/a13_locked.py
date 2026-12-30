"""Rebuild locked inputs and reference slacks before timing adaptive P2 variants."""
from argparse import ArgumentParser
from pathlib import Path

import numpy as np

from benchmarks.a13_timing import (BASE, Placement, audit, controller, digest_array,
                                    full_solver, native, obs, prepare, read, reference,
                                    sha, terminal_start, write_json)


def inputs(name):
    g,c,p,_ = native.grid(name)
    contract = obs.signature(dict(grid=obs.contract(g,c.op,p.units.length),
        coefficients={k:digest_array(v) for k,v in native.coefficients(c).items()}))
    case = next(x for x in obs.load()['cases'] if x['id']==name)
    return g,c,p,case,contract


def rebuild(args,name,logs):
    path = args.live/(name+'_4.json')
    assert sha(path)==logs[path.name]
    log = read(path)
    g,c,p,case,contract = inputs(name)
    sensor = audit.motion.Motion(g,p,case,contract)
    checks = {a['source']:a for a in log['checks']}
    full,v0 = full_solver(args,c,p,0.)
    prev = None
    rows,planes = [],[]
    with controller(p) as gate, full, Placement(full,g,v0) as table:
        for i,scan in enumerate(log['scans']):
            sensor.captures[i] = np.array(scan['state'])
            snap = sensor.observe(i,0.)
            assert snap.key==scan['key'] and sensor.scans[-1][1]['map_hash']==scan['map_hash']
            planes.append(snap.plane.copy())
            changed = prev!=snap.key
            if changed:
                if prev is None:
                    faces = gate.scene(np.array(snap.state),sensor.occ).faces
                    if len(faces):
                        table.place(faces)
                    else:
                        terminal_start(full)
                _,field,_ = full.update(snap.plane)
                check = checks[f's{i:02d}']
                assert digest_array(field)==check['hash'] and check['full']<=1e-10
                prev = snap.key
            for z in (a for a in log['queries'] if a['scan']==i):
                assert log['scans'][int(z['source'][1:])]['key']==snap.key
                q = prepare(gate,g,z)
                idx,slack,cost = reference(gate,g,field,z,q)
                cmd = np.atleast_1d(q['actions'][idx]).tolist() if idx>=0 else None
                assert cmd==(z['decision']['step'] or {}).get('command')
                rows.append(dict(ms=z['ms'],scan=i,changed=changed,ref=idx,slack=slack.tolist(),
                                 cost=cost.tolist(),state=z['state'],nominal=z['nominal']))
                changed = False
    assert len(rows)==len(log['queries'])
    target = args.out/(name+'.npz')
    np.savez(target,planes=np.array(planes))
    write_json(args.out/(name+'.json'),dict(rows=rows,sha=sha(target),log=logs[path.name]))
    print(name,len(rows),flush=True)


if __name__=='__main__':
    ap = ArgumentParser(description=__doc__)
    for flag in ('live','two','out'):
        ap.add_argument('--'+flag,type=Path,required=True)
    args = ap.parse_args()
    if not __debug__:
        raise ValueError('enable assertions')
    args.out.mkdir(exist_ok=False,parents=True)
    for name in reversed(obs.SELECTED):
        rebuild(args,name,read(BASE.parent/'live.json')['logs'])
