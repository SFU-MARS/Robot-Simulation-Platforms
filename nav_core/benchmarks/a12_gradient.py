"""Compare local gradient and held-input CBF tests on the same M0 probes."""
import argparse
from copy import deepcopy
from itertools import product
from pathlib import Path

import numpy as np

from benchmarks import a12_methods_audit as audit, a12_motion as motion
from benchmarks.a12_native import read, obs, grid
from benchmarks.a_theory_validation import digest_array, sha, write_json
from nav_core.safety.witness import arc_step


def gradient(g, value, z):
    """Derivative of the cell's multilinear interpolant, in grid axis order.

    At knots use the cell selected by floor, except at nonperiodic upper limits.
    """
    f = (z-g.lo)/g.dx
    f[-1] %= g.n[-1]
    j = np.floor(f).astype(int)
    j[:-1] = np.minimum(j[:-1],g.n[:-1]-2)
    if np.any(f[:-1]<0) or np.any(f[:-1]>g.n[:-1]-1+1e-12):
        raise ValueError('outside derivative domain')
    t = f-j
    d = len(f)
    corners = np.array(list(product((0,1),repeat=d)))
    ids = corners+j
    ids[:,-1] %= g.n[-1]
    vals = value.reshape(g.shape)[tuple(ids.T)]
    weights = np.where(corners,t,1-t)
    grad = np.empty(d)
    for i in range(d):
        deriv = weights.copy()
        deriv[:,i] = 2*corners[:,i]-1
        grad[i] = (vals @ deriv.prod(axis=1))/g.dx[i]
    return grad


def compare(gate,g,w,x,nom):
    # Same nominal augmentation, control order, normalization and speed saturation
    # as cbf_controls. Verify all one-step decisions against saved outputs.
    z, u = gate.to_model(x), np.atleast_1d(gate.control_to_model(nom))
    plant = gate.plant_model
    dt = .05/gate.units.time
    hi = np.ones(1) if plant is None else plant.u_high
    axes = [np.unique(np.r_[np.linspace(-b,b,n),a])
            for a,b,n in zip(u,hi,([9] if plant is None else [5,9]))]
    cand = np.array(list(product(*axes)))
    costs = np.sum(((cand-u)/hi)**2,axis=1)
    cand = cand[np.argsort(costs,kind='stable')]
    field = motion.Field(g,w)
    h = float(field.hj_margin(z[None])[0])
    pt = z if plant is None else z[[0,1,3,2]]
    grad = gradient(g,w,pt)
    states = np.repeat(z[None],len(cand),axis=0)
    if plant is None:
        arc_step(states,cand[:,0],dt)
        speed = 1.
        actuator = grad[2]*cand[:,0]
    else:
        states = plant.step_batch(states,cand,dt)
        speed = z[3]
        a = cand[:,0].copy()
        if speed<=plant.v_min:
            a = np.maximum(a,0.)
        if speed>=plant.v_max:
            a = np.minimum(a,0.)
        actuator = grad[2]*a+grad[3]*cand[:,1]
    hn = field.hj_margin(states)
    rate = speed*(grad[0]*np.cos(z[2])+grad[1]*np.sin(z[2]))+actuator
    step = hn-.8*h
    linear = dt*rate+.2*h

    def choice(s):
        ok = np.flatnonzero(s>=0)
        if not len(ok):
            return None
        i = ok[0]
        action = np.atleast_1d(gate.controls_to_phys(cand[i:i+1])[0])
        return dict(command=action.tolist(),hn=float(hn[i]),step_slack=float(step[i]),
                    gradient_slack=float(linear[i]))
    return dict(h=h,step=choice(step),gradient=choice(linear),
                step_best=float(step.max()),gradient_best=float(linear.max()))


def summarize(rows):
    def action(a):
        return None if a is None else a['command']
    pairs = [(r['step'],r['gradient']) for r in rows]
    feasible = [r for r in rows if r['h']>=0 and r['gradient'] is not None]
    return dict(n=len(rows),step_failed=sum(a is None for a,b in pairs),
        gradient_failed=sum(b is None for a,b in pairs),
        changed=sum(action(a)!=action(b) for a,b in pairs),
        step_only=sum(a is not None and b is None for a,b in pairs),
        gradient_only=sum(a is None and b is not None for a,b in pairs),
        gradient_nonnegative=len(feasible),
        fails_step=sum(r['gradient']['step_slack']<0 for r in feasible),
        next_negative=sum(r['gradient']['hn']<0 for r in feasible))


def run(root,out):
    out.mkdir(exist_ok=False)
    data = obs.load()
    rows = []
    sources = {}
    for part in ['replay','frozen']:
        folder = root/('check_'+part)
        manifest = read(folder/'manifest.json')
        for path in sorted(folder.glob('*_probes.json')):
            field = path.name[:-len('_probes.json')]
            src = folder/(field+'.json')
            for f in (src,path):
                assert manifest['hashes'][f.name]==sha(f)
            meta = read(src)['info']
            with np.load(root/part/(field+'.npz')) as arr:
                w = arr['M0']
                assert digest_array(w)==meta['hashes']['M0']
            name = meta['case']
            old = read(obs.BASE/(name+'.json'))
            g = grid(name)[0] if part=='replay' else audit.domain(old)
            p,_,v0 = obs.worker_inputs(old['robot'],obs.load_profile(old['robot']).sensor.range)
            cfg = deepcopy(data['study'])
            cfg['safety']['unknown']='free'
            kind,kw = obs.options(cfg,p.name,'M4')
            gate = obs.make_filter(p,kind,v0,**kw)
            sources[field]=dict(probes=sha(path),reference=meta['hashes']['M0'])
            try:
                for r in read(path):
                    if 'decisions' not in r:
                        continue
                    trial=compare(gate,g,w,np.array(r['state']),np.array(r['nominal']))
                    prior = r['decisions']['M0']
                    assert prior['h']==trial['h'] and prior['slack']==trial['step_best']
                    assert prior['command']==(trial['step'] or {}).get('command')
                    rows.append(dict(field=field,id=r['id'],stage=meta['stage'],group=r['group'],
                                     state=r['state'],nominal=r['nominal'],**trial))
            finally:
                gate.close()
    assert len(sources)==79 and len(rows)==5934
    result = {stage:{kind:summarize([r for r in rows if (stage=='all' or r['stage']==stage)
                                    and r['group']==kind]) for kind in ['event','path','stress']}
              for stage in ['all','A10','A11','A12']}
    write_json(out/'trials.json',rows)
    write_json(out/'gradient.json',dict(results=result,inputs=sources,source=sha(__file__),
               trials_sha=sha(out/'trials.json')))
    print(result['all'])


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--root',type=Path,required=True)
    parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args()
    run(args.root,args.out)
