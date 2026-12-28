"""Independent CPU residual and decision checks for a12_methods outputs."""
import argparse
from copy import deepcopy
from pathlib import Path
from time import perf_counter
from statistics import median
import numpy as np

from benchmarks import a12_native as native, a12_observation as obs, a12_motion as motion
from benchmarks.a12_frozen import domain, scan
from benchmarks.a12_warm_update import clamp
from benchmarks.a_scenarios import reference
from benchmarks.a_theory_validation import digest_array, sha, write_json
from fast_brt.initializer_certificate import UpwardInitializer
from fast_brt.query import Faces

ARMS = ['M0','M1','M2','M3','M4','E']
N_EDGE = 64


def residual(op, w, ell, ref):
    """Compare at all interior nodes. Record both zero-set conventions explicitly."""
    inside = np.s_[1:-1,1:-1]
    d = (op.step_numpy(w,ell)-w)[inside]
    a, b = w[inside],ref[inside]
    e = a-b
    neg = b<0
    miss = neg & (a>=0)
    extra = ~neg & (a<0)
    edge = max(float(np.max(abs(w[[0,-1]]-ell[[0,-1]]))),
               float(np.max(abs(w[:,[0,-1]]-ell[:,[0,-1]]))))
    return dict(n=b.size, negative=int(neg.sum()), miss=int(miss.sum()), extra=int(extra.sum()),
                miss_closed=int(((b<=0)&(a>0)).sum()),extra_closed=int(((b>0)&(a<=0)).sum()),
                worst_miss=float(-b[miss].min()) if miss.any() else 0.,
                worst_extra=float(b[extra].max()) if extra.any() else 0.,
                positive=float(max(0,d.max())), negative_residual=float(max(0,-d.min())),
                full=float(np.max(abs(d))), boundary=edge, cap=float(max(0,(a-ell[inside]).max())),
                max_abs=float(np.max(abs(e))),mae=float(np.mean(abs(e))),
                high=float(e.max()),low=float(e.min()))


def problem(meta,old,p,v0,data,root):
    name = meta['case']
    if meta['stage']=='A12':
        g,c,_,_ = native.grid(name)
        op = c.op
        tag = meta['events'][0]['source']
        with np.load(root/name/(tag+'_input.npz')) as f:
            frames = f['frames']
        length = 2*frames[:,2]
        eff = np.minimum(length,v0.l_ref)
        assert v0.encoding=='linear'
        faces = Faces(frames[:,:2],frames[:,4],length,frames[:,2],frames[:,3],(length-eff)/2,eff/2)
    else:
        g = domain(old)
        m = old['grid']
        par = v0.dynamics_params
        op = obs.MonotoneReference(tuple(m['shape']),*g.dx[:2],g.axes()[-1],np.asarray(m['speeds']),
                                   par['wMax'],par.get('aMax',0.),m['cfl'])
        if meta['stage']=='A11':
            _,faces,_ = scan(old['case'],p,v0,data,g)
        else:
            a,b,normal = np.asarray(old['case']['faces']).transpose(1,0,2)
            faces = v0.place(a/p.units.length,b/p.units.length,normal)
    assert list(op.shape)==meta['shape']
    return g,op,faces


def placement(v0,g,faces,ell,meta):
    samples = []
    for i in range(4):
        start = perf_counter()
        raw = obs.grid_min_value(v0,g,faces).reshape(ell.shape)
        mid = perf_counter()
        seed = clamp(raw,ell)
        end = perf_counter()
        assert digest_array(raw)==meta['raw'] and digest_array(seed)==meta['seed']
        if i:
            samples.append([mid-start,end-mid])
    return samples


def stress(g,ref,ell,p,seed):
    """Deterministic off-node probes near the reference zero, outside current obstacles."""
    rng = np.random.default_rng(seed)
    mask = (abs(ref)<=.1)&(ell>0)
    mask[:3] = mask[-3:] = False
    mask[:,:3] = mask[:,-3:] = False
    if ref.shape[2]>1:
        mask[:,:,0] = mask[:,:,-1] = False
    possible = np.flatnonzero(mask)
    for i,k in enumerate(rng.choice(possible,min(N_EDGE,len(possible)),replace=False)):
        idx = np.asarray(np.unravel_index(k,ref.shape))
        if len(g.shape)==3:
            idx = idx[[0,1,3]]
        pt = g.lo + g.dx*(idx+rng.uniform(-.45,.45,len(idx)))
        x = [*list(pt[:2]*p.units.length),pt[-1]]
        if len(pt)==4:
            x.append(float(p.units.speed_to_phys(pt[2])))
        yield 'stress',i,np.array(x),np.zeros(p.model.n_control)


def probes(meta,case,g,p,ref,ell,data):
    for event in meta['events']:
        yield 'event',event['tag'],np.asarray(event['state']),np.zeros(p.model.n_control)
    if meta['stage']!='A12':
        route = reference(p,case,data['study'])
        state = np.asarray(case['start'])
        for i,action in enumerate(case['reference']):
            u = route.actions[action]
            yield 'path',i,state,u
            state = p.model.step(state,u,route.dt)
    yield from stress(g,ref,ell,p,421+meta['index'])


class Direct:
    def __init__(self,v0,faces):
        self.v0,self.faces = v0,faces

    def hj_margin(self,z):
        pts = z[:,[0,1,3,2]] if z.shape[1]==4 else z
        return self.v0.value(pts,self.faces)


def direct_decision(gate,model,x,u):
    info = []
    cmd,modified,fail = motion.cbf_controls(model,gate.to_model(x),gate.control_to_model(u),
        1,.05/gate.units.time,.2,plant=gate.plant_model,n_w=9,n_a=5,
        on_margin=lambda h,s:info.append((h,s)))
    h,slack=info[0]
    return dict(h=h,slack=slack,failed=int(fail),modified=bool(modified),
                command=None if fail else np.atleast_1d(gate.controls_to_phys(cmd)[0]).tolist())


def decisions(meta,w,g,gate,p,case,data,v0,faces):
    rows = []
    model = Direct(v0,faces)
    for kind,k,x,u in probes(meta,case,g,p,w['M0'],w['ell'],data):
        row = dict(group=kind,id=k,state=x.tolist(),nominal=u.tolist())
        rows.append(row)
        try:
            ref = motion.decision(gate,g,w['M0'],x,u)
        except ValueError as exc:
            if str(exc)!='state outside fixed domain' or meta['stage']=='A12':
                raise
            row['excluded'] = str(exc)
            continue
        result = {'M0':ref}
        for arm in ARMS[1:]:
            result[arm] = motion.decision(gate,g,w[arm],x,u)
        result['point'] = direct_decision(gate,model,x,u)
        row['decisions'] = result
    return rows


def summarize_decisions(rows,arm):
    pairs = [(r['decisions'][arm],r['decisions']['M0']) for r in rows if 'decisions' in r]
    diffs = [abs(a['h']-b['h']) for a,b in pairs]
    return dict(n=len(pairs),excluded=len(rows)-len(pairs),
        failed=sum(a['failed'] for a,b in pairs),
        changed=sum(a['command']!=b['command'] for a,b in pairs),
        lost=sum(a['failed']>b['failed'] for a,b in pairs),
        gained=sum(a['failed']<b['failed'] for a,b in pairs),
        changed_feasible=sum(not a['failed'] and not b['failed'] and a['command']!=b['command']
                             for a,b in pairs),
        h_error_sum=sum(diffs),h_error_max=max(diffs,default=0.),
        h_miss=sum(a['h']>=0>b['h'] for a,b in pairs),
        h_extra=sum(b['h']>=0>a['h'] for a,b in pairs))


def audit(path,root,out,data):
    meta = native.read(path)
    old = native.read(obs.BASE/(meta['case']+'.json'))
    p,_,v0 = obs.worker_inputs(old['robot'],obs.load_profile(old['robot']).sensor.range)
    with np.load(path.with_suffix('.npz')) as f:
        w = {k:f[k] for k in f.files}
    assert {k:digest_array(v) for k,v in w.items()}==meta['hashes']
    g,op,faces = problem(meta,old,p,v0,data,root)
    coeff = dict(cx=op.cx,cy=op.cy,bt=np.asarray(op.bt),bv=np.asarray(op.bv),
                 theta=op.theta,speeds=op.speeds,dt=np.asarray(op.dt))
    assert all(meta['coeff'][k]==digest_array(v) for k,v in coeff.items())
    ell = w['ell']
    ref = w['M0']
    assert meta['raw']==meta['hashes']['M1'] and meta['ell']==meta['hashes']['ell']
    seed = clamp(w['M1'],ell)
    assert digest_array(seed)==meta['seed'] and np.all(w['B']>=seed) and np.all(w['M3']<=seed)
    assert np.all(w['M2']<=w['B'])
    cert = UpwardInitializer(w['B'],ell,op).check()
    assert cert['certified']
    stats = {k:residual(op,w[k],ell,ref) for k in ARMS+['lower']}
    s = obs.SETTINGS
    for k in ['M0','lower','M2','M3','M4','E']:
        a = stats[k]
        assert a['boundary']==a['cap']==0 and a['negative_residual']<=s['residual']
        if k in ('M0','lower','M2'):
            assert a['full']<=s['residual'] and a['max_abs']<=s['bracket']
    assert np.max(w['lower']-w['B'])<=1e-12
    cost = placement(v0,g,faces,ell,meta)
    cfg = deepcopy(data['study'])
    cfg['safety']['unknown']='free'
    kind,kw = obs.options(cfg,p.name,'M4')
    gate = obs.make_filter(p,kind,v0,**kw)
    try:
        rows = decisions(meta,w,g,gate,p,old['case'],data,v0,faces)
    finally:
        gate.close()
    groups = {group:{k:summarize_decisions([r for r in rows if r['group']==group],k)
                     for k in ARMS+['point']} for group in sorted(set(r['group'] for r in rows))}
    write_json(out/(path.stem+'_probes.json'),rows)
    result = dict(info=meta,stats=stats,cbf=groups,cert=cert,placement=cost,faces=len(faces))
    write_json(out/path.name,result)
    print(path.stem,'M4',stats['M4']['max_abs'],'M3 extra',stats['M3']['extra'],
          'decisions',[(k,v['M3']['changed'],v['M3']['n']) for k,v in groups.items()],flush=True)


def main():
    ap = argparse.ArgumentParser()
    for name in ['native','inputs','out']:
        ap.add_argument('--'+name,type=Path,required=True)
    args = ap.parse_args()
    assert __debug__
    args.out.mkdir(parents=True,exist_ok=False)
    data = obs.load()
    for path in sorted(args.inputs.glob('A1*.json')):
        audit(path,args.native,args.out,data)
    write_json(args.out/'manifest.json',dict(source=sha(__file__),hashes={p.name:sha(p)
                                         for p in args.out.glob('*.json')}))


if __name__=='__main__':
    main()
