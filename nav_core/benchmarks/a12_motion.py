"""ROS-free A1.2 motion diagnostic. Never send a command to a robot."""
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
from dataclasses import replace
from pathlib import Path
from statistics import median
from time import perf_counter, sleep

import numpy as np

from benchmarks import a12_open_loop as ol, a12_acceleration as acc, a12_native as native
from benchmarks.a12_frontend import AcceleratedSensor
from benchmarks.a12_async import LatestWorker, Publication, query_status
from benchmarks.a_theory_validation import sha, digest_array, write_json
from nav_core.safety.cbf_filter import cbf_controls


def full(gpu, c, plane):
    """Independent of primitive history. Dense full F from both sides."""
    op = c.op
    ell = np.broadcast_to(plane[:,:,None,None], op.shape).copy()
    low = np.full_like(ell,ell.min())
    low[[0,-1]]=ell[[0,-1]]
    low[:,[0,-1]]=ell[:,[0,-1]]
    output = [ell]
    budget = ol.obs.SETTINGS['max_sweeps']
    for start in (ell, low):
        w = np.empty_like(ell)
        count = np.zeros(1,np.int32)
        change = np.empty(budget)
        err = gpu.run(*op.shape,op.bt,op.bv,c.lower,op.cx,op.cy,c.center_upper,
                      start,ell,4,budget,1e-12,0.,w,count,np.empty((budget,3),np.int32),change)
        if err:
            raise RuntimeError(err.decode())
        assert 0<count[0]<=budget and change[count[0]-1]<=1e-12
        assert np.max(abs(op.step_numpy(w,ell)-w))<=1e-10
        output.append(w)
    return output


class Field:
    """Adapt (x,y,theta,v) in model units to the grid order. Reject extrapolation."""
    def __init__(self, g, w):
        self.g, self.w = g, w.reshape(g.shape)

    def hj_margin(self, z):
        pts = z[:,[0,1,3,2]] if z.shape[1]==4 else z
        g = self.g
        if (not np.isfinite(pts).all() or np.any(pts[:,:2]<g.lo[:2]) or
                np.any(pts[:,:2]>g.lo[:2]+(g.n[:2]-1)*g.dx[:2]) or
                (pts.shape[1]==4 and np.any((pts[:,2]<g.v_min)|(pts[:,2]>g.v_max)))):
            raise ValueError('state outside fixed domain')
        return g.interpolate(self.w, pts)


def decision(gate, grid, field, state, nominal):
    margins = []
    us, modified, failed = cbf_controls(
        Field(grid,field),gate.to_model(state),gate.control_to_model(nominal),
        1,.05/gate.units.time,.2,plant=gate.plant_model,n_w=9,n_a=5,
        on_margin=lambda h, slack:margins.append((h,slack)))
    h, slack = margins[0]
    command = np.atleast_1d(gate.controls_to_phys(us)[0])
    return dict(h=h,slack=slack,modified=bool(modified),failed=int(failed),
                command=command.tolist() if not failed else None)


def prescribed(p, start, u, t):
    # A finite braking pulse followed by coasting avoids endpoint ambiguity.
    if p.name=='qbot_forward' and t>.8:
        return p.model.step(p.model.step(start,u,.8),np.zeros_like(u),t-.8)
    return p.model.step(start,u,t)


def nominal(u, t):
    return u if t<.8 else np.zeros_like(u)


class Motion(AcceleratedSensor):
    def __init__(self,g,p,case,contract):
        super().__init__(g,p,case,contract)
        self.controls = np.zeros(p.model.n_control)
        if p.name=='qbot_forward':
            self.controls[0] = p.model.u_low[0]
        self.captures = {}

    def state(self,t):
        return self.captures[round(t*10)]


def drive(sensor, session, first, w, g, gate, n, phase, feedback):
    def solve(prev, snap):
        if prev.snapshot.key==snap.key:
            return prev.field,dict(action='reuse')
        _, value, stats = session.update(snap.plane)
        return value,stats

    def submit(i, deadline):
        snap = sensor.observe(i,deadline)
        worker.submit(snap)
        return snap

    x = np.asarray(first.state)
    last_ms = 0
    cmd = sensor.controls.copy()
    ticks = ol.events(n,phase)
    t0 = perf_counter()
    initial = Publication(replace(first,observed=t0),w,t0)
    worker = LatestWorker(solve,initial)
    futures, rows = {}, []
    stopped = None
    try:
        with ThreadPoolExecutor(max_workers=1) as mapping:
            for ms, query, i in ticks:
                deadline = t0+ms/1000
                sleep(max(0.,deadline-perf_counter()))
                tick = perf_counter()
                if feedback:
                    x = sensor.p.model.step(x,cmd,(ms-last_ms)/1000)
                else:
                    x = prescribed(sensor.p,sensor.start,sensor.controls,ms/1000)
                last_ms = ms
                if not query:
                    sensor.captures[i] = x.copy()
                    futures[i] = mapping.submit(submit,i,deadline)
                    continue
                snap = initial.snapshot if not i else futures[i].result() if futures[i].done() else None
                pub, backlog = worker.latest()
                now = perf_counter()
                status = query_status(pub,snap,now,.1) if snap else 'mapping_pending'
                result = None
                if status=='available':
                    result = decision(gate,g,pub.field,x,nominal(sensor.controls,ms/1000))
                    if result['failed']:
                        status = 'infeasible'
                    elif perf_counter()-pub.snapshot.observed>.1:
                        status = 'expired_during_decision'
                rows.append(dict(scan=i,ms=ms,state=x.tolist(),source=pub.snapshot.tag,
                                 status=status,backlog=backlog,decision=result,
                                 age_s=now-pub.snapshot.observed,jitter_s=tick-deadline,
                                 response_s=perf_counter()-deadline))
                if feedback:
                    if status!='available':
                        stopped = status
                        break
                    cmd = np.array(result['command'])
            for task in futures.values():
                task.result()
    finally:
        worker.close()
    assert worker.current.snapshot.tag==sensor.scans[-1][0].tag
    return [initial]+worker.results,dict(t0=t0,jobs=worker.jobs,queries=rows,stopped=stopped,
                                       drain_s=perf_counter()-t0)


def verify(args, name, sensor, pubs, stream, g, c, p, gate, case, contract, boot):
    # Reconstruct every actual observation outside timing, including dropped jobs.
    slow = ol.Sensor(g,p,case,contract)
    states = sensor.captures
    slow.state = lambda t:states[round(10*t)]
    for i,(snap,metrics) in enumerate(sensor.scans):
        a = slow.observe(i,perf_counter())
        assert a.key==snap.key and slow.scans[-1][1]['map_hash']==metrics['map_hash']
        acc.bitwise(a.plane,snap.plane)
    acc.bitwise(slow.occ.passes,sensor.occ.passes)
    acc.bitwise(slow.occ.hits,sensor.occ.hits)
    native_meta,*_ = acc.load_case(args.native,name)
    e = native_meta['events'][0]
    _,seed,j0,l0,_ = acc.snapshot(args.native/name,e)
    assert digest_array(seed)==boot['native_seed'] and e['raw_sha']==boot['raw']
    gpu = acc.CudaJacobi(args.reference)
    audits = []
    matches = 0
    decisions = 0
    # Hold one reference pair at a time.
    for pub in pubs:
        s = pub.snapshot
        ell,j,low = full(gpu,c,s.plane)
        if not audits:
            acc.bitwise(j,j0)
            acc.bitwise(low,l0)
        point = ol.obs.model_query(p,np.array(s.state))
        check = acc.reuse.evaluate(pub.field,ell,j,low,c.op,c,g,point)
        assert check['passed'] and check['certificate']['negative_residual']<=1e-11
        audits.append(dict(tag=s.tag,W=digest_array(pub.field),audit=check))
        for q in stream['queries']:
            if q['source']!=s.tag or q['decision'] is None:
                continue
            assert s.key==sensor.scans[q['scan']][0].key and 0<=q['age_s']<=.1
            ref = decision(gate,g,j,np.array(q['state']),nominal(sensor.controls,q['ms']/1000))
            q['reference'] = ref
            act = q['decision']
            assert abs(ref['h']-act['h'])<=1e-8 and (ref['h']<0)==(act['h']<0)
            same = ref['command']==act['command'] and ref['failed']==act['failed']
            decisions += 1
            matches += int(same)
    assert decisions==sum(q['decision'] is not None for q in stream['queries'])
    return audits,dict(compared=decisions,matched=matches)

def run(args,name):
    g,c,p,_ = native.grid(name)
    data = ol.obs.load()
    case = next(r for r in data['cases'] if r['id']==name)
    _,_,v0 = ol.obs.worker_inputs(p.name,p.sensor.range)
    cfg = deepcopy(data['study'])
    cfg['safety']['unknown']='free'
    kind,kw = ol.obs.options(cfg,p.name,'M4')
    contract = ol.obs.signature(dict(grid=ol.obs.contract(g,c.op,p.units.length),
        coefficients={k:digest_array(v) for k,v in native.coefficients(c).items()}))
    for feedback in (False,True):
        mode = 'feedback' if feedback else 'shadow'
        sensor = Motion(g,p,case,contract)
        sensor.captures[0] = p.model.step(sensor.start,sensor.controls,0.)
        gate = ol.obs.make_filter(p,kind,v0,**kw)
        try:
            first,field,session,boot = ol.bootstrap(args,sensor,c,g,gate,v0)
            with session:
                pubs,stream = drive(sensor,session,first,field,g,gate,args.scans,args.phase,feedback)
            print(name,mode,'measured',len(pubs),Counter(q['status'] for q in stream['queries']),flush=True)
            checks,cbf = verify(args,name,sensor,pubs,stream,g,c,p,gate,case,contract,boot)
        finally:
            gate.close()
        scans = [r for _,r in sensor.scans]
        stats = dict(scans=len(scans),changes=sum(x['geometry']['ell_changed'] for x in scans[1:]),
                     removals=sum(x['geometry']['removed_cells']>0 for x in scans[1:]),
                     published=len(pubs),superseded=sum(j['status']=='superseded' for j in stream['jobs']),
                     usable=sum(q['status']=='available' for q in stream['queries']),
                     modified=sum(q['status']=='available' and q['decision']['modified'] for q in stream['queries']),
                     queries=len(stream['queries']),stopped=stream['stopped'],cbf=cbf)
        print(name,mode,stats,flush=True)
        write_json(args.out/f'{name}_{mode}.json',dict(case=name,mode=mode,nominal=sensor.controls.tolist(),
                   boot=boot,scans=scans,stream=stream,audits=checks,summary=stats))


def frontend(args,name):
    g,c,p,_ = native.grid(name)
    case = next(k for k in ol.obs.load()['cases'] if k['id']==name)
    records = []
    for rep in range(4):
        a = ol.Sensor(g,p,case,{})
        b = AcceleratedSensor(g,p,case,{})
        if p.name=='qbot_forward':
            a.control[0] = b.control[0] = p.model.u_low[0]
        for sensor in (a,b):
            sensor.state = lambda t,s=sensor:prescribed(p,s.start,s.control,t)
        for i in range(args.scans):
            for sensor in ((a,b) if (rep+i)%2 else (b,a)):
                sensor.observe(i,perf_counter())
            sa,ta = a.scans[-1]
            sb,tb = b.scans[-1]
            assert sa.key==sb.key and ta['map_hash']==tb['map_hash'] and ta['geometry']==tb['geometry']
            acc.bitwise(a.occ.hits,b.occ.hits)
            acc.bitwise(a.occ.passes,b.occ.passes)
            if rep and i:
                records.append(dict(original=ta,jit=tb))
    result = {m:{k:median(r[m][k] for r in records)
                 for k in ('raycast_s','mapping_s','geometry_s','ready_s')} for m in ('original','jit')}
    write_json(args.out/f'{name}_frontend.json',dict(median=result,records=records))
    print(name,result,flush=True)


def main():
    ap = acc.parser()
    ap.add_argument('--reference',required=True,type=Path)
    ap.add_argument('--scans',type=int,default=20)
    ap.add_argument('--phase',type=int,default=40)
    args = ap.parse_args()
    if not __debug__ or not 2<=args.scans<=20 or args.phase not in range(50) or args.fraction!=.1:
        raise ValueError('requires assertions and fixed contract')
    args.out.mkdir(parents=True,exist_ok=False)
    protocol = acc.provenance(args)
    protocol.update(scans=args.scans,phase_ms=args.phase,query_ms=50,scan_ms=100,method='split50',
                    startup='preinitialized',brake_s=.8,control='discrete HJ-CBF, gamma .2, 9x5, no fallback',
                    scope='short fixed-domain diagnostic, simulated sample and hold, no hardware')
    files = [Path(__file__),args.reference,Path(ol.__file__),Path('benchmarks/a12_frontend.py'),
             Path('benchmarks/a12_native.py'),Path('benchmarks/a12_async.py'),ol.obs.MANIFEST,
             Path('../fast-brt/benchmarks/a12_full.py'),Path('../fast-brt/benchmarks/a12_successor.py'),
             Path('../fast-brt/fast_brt/a12_resident.cu'),Path('../fast-brt/fast_brt/a12_resident.py')]
    files.extend(Path('nav_core')/f for f in ('sim/world.py','mapping/collision.py','mapping/reuse.py',
                 'mapping/occupancy.py','robots/dynamics.py','safety/cbf_filter.py','safety/scene.py'))
    protocol['inputs'].update({str(f):sha(f) for f in files})
    write_json(args.out/'protocol.json',protocol)
    for name in args.cases:
        frontend(args,name)
        run(args,name)
    assert all(sha(f)==s for f,s in protocol['inputs'].items())
    write_json(args.out/'acceptance.json',dict(numerical=True,hashes={f.name:sha(f) for f in args.out.iterdir()}))


if __name__=='__main__':
    main()

