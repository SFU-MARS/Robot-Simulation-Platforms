"""A1.2 step 1: fixed query-covering grids and successive LiDAR observations.

Only the observation changes. Keep the cached V0 initializer, complete max/min,
common operator and strict acceptance. No MPPI, deadlines or asynchronous solver.
Each completed solve is checkpointed; references are evaluation-only.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
from copy import deepcopy
import hashlib
import json
from pathlib import Path
from time import perf_counter

import numpy as np
from numba import set_num_threads
from benchmarks.a_scenarios import load, load_profile, scene, MANIFEST
from benchmarks.a_v0_reuse import problem
from benchmarks.a_theory_validation import sha, digest_array, comparison, write_json
from benchmarks.run import worker_inputs, options
from nav_core.mapping import OccupancyGrid, OCCUPIED
from nav_core.mapping.collision import occupied_cell_level
from nav_core.safety import make_filter
from fast_brt.corner import WindowGrid, WindowGrid4D
from fast_brt.corner_numba import grid_min_value
from fast_brt.initializer_certificate import UpwardInitializer
from fast_brt.theory_reference import MonotoneReference

OUT = Path('benchmarks/results/experiment_a/a12_observation')
BASE = OUT.parent/'theory_validation'
SELECTED = ['burger_A09', 'burger_A15', 'qbot_forward_A04', 'qbot_forward_A15']
SETTINGS = dict(method_tolerance=1e-11, reference_tolerance=1e-12, max_sweeps=30000,
                max_abs=1e-8, bracket=1e-8, residual=1e-10, query_margin_cells=2)


def signature(obj):
    return hashlib.sha256(json.dumps(obj, sort_keys=True, separators=(',', ':')).encode()).hexdigest()


def schedule(robot):
    times = [0., .1, .2, .3, .4] if robot == 'burger' else [0., .1, .2]
    rows = [dict(time_s=t, action='scan') for t in times]
    rows.insert(1, dict(time_s=0., action='same_snapshot'))
    rows.append(dict(time_s=times[-1], action='same_snapshot'))
    return rows


def covering_grid(g, xy, margin_cells=2):
    """Symmetric integer-cell expansion only; retain center, phase and axes."""
    need = float(np.max(np.abs(np.asarray(xy)-np.asarray(g.center)))) + margin_cells*g.dx[0]
    pad = max(0, int(np.ceil((need-g.half)/g.dx[0]-1e-10)))
    if not pad:
        return g, 0
    half = g.half+pad*g.dx[0]
    if isinstance(g, WindowGrid4D):
        out = WindowGrid4D(g.center, half, g.n_xy+2*pad, g.n_theta, g.theta_min,
                           n_v=g.n_v, v_min=g.v_min, v_max=g.v_max)
    else:
        out = WindowGrid(g.center, half, g.n_xy+2*pad, g.n_theta, g.theta_min)
    # Retain the stored spacing exactly; expanded nodes use its original phase.
    out.dx = g.dx.copy()
    out.lo = g.lo.copy(); out.lo[:2] -= pad*g.dx[:2]
    return out, pad


def model_query(profile, state):
    p = np.asarray(state[:2])/profile.units.length
    return np.r_[p, profile.units.speed_to_model(state[3]), state[2]] if len(state)==4 else np.r_[p,state[2]]


def checked_query(g, field, point):
    """Do not let WindowGrid.interpolate silently clip a robot query."""
    point = np.asarray(point)
    hi = g.lo[:2]+(g.n[:2]-1)*g.dx[:2]
    if not np.isfinite(point).all() or np.any(point[:2]<g.lo[:2]) or np.any(point[:2]>hi):
        raise ValueError('robot XY outside fixed grid; extrapolation/clipping forbidden')
    if isinstance(g, WindowGrid4D) and not g.v_min <= point[2] <= g.v_max:
        raise ValueError('robot speed outside fixed speed axis')
    return float(g.interpolate(field.reshape(g.shape), point[None])[0])


def contract(g, op, scale):
    return dict(shape=list(op.shape), grid_shape=list(g.shape), lo=g.lo.tolist(), dx=g.dx.tolist(),
                theta=op.theta.tolist(), speeds=op.speeds.tolist(), dt=op.dt, cfl=op.cfl,
                w_max=op.w_max, a_max=op.a_max, length_unit=scale,
                boundary='XY=ell; periodic theta; constrained speed',
                operator='MonotoneReference; complete full_g method, full_f evaluator')


def solve(raw, ell, op, name, event):
    initial = np.minimum(raw, ell)
    initial[[0,-1]] = ell[[0,-1]]; initial[:,[0,-1]] = ell[:,[0,-1]]
    start = perf_counter(); up = UpwardInitializer(initial, ell, op); check = up.check()
    for budget in [1,8,32,128,512,2048,8192,30000]:
        if check['certified']:
            break
        check = up.advance(budget-up.sweeps)
    max_time = perf_counter()-start
    print(name, event, 'max', check, flush=True)
    if not check['certified']:
        return None, dict(passed=False, phase='max', certificate=check)
    W, descent = op.solve(up.value, ell, mode='full_g', tol=SETTINGS['method_tolerance'], budget=SETTINGS['max_sweeps'])
    method_seconds = perf_counter()-start
    print(name, event, 'min sweeps', descent['sweeps'], 'residual', descent['residual_F'], flush=True)
    # References never enter the max/min initializer or its stopping decisions.
    began = perf_counter()
    J, upper = op.solve(ell, ell, mode='full_f', tol=SETTINGS['reference_tolerance'], budget=SETTINGS['max_sweeps'])
    lower_init = np.full(op.shape, float(ell.min()))
    lower_init[[0,-1]] = ell[[0,-1]]; lower_init[:,[0,-1]] = ell[:,[0,-1]]
    low, lower = op.solve(lower_init, ell, mode='full_f', tol=SETTINGS['reference_tolerance'], budget=SETTINGS['max_sweeps'])
    mask = np.ones(op.shape, bool);mask[[0,-1]] = False;mask[:,[0,-1]] = False
    cmp = comparison(W, J, mask); bracket = float(np.max(abs(J-low)[mask]))
    checks = dict(certificate=check['certified'], method_converged=descent['converged'],
                  references_converged=upper['converged'] and lower['converged'],
                  full_residual=descent['residual_F']<=SETTINGS['residual'],
                  reference_bracket=bracket<=SETTINGS['bracket'], matched_value=cmp['max_abs']<=SETTINGS['max_abs'],
                  full_state_signs=cmp['miss']==0 and cmp['extra']==0,
                  initializer_order=bool(np.max((low-up.value)[mask])<=1e-12),
                  terminal_bound=bool(np.all(W<=ell)))
    return (W,J,low), dict(passed=all(checks.values()), checks=checks, certificate=check,
                         max_seconds=max_time, max_sweeps=up.sweeps, min=descent, upper=upper, lower=lower,
                         method_seconds=method_seconds, evaluator_seconds=perf_counter()-began,
                         comparison=cmp, reference_bracket=bracket)


def setup(name):
    data = load();case = next(c for c in data['cases'] if c['id']==name)
    profile,_,v0 = worker_inputs(case['robot'], load_profile(case['robot']).sensor.range)
    old = json.loads((BASE/(name+'.json')).read_text());original,_,_,oldop = problem(old,v0)
    events = schedule(case['robot']);u = np.zeros(profile.model.n_control)
    states = [profile.model.step(np.array(case['start']),u,e['time_s']) for e in events]
    g,pad = covering_grid(original, np.array(states)[:,:2]/profile.units.length, SETTINGS['query_margin_cells'])
    shape = (g.n_xy,g.n_xy,len(oldop.speeds),g.n_theta)
    op = MonotoneReference(shape,g.dx[0],g.dx[1],g.axes()[-1],oldop.speeds,
                           oldop.w_max,oldop.a_max,oldop.cfl)
    assert op.dt==oldop.dt
    assert all(g.contains(z[:2]/profile.units.length, SETTINGS['query_margin_cells']*g.dx[0]-1e-12)[0] for z in states)
    meta = dict(case=name, robot=case['robot'], pad_cells_each_side=pad,
                original_shape=list(oldop.shape), fixed_contract=contract(g,op,profile.units.length),
                original_queries_inside=[bool(original.contains(z[:2]/profile.units.length)[0]) for z in states],
                events=events, states=[z.tolist() for z in states], control=u.tolist())
    return data,case,profile,v0,g,op,meta


def run_case(task):
    name,out,protocol = task;out=Path(out);set_num_threads(1)
    data,case,profile,v0,g,op,meta = setup(name)
    trace_path=out/(name+'_trace.json')
    if trace_path.exists():
        old=json.loads(trace_path.read_text())
        if old['protocol_signature']!=protocol['signature']:
            raise ValueError('provenance changed; use a fresh --out')
        if old['complete']:
            return old
    write_json(out/(name+'_preflight.json'),meta)
    print(name,'fixed grid',op.shape,'padding cells',meta['pad_cells_each_side'],flush=True)
    spec=scene(case);grid=OccupancyGrid(*spec['grid'],profile.map.resolution)
    cfg=deepcopy(data['study']);cfg['safety']['unknown']='free'
    kind,kw=options(cfg,profile.name,'M4');gate=make_filter(profile,kind,v0,**kw)
    xx,yy=np.meshgrid(*g.axes()[:2],indexing='ij');xy=np.stack((xx,yy),axis=-1)*profile.units.length
    angles=np.arange(profile.sensor.n_rays)*profile.sensor.fov/profile.sensor.n_rays
    contract_sha=signature(meta['fixed_contract']);previous=None;previous_occ=None;previous_map=None;last_faces=None
    map_version=0;ell_version=0;prior_key=None;cache={};rows=[];slices={}
    mask=np.ones(op.shape,bool);mask[[0,-1]]=False;mask[:,[0,-1]]=False
    try:
        for index,(event,state) in enumerate(zip(meta['events'],meta['states'])):
            t0=perf_counter();state=np.array(state)
            if event['action']=='scan':
                pose=profile.sensor_pose(state);ranges=spec['w'].raycast(pose[:2],angles+pose[2],profile.sensor.range)
                grid.integrate_scan(pose,angles,ranges,profile.sensor.range,profile.sensor.range_min)
            map_state=grid.state();occ=map_state==OCCUPIED
            if previous_map is None or not np.array_equal(map_state,previous_map):map_version+=1
            faces=gate.scene(state,grid).faces
            assert len(faces)>0
            face_sha=digest_array(np.array([np.r_[c,hl,hw,b] for c,hl,hw,b in faces.rectangles()]))
            plane=occupied_cell_level(grid,xy,profile.footprint_radius)/profile.units.length
            ell=np.broadcast_to(plane[:,:,None,None],op.shape).copy()
            assert np.isfinite(ell).all()
            ell_sha=digest_array(ell);key=signature(dict(contract=contract_sha,ell=ell_sha))
            if key!=prior_key:ell_version+=1
            raw_start=perf_counter();raw=grid_min_value(v0,g,faces).reshape(op.shape);raw_time=perf_counter()-raw_start
            raw_sha=digest_array(raw)
            observation_seconds=perf_counter()-t0
            if index==0:
                original=json.loads((BASE.parent/'a1_detection_free'/(name+'.json')).read_text())
                assert digest_array(map_state)==original['snapshot']['map_state_sha256']
                if meta['pad_cells_each_side']==0:assert raw_sha==original['initializer']['raw_sha256']
            reused=key in cache;checkpoint=out/(name+'_'+key[:16]);resumed=False
            if reused:
                fields,info,origin=cache[key]
            elif checkpoint.with_suffix('.json').exists():
                saved=json.loads(checkpoint.with_suffix('.json').read_text())
                assert saved['protocol_signature']==protocol['signature'] and saved['key']==key and saved['raw_sha256']==raw_sha
                if not saved['info']['passed']:raise RuntimeError('preserved failed solve: '+str(checkpoint))
                if sha(checkpoint.with_suffix('.npz'))!=saved['arrays_sha256']:raise ValueError('checkpoint arrays differ')
                with np.load(checkpoint.with_suffix('.npz')) as z:fields=tuple(z[k] for k in ['W','J','lower'])
                info=saved['info'];origin=index;resumed=True
            else:
                fields,info=solve(raw,ell,op,name,index);origin=index
                record=dict(protocol_signature=protocol['signature'],key=key,raw_sha256=raw_sha,info=info)
                if fields is not None:
                    np.savez_compressed(checkpoint.with_suffix('.npz'),W=fields[0],J=fields[1],lower=fields[2])
                    record['arrays_sha256']=sha(checkpoint.with_suffix('.npz'))
                write_json(checkpoint.with_suffix('.json'),record)
                if not info['passed']:raise RuntimeError('strict solve failed: '+str(checkpoint))
            W,J,low=fields;cache[key]=(fields,info,origin)
            query=model_query(profile,state);q=checked_query(g,W,query);qref=checked_query(g,J,query);qlow=checked_query(g,low,query)
            query_pass=abs(q-qref)<=SETTINGS['max_abs'] and (q<0)==(qref<0) and abs(qref-qlow)<=SETTINGS['bracket']
            audit_start=perf_counter();residual=float(np.max(abs(op.step_numpy(W,ell)-W)[mask]))
            assert residual<=SETTINGS['residual'] and np.all(W<=ell)
            audit_seconds=perf_counter()-audit_start
            stale=None
            if previous is not None:
                stale=dict(query_value=checked_query(g,previous,query),
                    obstacle_nodes_old_nonnegative=int(np.sum(mask&(ell<0)&(previous>=0))),
                    residual=float(np.max(abs(op.step_numpy(previous,ell)-previous)[mask])))
            if event['action']=='same_snapshot':assert reused and key==prior_key
            method_seconds=observation_seconds+audit_seconds+(0. if reused else info['method_seconds'])
            row=dict(event=index,**event,state_physical=state.tolist(),map_version=map_version,ell_version=ell_version,
                     map_sha256=digest_array(map_state),ell_sha256=ell_sha,problem_sha256=key,faces_sha256=face_sha,
                     raw_initializer_sha256=raw_sha,faces_changed=last_faces!=face_sha,
                     occupied_added=int(occ.sum()) if previous_occ is None else int(np.sum(occ&~previous_occ)),
                     occupied_removed=0 if previous_occ is None else int(np.sum(~occ&previous_occ)),
                     reused=reused,source_event=origin,resumed_checkpoint=resumed,
                     passed=info['passed'] and query_pass,comparison=info['comparison'],
                     current_state_query=dict(inside_fixed_grid=True,value=q,reference=qref,lower=qlow,passed=query_pass),
                     strict_certificate=info['certificate'],reference_bracket=info['reference_bracket'],residual_F=residual,
                     observation_and_query_seconds=observation_seconds,raw_query_seconds=raw_time,
                     max_seconds=0. if reused else info['max_seconds'],min_seconds=0. if reused else info['min']['seconds'],
                     method_seconds=method_seconds,reference_seconds=0. if reused else info['evaluator_seconds'],
                     audit_seconds=audit_seconds,meets_0p1s_scan_period=method_seconds<=.1,stale_field=stale,
                     physical_clearance_m=float(spec['w'].distance(state[:2])[0]-profile.footprint_radius),
                     publication='blocking; completed field matches the current problem; no controller consumes it')
            rows.append(row)
            kv=int(np.argmin(abs(op.speeds-(query[2] if len(query)==4 else op.speeds[0]))))
            kt=int(np.argmin(abs(np.angle(np.exp(1j*(op.theta-state[2]))))))
            slices['ell_'+str(index)]=plane;slices['W_'+str(index)]=W[:,:,kv,kt];slices['J_'+str(index)]=J[:,:,kv,kt]
            slices['occ_'+str(index)]=occ
            np.savez_compressed(out/(name+'_slices.npz'),x=g.axes()[0]*profile.units.length,y=g.axes()[1]*profile.units.length,**slices)
            result=dict(protocol_signature=protocol['signature'],case=case,grid=meta,events=rows,complete=False,
                        all_passed=all(r['passed'] for r in rows))
            write_json(trace_path,result)
            print(name,index,event['action'],'reuse',reused,'query',q,'ref',qref,'PASS',row['passed'],flush=True)
            if not row['passed']:raise RuntimeError('query acceptance failed: '+name)
            previous=W;previous_map=map_state.copy();previous_occ=occ.copy();last_faces=face_sha;prior_key=key
        result['complete']=True;write_json(trace_path,result)
        plot_case(result,out)
        return result
    finally:
        gate.close()


def plot_case(result,out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon
    from matplotlib.colors import ListedColormap
    from benchmarks.a1_gallery import vertices
    from benchmarks import a1_plot_style as style
    name=result['case']['id'];rows=[r for r in result['events'] if r['action']=='scan'];rows=[rows[0],rows[len(rows)//2],rows[-1]]
    with np.load(out/(name+'_slices.npz')) as z:
        xx,yy=np.meshgrid(z['x'],z['y'],indexing='ij');fig,axs=plt.subplots(2,3,figsize=(14,8))
        for col,row in enumerate(rows):
            i=row['event'];ell=z['ell_'+str(i)];W=z['W_'+str(i)];J=z['J_'+str(i)]
            for rr,field in enumerate([ell,W]):
                ax=axs[rr,col];ax.pcolormesh(xx,yy,field<0,shading='nearest',cmap=ListedColormap(['white','#f5d9bb' if rr==0 else '#efddf1']),vmin=0,vmax=1)
                if field.min()<0<field.max():ax.contour(xx,yy,field,[0],colors=[style.DETECTED if rr==0 else style.METHOD],linewidths=1.3)
                if rr and J.min()<0<J.max():ax.contour(xx,yy,J,[0],colors=[style.REFERENCE],linestyles='--',linewidths=.8)
                for box in result['case']['boxes']:ax.add_patch(Polygon(vertices(box['center'],*box['half'],box['yaw']),color=style.PHYSICAL,zorder=3))
                positions=np.array([r['state_physical'][:2] for r in result['events'][:i+1]])
                ax.plot(*positions.T,'o-',color=style.ROBOT,ms=4,zorder=5)
                ax.set(aspect='equal',xlabel='world x (m)',ylabel='world y (m)',title=f'{"Observed ell < 0" if rr==0 else "Updated W < 0 + reference"}\nt={row["time_s"]:.1f}s | map v{row["map_version"]} / ell v{row["ell_version"]}')
                # Same detail extent for all panels; fixed PDE domain is reported separately.
                states=np.array(result['grid']['states'])[:,:2]
                verts=np.concatenate([vertices(b['center'],*b['half'],b['yaw']) for b in result['case']['boxes']]+[states])
                lo=verts.min(0)-.2;hi=verts.max(0)+.2
                ax.set_xlim(max(xx.min(),lo[0]),min(xx.max(),hi[0]));ax.set_ylim(max(yy.min(),lo[1]),min(yy.max(),hi[1]))
        fig.suptitle(name.replace('qbot_forward','forward-only QBot').replace('burger','Burger')+' | A1.2 successive observations',fontsize=15)
        fig.text(.5,.015,'Orange: observed cells + footprint. Purple: updated BRT slice. Teal dashed: SAME-ell numerical reference.\nGray: physical obstacles. Red: prescribed robot states (inside fixed grid). Detail view; no physical BRT or closed-loop safety claim.',ha='center',fontsize=10)
        fig.tight_layout(rect=(0,.085,1,.95));fig.savefig(out/(name+'_sequence.png'),dpi=165);plt.close(fig)


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--out',type=Path,default=OUT)
    ap.add_argument('--workers',type=int,default=2);ap.add_argument('--cases',nargs='+',choices=SELECTED,default=SELECTED)
    ap.add_argument('--preflight-only',action='store_true');args=ap.parse_args();args.out.mkdir(parents=True,exist_ok=True)
    files=[Path(__file__),MANIFEST]+[Path(p) for p in ['benchmarks/a_v0_reuse.py','benchmarks/a_theory_validation.py','benchmarks/a1_gallery.py','benchmarks/run.py','benchmarks/a_scenarios.py','nav_core/mapping/collision.py','nav_core/mapping/occupancy.py','nav_core/mapping/obstacles.py','nav_core/mapping/tracking.py','nav_core/safety/scene.py','nav_core/robots/dynamics.py','nav_core/robots/profile.py']]
    files += [Path('../fast-brt/fast_brt')/p for p in ['corner.py','corner_numba.py','query.py','theory_reference.py','initializer_certificate.py','upper_envelope.py']]
    files += [Path('../robots')/(r+'.yaml') for r in ['burger','qbot_forward']]
    protocol=dict(date='2026-12-25',selected=SELECTED,settings=SETTINGS,unknown='free',scan_period_s=.1,
                  schedules={r:schedule(r) for r in ['burger','qbot_forward']},controls='zero angular rate and acceleration; original complete initial states',
                  source_sha256={str(p):sha(p) for p in files},assets={r:sha(Path('..')/load_profile(r).base_value) for r in ['burger','qbot_forward']},
                  baseline_sha256={n:sha(BASE/(n+'.json')) for n in SELECTED},
                  scope='Fixed grid enlarged before scans only to contain robot queries. Full max/min, no warm start/sparse/deadline/async/MPPI. Same-snapshot actions do not reintegrate the scan. Physical world is sensing/evaluation only.')
    protocol['signature']=signature(protocol);path=args.out/'protocol.json'
    if path.exists() and json.loads(path.read_text())!=protocol:raise ValueError('protocol/source changed; preserve outputs and choose a fresh --out')
    write_json(path,protocol)
    if args.preflight_only:
        for name in args.cases:
            *_,meta=setup(name);write_json(args.out/(name+'_preflight.json'),meta);print(name,meta,flush=True)
        return
    results=[]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        futures={pool.submit(run_case,(name,str(args.out),protocol)):name for name in args.cases}
        for future in as_completed(futures):
            try:results.append(future.result())
            except Exception as e:
                write_json(args.out/(futures[future]+'_failure.json'),dict(case=futures[future],error=repr(e),protocol_signature=protocol['signature']))
                print('FAILED',futures[future],repr(e),flush=True)
            completed=[]
            for name in SELECTED:
                p=args.out/(name+'_trace.json')
                if p.exists():
                    r=json.loads(p.read_text())
                    if r.get('complete') and r['protocol_signature']==protocol['signature']:completed.append(r)
            write_json(args.out/'summary.json',dict(requested_cases=SELECTED,completed=len(completed),cases=completed,
                       all_passed=len(completed)==len(SELECTED) and all(r['all_passed'] for r in completed)))
    if len(results)!=len(args.cases) or not all(r['all_passed'] for r in results):raise SystemExit('Some selected cases failed; see preserved records.')


if __name__=='__main__':main()
