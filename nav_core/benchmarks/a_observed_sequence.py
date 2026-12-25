"""Short scan replay with fixed grids and complete updates, before MPPI/async.

Physical world is used for LiDAR raycasting and diagnostic clearance only.
The PDE receives the accumulated observed map, never physical geometry.
"""
import argparse
from copy import deepcopy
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
from fast_brt.corner_numba import grid_min_value
from fast_brt.initializer_certificate import UpwardInitializer

OUT=Path('benchmarks/results/experiment_a/a11_observed_sequence')
BASE=OUT.parent/'theory_validation'


def solve_complete(raw,ell,op):
    """Use existing certificate and solver; never implement a new PDE stencil."""
    U=np.minimum(raw,ell)
    U[[0,-1]]=ell[[0,-1]];U[:,[0,-1]]=ell[:,[0,-1]]
    up=UpwardInitializer(U,ell,op)
    cert=up.check()
    for budget in [1,8,32,128,512,2048,8192,30000]:
        if cert['certified']:break
        cert=up.advance(budget-up.sweeps)
    if not cert['certified']:raise RuntimeError('strict initializer certificate not reached')
    W,info=op.solve(up.value,ell,mode='full_g',tol=1e-11,budget=30000)
    return W,dict(max_certificate=cert,max_sweeps=up.sweeps,max_seconds=up.seconds,min=info)


def run_case(name,protocol,out):
    set_num_threads(1)
    data=load();case=next(c for c in data['cases'] if c['id']==name)
    profile,_,v0=worker_inputs(case['robot'],load_profile(case['robot']).sensor.range)
    old=json.loads((BASE/(name+'.json')).read_text());g,_,_,op=problem(old,v0)
    spec=scene(case);grid=OccupancyGrid(*spec['grid'],profile.map.resolution)
    cfg=deepcopy(data['study']);cfg['safety']['unknown']='free'
    kind,kw=options(cfg,profile.name,'M4');gate=make_filter(profile,kind,v0,**kw)
    axes=g.axes();xx,yy=np.meshgrid(*axes[:2],indexing='ij')
    xy=np.stack((xx,yy),axis=-1)*profile.units.length
    mask=np.ones(op.shape,bool);mask[[0,-1]]=False;mask[:,[0,-1]]=False
    theta=np.arange(profile.sensor.n_rays)*profile.sensor.fov/profile.sensor.n_rays
    u=np.zeros(profile.model.n_control)
    rows=[];cache={};prior_state=None;prior_occ=None;prior_faces=None;prior_key=None
    previous_W=None;fields={};contract=digest_array(np.r_[g.lo,g.dx,op.speeds,op.theta,op.dt,op.w_max,op.a_max])
    for event,t in enumerate(protocol['times_s']):
        state=profile.model.step(np.array(case['start']),u,t)
        start=perf_counter()
        pose=profile.sensor_pose(state)
        ranges=spec['w'].raycast(pose[:2],theta+pose[2],profile.sensor.range)
        grid.integrate_scan(pose,theta,ranges,profile.sensor.range,profile.sensor.range_min)
        map_state=grid.state();occ=map_state==OCCUPIED
        model=gate.scene(state,grid);faces=model.faces
        assert not model.corners and len(faces)>0
        face_hash=digest_array(np.array([np.r_[c,hl,hw,b] for c,hl,hw,b in faces.rectangles()]))
        plane=occupied_cell_level(grid,xy,profile.footprint_radius)/profile.units.length
        ell=np.broadcast_to(plane[:,:,None,None],op.shape).copy()
        key=(contract,digest_array(ell))
        observed_seconds=perf_counter()-start
        reused=key in cache;stale=None
        if previous_W is not None:
            stale=dict(max_W_minus_ell=float(np.maximum(previous_W-ell,0)[mask].max()),
                residual_F=float(np.abs(op.step_numpy(previous_W,ell)-previous_W)[mask].max()),
                newly_negative_ell_but_old_W_nonnegative=int(np.sum(mask&(ell<0)&(previous_W>=0))))
        query_seconds=0.;raw_sha=None;solve_info=None;check_start=perf_counter()
        if reused:
            W,reference,solve_info=cache[key]
            residual=float(np.max(np.abs(op.step_numpy(W,ell)-W)[mask]))
            assert residual<=1e-10
            assert np.all(W<=ell+1e-12)
            method_seconds=observed_seconds+perf_counter()-check_start
            validation_seconds=0.
        else:
            solve_started=perf_counter()
            begun=perf_counter();raw=grid_min_value(v0,g,faces).reshape(op.shape);query_seconds=perf_counter()-begun
            raw_sha=digest_array(raw)
            if event==0:
                frozen=json.loads((BASE.parent/'a1_detection_free'/(name+'.json')).read_text())
                assert raw_sha==frozen['initializer']['raw_sha256']
                assert digest_array(map_state)==frozen['snapshot']['map_state_sha256']
            W,solve_info=solve_complete(raw,ell,op)
            method_seconds=observed_seconds+perf_counter()-solve_started
            # Independent evaluation after method timing; never passed to initializer.
            begun=perf_counter()
            J,upper=op.solve(ell,ell,mode='full_f',tol=1e-12,budget=30000)
            low=np.full(op.shape,float(ell.min()));low[[0,-1]]=ell[[0,-1]];low[:,[0,-1]]=ell[:,[0,-1]]
            L,lower=op.solve(low,ell,mode='full_f',tol=1e-12,budget=30000)
            reference=dict(comparison=comparison(W,J,mask),bracket=float(np.abs(J-L)[mask].max()),
                upper=upper,lower=lower)
            validation_seconds=perf_counter()-begun
            cache[key]=(W,reference,solve_info)
        cmp=reference['comparison']
        passed=bool(solve_info['max_certificate']['certified'] and solve_info['min']['residual_F']<=1e-10
            and reference['upper']['converged'] and reference['lower']['converged']
            and reference['bracket']<=1e-8 and cmp['max_abs']<=1e-8 and cmp['miss']==0 and cmp['extra']==0)
        if event==1:assert reused, 'duplicate initial scan must reuse identical discrete problem'
        if prior_key is not None and key!=prior_key:
            assert W is not previous_W, 'changed problem cannot publish the previous field as current'
        physical_clearance=float(spec['w'].distance(state[:2])[0]-profile.footprint_radius)
        query=np.r_[state[:2]/profile.units.length,state[2]]
        if len(state)==4:query=np.r_[query[:2],profile.units.speed_to_model(state[3]),state[2]]
        inside=bool(g.contains(query[:2])[0])
        query_value=float(g.interpolate(W.reshape(g.shape),query[None,:])[0]) if inside else None
        prior_query=float(g.interpolate(previous_W.reshape(g.shape),query[None,:])[0]) if inside and previous_W is not None else None
        row=dict(event=event,observation_time_s=t,state_physical=state.tolist(),control=u.tolist(),
            occupied_cells=int(occ.sum()),map_changed=prior_state is None or not np.array_equal(prior_state,map_state),
            occupied_added=int(occ.sum()) if prior_occ is None else int(np.sum(occ&~prior_occ)),
            occupied_removed=0 if prior_occ is None else int(np.sum(~occ&prior_occ)),
            faces_changed=prior_faces!=face_hash,ell_changed=prior_key!=key,ell_sha256=key[1],
            reuse=reused,solve_performed=not reused,passed=passed,comparison=cmp,
            raw_initializer_sha256=raw_sha,
            max_certificate=solve_info['max_certificate'],reference_bracket=reference['bracket'],
            detection_and_ell_seconds=observed_seconds,cached_query_seconds=query_seconds,
            method_seconds=method_seconds,evaluator_seconds=validation_seconds,
            meets_scan_period=method_seconds<=protocol['scan_period_s'],stale_field=stale,
            physical_clearance_m=physical_clearance,
            current_state_query=dict(inside_fixed_grid=inside,current_value=query_value,previous_value=prior_query,
                note='No extrapolation outside the archived fixed grid; rolling-grid deployment is not tested here.'),
            publication='Only completed current-ell field retained; offline replay blocks, no controller uses stale values.')
        rows.append(row)
        delta_theta=np.angle(np.exp(1j*(axes[-1]-state[2])))
        kt=int(np.argmin(np.abs(delta_theta)))
        speed=profile.units.speed_to_model(state[3]) if len(state)==4 else op.speeds[0]
        kv=int(np.argmin(abs(op.speeds-speed)))
        fields['ell_'+str(event)]=plane;fields['W_'+str(event)]=W[:,:,kv,kt]
        fields['occ_'+str(event)]=occ
        print(name,event,'t',t,'reuse',reused,'added/removed',row['occupied_added'],row['occupied_removed'],
              'error',cmp['max_abs'],'seconds',round(method_seconds,3),'PASS',passed,flush=True)
        write_json(out/(name+'_trace.json'),dict(protocol=protocol,case=case,events=rows,complete=False))
        if not passed:raise RuntimeError('sequence correctness check failed: '+name)
        prior_state=map_state.copy();prior_occ=occ.copy();prior_faces=face_hash;prior_key=key;previous_W=W
    gate.close()
    result=dict(protocol=protocol,case=case,events=rows,complete=True,
        grid_contract_sha256=contract,grid=old['grid'],asset_sha256=sha(Path('..')/profile.base_value),
        all_passed=all(r['passed'] for r in rows),
        solves=sum(r['solve_performed'] for r in rows),reuses=sum(r['reuse'] for r in rows),
        scope='Offline accumulated-scan replay; fixed grid and complete solver. No asynchronous publication, MPPI, CBF or closed-loop safety claim.')
    write_json(out/(name+'_trace.json'),result)
    np.savez_compressed(out/(name+'.npz'),x=axes[0]*profile.units.length,y=axes[1]*profile.units.length,**fields)
    plot_trace(result,fields,xy,out)
    return result


def plot_trace(r,fields,xy,out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Polygon
    from benchmarks.a1_gallery import vertices
    from benchmarks import a1_plot_style as s
    events=[0,len(r['events'])//2,len(r['events'])-1]
    fig,axs=plt.subplots(2,3,figsize=(14,8))
    for col,event in enumerate(events):
        row=r['events'][event];plane=fields['ell_'+str(event)];W=fields['W_'+str(event)]
        for rr,field in enumerate([plane,W]):
            ax=axs[rr,col];ax.pcolormesh(xy[:,:,0],xy[:,:,1],field<0,shading='nearest',
                cmap=ListedColormap(['white','#f5d9bb' if rr==0 else '#dbc4e5']),vmin=0,vmax=1)
            ax.contour(xy[:,:,0],xy[:,:,1],field,[0],colors=[s.DETECTED if rr==0 else s.METHOD],linewidths=1.4)
            for box in r['case']['boxes']:
                ax.add_patch(Polygon(vertices(box['center'],*box['half'],box['yaw']),color=s.PHYSICAL,zorder=3))
            positions=np.array([q['state_physical'][:2] for q in r['events'][:event+1]])
            ax.plot(*positions.T,'o-',color=s.ROBOT,ms=3,lw=1.5,zorder=5)
            ax.set(aspect='equal',xlim=(xy[0,0,0],xy[-1,0,0]),ylim=(xy[0,0,1],xy[0,-1,1]),xlabel='world x (m)',ylabel='world y (m)')
            label='Observed obstacles: ell < 0' if rr==0 else 'Complete update: W < 0'
            ax.set_title(f'{label}\nt={row["observation_time_s"]:.1f}s | '+('reuse' if row['reuse'] else 'update'),fontsize=11)
    fig.suptitle(r['case']['id'].replace('burger_','Burger ')+' | Accumulated LiDAR scans and updates',fontsize=16)
    fig.text(.5,.02,'Orange = observed obstacle region including footprint; purple = BRT slice; red = prescribed robot positions.\nOffline replay with full solves; observation times are not solver wall times. No physical BRT overlay.',ha='center',fontsize=10)
    fig.tight_layout(rect=(0,.08,1,.95));fig.savefig(out/(r['case']['id']+'_sequence.png'),dpi=170);plt.close(fig)


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--out',type=Path,default=OUT);args=ap.parse_args()
    out=args.out;protocol=json.loads((out/'protocol.json').read_text())
    sources=[Path(__file__),Path('nav_core/mapping/collision.py'),Path('nav_core/mapping/occupancy.py'),
        Path('nav_core/robots/dynamics.py'),Path('nav_core/robots/profile.py'),Path('nav_core/safety/scene.py'),
        Path('nav_core/mapping/obstacles.py'),Path('nav_core/mapping/tracking.py'),
        Path('benchmarks/a_v0_reuse.py'),MANIFEST]+[Path('../fast-brt/fast_brt')/p for p in
        ['initializer_certificate.py','upper_envelope.py','theory_reference.py','corner_numba.py','query.py']]
    sources += [Path('../robots')/(name.split('_A')[0]+'.yaml') for name in protocol['selected']]
    protocol=dict(protocol,source_sha256={str(p):sha(p) for p in sources})
    results=[]
    for name in protocol['selected']:
        dest=out/(name+'_trace.json')
        if dest.exists():
            old=json.loads(dest.read_text())
            if old.get('complete') and old['protocol']==protocol:
                results.append(old);continue
            raise ValueError('Existing incomplete or different replay; preserve it and choose another output directory.')
        results.append(run_case(name,protocol,out))
    write_json(out/'summary.json',dict(cases=results,all_passed=all(r['all_passed'] for r in results)))


if __name__=='__main__':main()
