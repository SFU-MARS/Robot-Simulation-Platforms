"""Frozen initial detection -> actual V0 -> upward certificate -> full G.

Retains the archived A1 grid/operator and complete-domain protocol.
No deadlines or spatial active sets. Only the matched detected-geometry reference
is required here. Physical-reference diagnostics run separately and never delay
saving or publishing the primary solver result.
"""
import argparse
from copy import deepcopy
from concurrent.futures import ProcessPoolExecutor, as_completed
import json
from pathlib import Path
from time import perf_counter
import numpy as np
from numba import set_num_threads
from benchmarks.a_scenarios import load_profile, MANIFEST, load, scene
from benchmarks.a1_gallery import detected
from benchmarks.run import options
from nav_core.safety import make_filter
from nav_core.mapping import boundary_edges
from fast_brt.corner import rectangles_plane
from benchmarks.a_theory_validation import comparison, digest_array, sha, write_json
from benchmarks.a_v0_reuse import problem
from benchmarks.run import worker_inputs
from fast_brt.corner_numba import grid_min_value
from fast_brt.initializer_certificate import UpwardInitializer

LEGACY_OUT=Path('benchmarks/results/experiment_a/a1_detection_certificate')
OUT=Path('benchmarks/results/experiment_a/a1_detection_free')
BASE=Path('benchmarks/results/experiment_a/theory_validation')
REUSE=Path('benchmarks/results/experiment_a/v0_reuse')


def evaluate(task):
    name,settings,source,out=task;set_num_threads(1);start=perf_counter();out=Path(out)
    old=json.loads((BASE/(name+'.json')).read_text())
    profile,_,v0=worker_inputs(old['robot'],load_profile(old['robot']).sensor.range)
    # Retain the archived spatial/state grid, operator and CFL exactly.
    g,_,_,op=problem(old,v0)
    data=load();case=next(c for c in data['cases'] if c['id']==name)
    cfg=deepcopy(data['study']);cfg['safety']['unknown']=settings['unknown']
    begun=perf_counter();det=detected(case,cfg,profile,v0)
    kind,kw=options(cfg,profile.name,'M4')
    gate=make_filter(profile,kind,v0,**kw)
    model=gate.scene(np.asarray(case['start']),det['grid'])
    faces=model.faces;n_obstacle=gate._n_obstacle_faces
    assert not model.corners and len(faces)>0
    assert kw['unknown']==settings['unknown']
    if settings['unknown']=='free':assert len(faces)==n_obstacle
    for a,b in zip(faces.rectangles()[:n_obstacle],det['rectangles']):
        np.testing.assert_array_equal(np.r_[a[0],a[1:]],np.r_[b[0],b[1:]])
    joint_records=[]
    if settings.get('joint_patches',False):
        from fast_brt.joint_placement import place_with_joints
        assert settings['unknown']=='free', 'joint prototype requires the free-policy baseline'
        aa=np.array([f.a for f in det['faces']])/profile.units.length
        bb=np.array([f.b for f in det['faces']])/profile.units.length
        nn=np.array([f.normal for f in det['faces']])
        patched=place_with_joints(v0,aa,bb,nn,[f.obstacle for f in det['faces']])
        for key in faces.__dataclass_fields__:
            np.testing.assert_allclose(getattr(patched.faces,key)[:len(faces)],getattr(faces,key),rtol=0,atol=1e-12)
        faces=patched.faces;joint_records=patched.patches
    rectangles=[dict(center=c.tolist(),half_length=float(hl),half_width=float(hw),beta=float(beta))
                for c,hl,hw,beta in faces.rectangles()]
    terminal_plane=rectangles_plane(g,faces.rectangles(),v0.alpha)
    triangle_target=settings.get('joint_target','rectangle')=='triangle'
    if triangle_target:
        from fast_brt.joint_terminal import joint_terminal_plane
        tight=joint_terminal_plane(g,faces,joint_records,v0.alpha)
        assert np.all(tight>=terminal_plane)
        assert np.all(tight<=rectangles_plane(g,faces.rectangles()[:n_obstacle],v0.alpha))
        terminal_plane=tight
    observed_target=settings.get('collision_target','rectangles')=='observed_cells'
    if observed_target:
        from nav_core.mapping.collision import occupied_cell_level
        assert settings['unknown']=='free' and not settings.get('joint_patches',False)
        xx,yy=np.meshgrid(*g.axes()[:2],indexing='ij')
        terminal_plane=occupied_cell_level(det['grid'],np.stack((xx,yy),axis=-1)*profile.units.length,
                                          profile.footprint_radius)/profile.units.length
        assert np.isfinite(terminal_plane).all()
    ell=np.broadcast_to(terminal_plane[:,:,None,None],op.shape).copy()
    detection_seconds=perf_counter()-begun
    snapshot=dict(scan_time_s=0.,noise_std=0.,unknown=kw['unknown'],
        obstacle_faces=n_obstacle,frontier_faces=len(faces)-n_obstacle-len(joint_records),
        detected_faces=[dict(a=f.a.tolist(),b=f.b.tolist(),normal=f.normal.tolist()) for f in det['faces']],
        frontiers=[np.array([e.a,e.b]).tolist() for e in boundary_edges(det['grid'],footprint_radius=profile.footprint_radius) if e.kind=='frontier'],
        rectangles=rectangles,face_collapse=faces.collapse.tolist(),
        sensor_pose=profile.sensor_pose(np.asarray(case['start'])).tolist(),
        sensor_range_m=profile.sensor.range,beam_count=profile.sensor.n_rays,
        map_origin=det['grid'].origin.tolist(),map_resolution_m=det['grid'].res,
        map_shape=list(det['grid'].state().shape),map_state_sha256=digest_array(det['grid'].state()),
        geometry_sha256=digest_array(np.array([np.r_[c,hl,hw,beta] for c,hl,hw,beta in faces.rectangles()])),
        footprint_radius_m=profile.footprint_radius,face_tol_cells=kw['face_tol_cells'],
        short_face_support=kw['short_face_support'],placement=kw['placement'],seconds=detection_seconds)
    if settings.get('joint_patches',False):
        snapshot.update(joint_patch_faces=len(joint_records),joint_patches=joint_records,
                        joint_patch_scope='Primitive bisector rectangles cover endcap triangles; no physical geometry used.')
    if triangle_target:
        snapshot.update(rectangle_role='cached primitive initializer supports, NOT the complete target',
            initializer_geometry_sha256=snapshot['geometry_sha256'],geometry_sha256=digest_array(terminal_plane),
            terminal_geometry=dict(kind='base_rectangles_union_joint_triangles',base_rectangle_count=n_obstacle,
                triangles_model=[r['triangle'] for r in joint_records],
                levelset='min(base, min_k max(patch_rectangle_k, triangle_halfplanes_k))'))
    if observed_target:
        snapshot.update(rectangle_role='cached primitive initializer supports, NOT the collision target',
            initializer_geometry_sha256=snapshot['geometry_sha256'],geometry_sha256=digest_array(terminal_plane),
            terminal_geometry=dict(kind='observed_occupied_cells_plus_circular_footprint',
                occupied_cells=int(np.sum(det['grid'].state()==2)),
                levelset='min_cell(signed_distance_to_closed_square_cell) - footprint_radius; divided by model length',
                scope='Observed occupied cells only; unknown remains free. No complete physical coverage claim.'))
    write_json(out/(name+'_snapshot.json'),snapshot)
    np.savez_compressed(out/(name+'_scan.npz'),hits=det['grid'].hits,passes=det['grid'].passes,state=det['grid'].state())
    begun=perf_counter();raw=grid_min_value(v0,g,faces).reshape(ell.shape)
    U=np.minimum(raw,ell);U[[0,-1]]=ell[[0,-1]];U[:,[0,-1]]=ell[:,[0,-1]]
    initialization=dict(raw_sha256=digest_array(raw),U_sha256=digest_array(U),ell_sha256=digest_array(ell),
        raw_upper_violation_count=int(np.sum(raw>ell+1e-12)),seconds=perf_counter()-begun,
        query='Production grid_min_value (raw PDE initializer), no CBF margin extensions',
        face_collapse=faces.collapse.tolist())
    del raw;gate.close()
    interior=np.ones(ell.shape,bool);interior[[0,-1]]=False;interior[:,[0,-1]]=False
    center=np.asarray(old['case']['focus'])/old['grid']['physical_length_per_model']
    X,Y=np.meshgrid(g.axes()[0]-center[0],g.axes()[1]-center[1],indexing='ij')
    yaw=old['case']['rotation'];width=old['grid']['roi_half_model']
    roi=np.broadcast_to(((abs(X*np.cos(yaw)+Y*np.sin(yaw))<=width)&
                        (abs(-X*np.sin(yaw)+Y*np.cos(yaw))<=width))[:,:,None,None],ell.shape)&interior
    masks=dict(interior=interior,roi=roi)
    gx,gy=np.meshgrid(*g.axes()[:2],indexing='ij')
    xy=np.column_stack([gx.ravel(),gy.ravel()])*profile.units.length
    ci,cj,valid=det['grid'].world_to_cell(xy)
    observed=np.zeros(len(xy),bool)
    observed[valid]=det['grid'].state()[ci[valid],cj[valid]]!=0
    observed=observed.reshape(gx.shape)
    obs_mask=interior & np.broadcast_to(observed[:,:,None,None],ell.shape)
    if obs_mask.any():masks['observed_center']=obs_mask
    if (obs_mask & roi).any():masks['observed_center_roi']=obs_mask & roi
    projection=UpwardInitializer(U,ell,op)
    trace=[dict(sweeps=0,seconds=0.,**projection.check())]
    print('START',name,'shape',op.shape,'initial violations',trace[-1]['violating_nodes'],flush=True)
    for budget in [1,8,32,128,512,2048,8192,settings['max_sweeps']]:
        if trace[-1]['certified']:break
        cert=projection.advance(budget-projection.sweeps)
        trace.append(dict(sweeps=projection.sweeps,seconds=projection.seconds,**cert))
        write_json(out/(name+'_checkpoint.json'),dict(id=name,stage='upward',trace=trace,source=source))
        print(name,'upward',trace[-1],flush=True)
    B=projection.value.copy();del projection
    result=dict(id=name,robot=old['robot'],world=old['world'],case=old['case'],grid=old['grid'],
        rectangles=rectangles,settings=settings,source=source,snapshot=snapshot,
        initializer=initialization,
        projection=dict(trace=trace,certified=trace[-1]['certified']),
        scope='Frozen initial scan; detected geometry with recorded unknown policy; archived grid/operator; terminal XY boundary; complete interior; actual V0 raw PDE query including fallback; no online windows/deadlines.')
    if triangle_target or observed_target:
        result.update(terminal_geometry=snapshot['terminal_geometry'],
            rectangle_role=snapshot['rectangle_role'])
    if not trace[-1]['certified']:
        result.update(passed=False,reason='strict supersolution certificate not reached',seconds=perf_counter()-start)
        np.savez_compressed(out/(name+'_failure.npz'),U=U,B=B,ell=ell)
        write_json(out/(name+'.json'),result);return result
    assert np.all(B>=U) and np.all(B<=ell)
    np.testing.assert_array_equal(B[[0,-1]],ell[[0,-1]])
    np.testing.assert_array_equal(B[:,[0,-1]],ell[:,[0,-1]])
    correction=(B-U)[interior]
    result['projection'].update(max_correction=float(correction.max()),mean_correction=float(correction.mean()),
        exact_unchanged_fraction=float(np.mean(correction==0)),retained_fraction_1e6=float(np.mean(correction<=1e-6)))
    del correction
    # Complete the method before computing an evaluator.
    W,sw=op.solve(B,ell,mode='full_g',tol=settings['tolerance'],budget=settings['max_sweeps'])
    print(name,'joint update',sw['sweeps'],'rF',sw['residual_F'],flush=True)
    write_json(out/(name+'_checkpoint.json'),dict(id=name,stage='references',projection=result['projection'],joint_update=sw,source=source))
    J,sj=op.solve(ell,ell,mode='full_f',tol=settings['reference_tolerance'],budget=settings['max_sweeps'])
    print(name,'upper reference',sj['sweeps'],'rF',sj['residual_F'],flush=True)
    low=np.full(ell.shape,float(ell.min()));low[[0,-1]]=ell[[0,-1]];low[:,[0,-1]]=ell[:,[0,-1]]
    lower,sl=op.solve(low,ell,mode='full_f',tol=settings['reference_tolerance'],budget=settings['max_sweeps']);del low
    print(name,'lower reference',sl['sweeps'],'rF',sl['residual_F'],flush=True)
    bracket=float(np.max(abs(J-lower)[interior]))
    stats={label:{key:comparison(A,J,m) for key,m in masks.items()} for label,A in [('raw',U),('certified',B),('updated',W)]}
    below=float(np.maximum(lower-B,0)[interior].max())
    idx=np.unravel_index(np.argmax(np.where(interior,J-U,-np.inf)),ell.shape)
    axes=g.axes();state=[float(axes[0][idx[0]]),float(axes[1][idx[1]])]
    if ell.shape[2]>1:state.append(float(axes[2][idx[2]]))
    state.append(float(axes[-1][idx[-1]]))
    result.update(reference=dict(upper=sj,lower=sl,bracket_width=bracket),joint_update=sw,
        comparisons=stats,below_reference_lower_max=below,
        witness=dict(index=list(map(int,idx)),state_model=state,
            U=float(U[idx]),B=float(B[idx]),updated=float(W[idx]),J=float(J[idx])),
        passed=bool(sw['converged'] and sj['converged'] and sl['converged'] and
            sw['residual_F']<=1e-10 and bracket<=1e-8 and
            stats['updated']['interior']['max_abs']<=1e-8 and below<=1e-12),seconds=perf_counter()-start)
    start_state=old['case']['start'];kt=int(np.argmin(abs(np.angle(np.exp(1j*(axes[-1]-start_state[2]))))))
    physical_speeds=np.array(old['grid']['speeds'])*profile.units.length/profile.units.time
    physical_speed=start_state[3] if len(start_state)==4 else profile.model.v
    kv=int(np.argmin(abs(physical_speeds-physical_speed)))
    slices=dict(x=axes[0],y=axes[1],theta=axes[-1],speeds=np.array(old['grid']['speeds']),
                start_indices=np.array([kv,kt]),witness_indices=np.array(idx))
    for label,A in [('U',U),('B',B),('W',W),('J',J),('ell',ell)]:
        slices[label+'_start']=A[:,:,kv,kt]
        slices[label+'_witness']=A[:,:,idx[2],idx[3]]
    # Physical geometry is cheap to draw; its PDE is a separate diagnostic job.
    physical_plane=((scene(case)['w'].distance(xy)-profile.footprint_radius)/profile.units.length).reshape(gx.shape)
    slices.update(physical_clearance=physical_plane,observed_center=observed)
    result['physical_reference']=dict(status='not_run',passed=False,
        reason='Separate finite-horizon accuracy study; not part of solver acceptance.')
    result['execution_protocol']='solver_only_v2'
    result['seconds']=perf_counter()-start
    tmp=out/(name+'.npz.tmp')
    with tmp.open('wb') as stream:np.savez_compressed(stream,**slices)
    tmp.replace(out/(name+'.npz'))
    write_json(out/(name+'.json'),result)
    write_json(out/(name+'_checkpoint.json'),dict(id=name,stage='solver_complete',passed=result['passed'],source=source))
    print('DONE',name,'PASS',result['passed'],'error',stats['updated']['interior']['max_abs'],
          'miss/extra',stats['updated']['interior']['miss'],stats['updated']['interior']['extra'],
          'seconds',result['seconds'],flush=True)
    return result


def validate_resume(result, source, settings, folder):
    """Reuse prior scientific results only when inputs and solver settings match.

    The pre-split runner is allowed solely via its verified archived source.
    Every geometry/kernel/asset/baseline hash must still match current inputs.
    """
    if result['settings'] != settings:
        raise ValueError('resume settings mismatch')
    old=result['source']
    for group in ('assets','baselines'):
        if old[group] != source[group]:raise ValueError('resume '+group+' mismatch')
    if set(old['code']) != set(source['code']):raise ValueError('resume code inventory mismatch')
    runner=Path(__file__).resolve()
    for key,digest in old['code'].items():
        if digest==source['code'][key]:continue
        if Path(key).resolve()!=runner:raise ValueError('resume scientific source mismatch: '+key)
        manifest=folder/'source_archive.json'
        archive=json.loads(manifest.read_text()) if manifest.exists() else {}
        item=archive.get(key,{})
        if item.get('sha256')!=digest or sha(folder/item['path'])!=digest:
            raise ValueError('resume runner archive missing or changed')
    if 'comparisons' in result and not (folder/(result['id']+'.npz')).exists():
        raise ValueError('resume result slices missing')


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--cases',nargs='*');ap.add_argument('--workers',type=int,default=4)
    ap.add_argument('--unknown',choices=['free','occupied'],default='free')
    ap.add_argument('--joint-patches',action='store_true',help='Opt-in connected-joint rectangle completion; separate results only')
    ap.add_argument('--joint-target',choices=['rectangle','triangle'],default='rectangle',
                    help='Triangle clips only the terminal; cached rectangle initializer is retained')
    ap.add_argument('--collision-target',choices=['rectangles','observed_cells'],default='rectangles',
                    help='Observed-cell target retains the unpatched cached primitive initializer')
    ap.add_argument('--out',type=Path);args=ap.parse_args()
    if args.collision_target=='observed_cells' and (args.unknown!='free' or args.joint_patches or args.joint_target!='rectangle'):
        ap.error('observed_cells requires unknown=free and no joint patches')
    if args.out is None:
        args.out=(OUT.parent/'a11_observed_cells' if args.collision_target=='observed_cells' else
                  OUT.parent/'a11_joint_triangles' if args.joint_target=='triangle' else
                  OUT.parent/'a11_joint_patches' if args.joint_patches else
                  OUT if args.unknown=='free' else OUT.parent/'a1_detection_occupied_v2')
    if args.joint_target=='triangle' and (not args.joint_patches or args.out.resolve()==(OUT.parent/'a11_joint_patches').resolve()):
        ap.error('triangle terminal requires --joint-patches and a separate output directory')
    if args.joint_patches and (args.unknown!='free' or args.out.resolve()==OUT.resolve()):
        ap.error('joint patches require unknown=free and a separate output directory')
    if args.out.resolve()==LEGACY_OUT.resolve():ap.error('historical occupied outputs are immutable; choose a new --out')
    if args.collision_target=='observed_cells' and args.out.resolve() in {
            (OUT.parent/p).resolve() for p in ['a1_detection_free','a1_detection_occupied_v2','a11_joint_patches','a11_joint_triangles']}:
        ap.error('observed_cells requires a separate output directory')
    names=sorted(p.stem for p in BASE.glob('*_A*.json'))
    if args.cases:
        assert set(args.cases)<=set(names);names=[n for n in names if n in args.cases]
    assert names
    settings=dict(tolerance=1e-11,reference_tolerance=1e-12,max_sweeps=30000,unknown=args.unknown)
    if args.joint_patches:settings['joint_patches']=True
    if args.joint_target=='triangle':settings['joint_target']='triangle'
    if args.collision_target=='observed_cells':settings['collision_target']='observed_cells'
    files=[Path(__file__),Path('benchmarks/a_v0_reuse.py'),Path('benchmarks/a_theory_validation.py'),
           Path('benchmarks/run.py'),Path('benchmarks/a1_gallery.py'),Path('benchmarks/a_scenarios.py'),
           Path('nav_core/safety/scene.py'),Path('nav_core/mapping/occupancy.py'),
           Path('nav_core/mapping/obstacles.py'),MANIFEST]+[Path('../fast-brt/fast_brt')/f for f in
           ['initializer_certificate.py','upper_envelope.py','theory_reference.py','query.py','corner_numba.py','corner.py']]
    if args.joint_patches:files.append(Path('../fast-brt/fast_brt/joint_placement.py'))
    if args.joint_target=='triangle':files.append(Path('../fast-brt/fast_brt/joint_terminal.py'))
    if args.collision_target=='observed_cells':files.append(Path('nav_core/mapping/collision.py'))
    source=dict(date='2026-12-23',code={str(p):sha(p) for p in files},
        assets={r:sha(Path('..')/load_profile(r).base_value) for r in ['burger','qbot_forward']},
        baselines={n:dict(theory=sha(BASE/(n+'.json')),ideal_certificate=sha(OUT.parent/'a1_initializer_certificate'/(n+'.json'))) for n in sorted(p.stem for p in BASE.glob('*_A*.json'))})
    args.out.mkdir(parents=True,exist_ok=True);done={};pending=[]
    for name in names:
        dest=args.out/(name+'.json')
        if dest.exists():
            r=json.loads(dest.read_text());validate_resume(r,source,settings,args.out)
            done[name]=r
        else:pending.append(name)
    with ProcessPoolExecutor(args.workers) as pool:
        futures=[pool.submit(evaluate,(name,settings,source,str(args.out))) for name in pending]
        for future in as_completed(futures):
            r=future.result();done[r['id']]=r
            write_json(args.out/'summary.json',dict(completed=len(done),requested=len(names),
                passed=sum(v['passed'] for v in done.values()),settings=settings,cases=[done[k] for k in sorted(done)]))
    write_json(args.out/'summary.json',dict(completed=len(done),requested=len(names),
        passed=sum(v['passed'] for v in done.values()),settings=settings,cases=[done[k] for k in sorted(done)]))


if __name__=='__main__':main()
