"""Replay sensing and inspect saved full fields for A1.2 step 1; no PDE solves."""
import argparse
import json
from pathlib import Path
import numpy as np
from benchmarks.a12_observation import (OUT, BASE, SELECTED, SETTINGS, setup, signature, checked_query,
                                       model_query, contract)
from benchmarks.a_scenarios import scene
from benchmarks.a_theory_validation import sha, digest_array, write_json
from nav_core.mapping import OccupancyGrid, OCCUPIED
from nav_core.mapping.collision import occupied_cell_level
from benchmarks.a_scenarios import load_profile


def audit(out):
    protocol=json.loads((out/'protocol.json').read_text())
    source_ok=all(sha(p)==v for p,v in protocol['source_sha256'].items())
    assets_ok=all(sha(Path('..')/load_profile(robot).base_value)==value for robot,value in protocol['assets'].items())
    baselines_ok=all(sha(BASE/(name+'.json'))==value for name,value in protocol['baseline_sha256'].items())
    signed={k:v for k,v in protocol.items() if k!='signature'}
    protocol_ok=signature(signed)==protocol['signature']
    records=[]
    for name in SELECTED:
        path=out/(name+'_trace.json')
        if not path.exists():continue
        record=json.loads(path.read_text())
        if not record['complete']:continue
        _,case,profile,v0,g,op,meta=setup(name)
        assert record['grid']==meta
        spec=scene(case);grid=OccupancyGrid(*spec['grid'],profile.map.resolution)
        xx,yy=np.meshgrid(*g.axes()[:2],indexing='ij');xy=np.stack((xx,yy),-1)*profile.units.length
        angles=np.arange(profile.sensor.n_rays)*profile.sensor.fov/profile.sensor.n_rays
        mask=np.ones(op.shape,bool);mask[[0,-1]]=False;mask[:,[0,-1]]=False
        cached={};events=[];last_key=None;solve_work=[]
        with np.load(out/(name+'_slices.npz')) as slices:
            for row in record['events']:
                state=np.array(row['state_physical'])
                if row['action']=='scan':
                    pose=profile.sensor_pose(state);ranges=spec['w'].raycast(pose[:2],angles+pose[2],profile.sensor.range)
                    grid.integrate_scan(pose,angles,ranges,profile.sensor.range,profile.sensor.range_min)
                plane=occupied_cell_level(grid,xy,profile.footprint_radius)/profile.units.length
                ell=np.broadcast_to(plane[:,:,None,None],op.shape)
                key=signature(dict(contract=signature(contract(g,op,profile.units.length)),ell=digest_array(ell)))
                check=dict(source=source_ok,assets=assets_ok,baselines=baselines_ok,
                           protocol=protocol_ok and record['protocol_signature']==protocol['signature'],
                           map_replay=digest_array(grid.state())==row['map_sha256'],
                           ell_replay=digest_array(ell)==row['ell_sha256'],problem_key=key==row['problem_sha256'],
                           occupancy_slice=np.array_equal(slices['occ_'+str(row['event'])],grid.state()==OCCUPIED),
                           ell_slice=np.array_equal(slices['ell_'+str(row['event'])],plane),
                           reuse_semantics=row['reused']==(key in cached),strict_certificate=row['strict_certificate']['certified'])
                if key not in cached:
                    prefix=out/(name+'_'+key[:16]);info=json.loads(prefix.with_suffix('.json').read_text())
                    check['checkpoint_provenance']=info['protocol_signature']==protocol['signature'] and info['key']==key
                    check['checkpoint_integrity']=sha(prefix.with_suffix('.npz'))==info['arrays_sha256']
                    with np.load(prefix.with_suffix('.npz')) as z:cached[key]=tuple(z[k] for k in ['W','J','lower'])
                    check['stored_solver_checks']=info['info']['passed'] and all(info['info']['checks'].values())
                    solve_work.append(dict(event=row['event'],max_sweeps=info['info']['max_sweeps'],
                                           min_sweeps=info['info']['min']['sweeps'],
                                           min_node_evaluations=info['info']['min']['evaluations']))
                W,J,low=cached[key]
                error=float(np.max(abs(W-J)[mask]));bracket=float(np.max(abs(J-low)[mask]));residual=float(np.max(abs(op.step_numpy(W,ell)-W)[mask]))
                miss=int(np.sum(mask&(W>=0)&(J<0)));extra=int(np.sum(mask&(W<0)&(J>=0)))
                query=model_query(profile,state);wq=checked_query(g,W,query);jq=checked_query(g,J,query)
                check.update(value=error<=SETTINGS['max_abs'],bracket=bracket<=SETTINGS['bracket'],
                             residual=residual<=SETTINGS['residual'],signs=miss==extra==0,terminal_bound=bool(np.all(W<=ell)),
                             query=abs(wq-jq)<=SETTINGS['max_abs'] and (wq<0)==(jq<0),
                             recorded_query=wq==row['current_state_query']['value'] and jq==row['current_state_query']['reference'],
                             query_margin=bool(g.contains(query[:2],2*g.dx[0]-1e-12)[0]))
                if row['action']=='same_snapshot':check['snapshot_identity']=key==last_key and row['reused']
                events.append(dict(event=row['event'],passed=all(check.values()),checks=check,max_abs=error,
                                   bracket=bracket,residual=residual,miss=miss,extra=extra,query_error=abs(wq-jq)))
                last_key=key
        rows=record['events'];solves=[r for r in rows if not r['reused']];reuses=[r for r in rows if r['reused']]
        records.append(dict(id=name,passed=all(e['passed'] for e in events),events=events,
                       scans=sum(r['action']=='scan' for r in rows),solves=len(solves),reuses=len(reuses),
                       max_abs=max(e['max_abs'] for e in events),max_query_error=max(e['query_error'] for e in events),
                       max_reference_bracket=max(e['bracket'] for e in events),max_residual=max(e['residual'] for e in events),
                       method_seconds=[min(r['method_seconds'] for r in solves),max(r['method_seconds'] for r in solves)],
                       max_seconds=[min(r['max_seconds'] for r in solves),max(r['max_seconds'] for r in solves)],
                       min_seconds=[min(r['min_seconds'] for r in solves),max(r['min_seconds'] for r in solves)],
                       complete_update_work=solve_work,
                       reuse_seconds=[min(r['method_seconds'] for r in reuses),max(r['method_seconds'] for r in reuses)],
                       min_physical_clearance=min(r['physical_clearance_m'] for r in rows),
                       removed_cells_after_initial=sum(r['occupied_removed'] for r in rows[1:]),
                       added_cells_after_initial=sum(r['occupied_added'] for r in rows[1:]),
                       faces_unchanged_ell_changed=sum(r['ell_version']!=rows[i-1]['ell_version'] and not r['faces_changed'] for i,r in enumerate(rows) if i),
                       pad_cells_each_side=meta['pad_cells_each_side'],fixed_shape=list(op.shape)))
        print(name,'audited',len(events),'events; PASS',records[-1]['passed'],flush=True)
    result=dict(completed=len(records),requested=len(SELECTED),all_passed=len(records)==len(SELECTED) and all(r['passed'] for r in records),
                cases=records,source_unchanged=source_ok,assets_unchanged=assets_ok,baselines_unchanged=baselines_ok,
                protocol_valid=protocol_ok,audit_sha256=sha(__file__),protocol_sha256=sha(out/'protocol.json'),
                scope='Sensing replay and full saved-array checks. Same finite-domain discrete problem only; no continuous safety or real-time claim.')
    write_json(out/'acceptance.json',result)
    if not result['all_passed']:raise SystemExit('Incomplete or failed audit; see acceptance.json')


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--out',type=Path,default=OUT);audit(ap.parse_args().out)
