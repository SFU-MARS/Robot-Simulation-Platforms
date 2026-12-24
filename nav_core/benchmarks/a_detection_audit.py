"""Verify frozen geometry parity and an independent numpy V0 query slice."""
import argparse
from copy import deepcopy
import json
from pathlib import Path
from functools import lru_cache
import numpy as np
from benchmarks.a_detection_certificate import OUT, BASE
from benchmarks.a_scenarios import load, load_profile
from benchmarks.a1_gallery import detected
from benchmarks.run import worker_inputs, options
from benchmarks.a_v0_reuse import problem
from benchmarks.a_theory_validation import write_json, digest_array, sha
from nav_core.safety import make_filter


@lru_cache(maxsize=None)
def cached_sha(path):
    return sha(Path(path))


def verify_sources(result,folder):
    archive_path=folder/'source_archive.json'
    archive=json.loads(archive_path.read_text()) if archive_path.exists() else {}
    current_match=True
    for key,value in result['source']['code'].items():
        if cached_sha(key)!=value:
            current_match=False
            assert key in archive and archive[key]['sha256']==value,key
            assert cached_sha(str(folder/archive[key]['path']))==value,key
    for robot,value in result['source']['assets'].items():
        assert cached_sha(str(Path('..')/load_profile(robot).base_value))==value,robot
    for name,hashes in result['source']['baselines'].items():
        assert cached_sha(str(BASE/(name+'.json')))==hashes['theory'],name
        assert cached_sha(str(BASE.parent/'a1_initializer_certificate'/(name+'.json')))==hashes['ideal_certificate'],name
    return current_match


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument("--allow-partial",action="store_true");parser.add_argument("--out",type=Path,default=OUT);args=parser.parse_args();folder=args.out
    data=load();records=[];current_match=True
    for path in sorted(folder.glob('*_A??.json')):
        result=json.loads(path.read_text());name=result['id']
        current_match=verify_sources(result,folder) and current_match
        case=next(c for c in data['cases'] if c['id']==name)
        p,_,v=worker_inputs(case['robot'],load_profile(case['robot']).sensor.range)
        cfg=deepcopy(data['study']);cfg['safety']['unknown']=result['snapshot']['unknown']
        det=detected(case,cfg,p,v)
        snap=result['snapshot'];old=json.loads((Path('outputs/experiment_a1_overlay')/(name+'.json')).read_text())
        np.testing.assert_array_equal([[f['a'],f['b']] for f in snap['detected_faces']],old['detected_faces'])
        rects=[[*(np.array(r['center'])*p.units.length),r['half_length']*p.units.length,r['half_width']*p.units.length,r['beta']] for r in result['rectangles'][:snap['obstacle_faces']]]
        np.testing.assert_array_equal(rects,old['rectangle_approximation'])
        np.testing.assert_array_equal(snap['frontiers'],old['frontiers'])
        assert digest_array(det['grid'].state())==snap['map_state_sha256']
        with np.load(folder/(name+'_scan.npz')) as a:
            np.testing.assert_array_equal(a['hits'],det['grid'].hits)
            np.testing.assert_array_equal(a['passes'],det['grid'].passes)
        kind,kw=options(cfg,p.name,'M4');gate=make_filter(p,kind,v,**kw)
        model=gate.scene(np.array(case['start']),det['grid'])
        archived=json.loads((BASE/(name+'.json')).read_text());g,_,_,_=problem(archived,v)
        with np.load(path.with_suffix('.npz')) as a:
            kv,kt=a['start_indices'];x,y=np.meshgrid(a['x'],a['y'],indexing='ij')
            q=np.column_stack([x.ravel(),y.ravel()])
            if p.model.n_state==4:q=np.column_stack([q,np.full(x.size,a['speeds'][kv])])
            q=np.column_stack([q,np.full(x.size,a['theta'][kt])])
            raw=v.value(q,model.faces).reshape(x.shape)
            U=np.minimum(raw,a['ell_start']);U[[0,-1]]=a['ell_start'][[0,-1]];U[:,[0,-1]]=a['ell_start'][:,[0,-1]]
            err=float(np.max(abs(U-a['U_start'])))
            np.testing.assert_allclose(U,a['U_start'],rtol=0,atol=1e-10)
        gate.close()
        records.append(dict(id=name,geometry_equals_historical_gallery=True,scan_replay_exact=True,numpy_query_slice_error=err))
        print(name,err,flush=True)
    if not args.allow_partial:assert len(records)==32,'all 32 cases required for final audit'
    assert records,'no completed cases to audit'
    target='geometry_parity.json' if len(records)==32 else 'geometry_parity_partial.json'
    write_json(folder/target,dict(cases=records,all_source_hashes_match=current_match,source_archive_verified=not current_match,
        maximum_numpy_query_error=max(r['numpy_query_slice_error'] for r in records)))

if __name__=='__main__':main()
