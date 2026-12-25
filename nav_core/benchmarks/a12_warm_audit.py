"""Independent saved-field and lineage audit for A1.2 warm/sparse replay."""
import argparse
import json
from pathlib import Path

import numpy as np

from benchmarks.a12_warm_update import OUT, BASE, MaskGrid, clamp, baseline_fields
from benchmarks.a12_observation import SELECTED, SETTINGS, setup, model_query, checked_query, contract, signature
from benchmarks.a_theory_validation import sha, digest_array, write_json
from benchmarks.a_scenarios import scene, load_profile
from nav_core.mapping import OccupancyGrid
from nav_core.mapping.collision import occupied_cell_level
from nav_core.mapping.reuse import OccupiedLevelCache
from fast_brt.initializer_certificate import UpwardInitializer


def load_checkpoint(prefix, protocol):
    record=json.loads(prefix.with_suffix('.json').read_text())
    assert record['passed'] and record['identity']['protocol']==protocol['signature']
    assert sha(prefix.with_suffix('.npz'))==record['arrays_sha256']
    with np.load(prefix.with_suffix('.npz')) as z:B,W=z['B'],z['W']
    assert digest_array(B)==record['B_sha256'] and digest_array(W)==record['W_sha256']
    return B,W,record


def audit(out):
    protocol=json.loads((out/'protocol.json').read_text())
    assert signature({k:v for k,v in protocol.items() if k!='signature'})==protocol['signature']
    assert all(sha(p)==s for p,s in protocol['source_sha256'].items())
    assert all(sha(p)==s for p,s in protocol['base_source_sha256'].items())
    assert all(sha(p)==s for p,s in protocol['input_sha256'].items())
    assert all(sha(Path('..')/load_profile(r).base_value)==s for r,s in protocol['base_assets'].items())
    result=[]
    for name in SELECTED:
        _,case,profile,_,g,op,meta=setup(name)
        spec=scene(case);grid=OccupancyGrid(*spec['grid'],profile.map.resolution)
        x,y=np.meshgrid(*g.axes()[:2],indexing='ij');xy=np.stack((x,y),-1)*profile.units.length
        mask=np.ones(op.shape,bool);mask[[0,-1]]=False;mask[:,[0,-1]]=False
        old=json.loads((BASE/(name+'_trace.json')).read_text())
        for stage in ['full','sparse']:
            record=json.loads((out/(name+'_'+stage+'.json')).read_text())
            assert record['complete'] and record['all_passed'] and record['protocol_signature']==protocol['signature']
            assert record['grid']==meta and len(record['events'])==len(old['events'])+1
            cache=OccupiedLevelCache();fields={};previous=None;rows=[];cold_cache={}
            with np.load(BASE/(name+'_slices.npz')) as slices:
                for index,row in enumerate(record['events']):
                    deletion=row['synthetic_deletion'];source=old['events'][0] if deletion else old['events'][index]
                    state=old['events'][-1]['state_physical'] if deletion else source['state_physical']
                    sg=MaskGrid(grid,slices['occ_'+str(source['event'])])
                    plane,geom=cache.update(sg,xy,profile.footprint_radius)
                    assert geom==row['geometry'] and np.array_equal(plane,occupied_cell_level(sg,xy,profile.footprint_radius))
                    ell=np.broadcast_to((plane/profile.units.length)[:,:,None,None],op.shape).copy()
                    key=signature(dict(contract=signature(contract(g,op,profile.units.length)),ell=digest_array(ell)))
                    assert key==row['problem_sha256']==source['problem_sha256']
                    (archived,J,low),_=baseline_fields(name,source)
                    initial_check=None
                    if row['action']=='bootstrap_actual_v0':
                        assert previous is None;W=archived
                    elif row['action']=='exact_field_reuse':
                        assert not deletion;W=fields[key]
                    else:
                        assert previous is not None
                        U=clamp(previous,ell);initial_check=UpwardInitializer(U,ell,op).check()
                        B,W,info=load_checkpoint(out/(name+'_'+row['tag']+'_warm_'+stage),protocol)
                        assert info['identity']['initial']==digest_array(U) and info['identity']['ell']==digest_array(ell)
                        assert UpwardInitializer(B,ell,op).check()['certified']
                        assert np.max((low-B)[mask])<=1e-12
                        if stage=='sparse':
                            Bf,Wf,_=load_checkpoint(out/(name+'_'+row['tag']+'_warm_full'),protocol)
                            assert np.array_equal(B,Bf) and np.array_equal(W,Wf)
                    err=float(np.max(abs(W-J)[mask]));res=float(np.max(abs(op.step_numpy(W,ell)-W)[mask]))
                    miss=int(np.sum(mask&(W>=0)&(J<0)));extra=int(np.sum(mask&(W<0)&(J>=0)))
                    query=model_query(profile,np.array(state));q=checked_query(g,W,query);qr=checked_query(g,J,query)
                    assert err<=SETTINGS['max_abs'] and res<=SETTINGS['residual'] and miss==extra==0 and np.all(W<=ell)
                    assert abs(q-qr)<=SETTINGS['max_abs'] and (q<0)==(qr<0)
                    assert q==row['current_query']['value'] and qr==row['current_query']['reference']
                    if stage=='full' and key not in cold_cache:
                        Bc,Wc,cold=load_checkpoint(out/(name+'_'+key[:16]+'_cold'),protocol)
                        assert cold['identity']['initial']==digest_array(ell)
                        assert np.array_equal(Bc,ell) and UpwardInitializer(Bc,ell,op).check()['certified']
                        assert np.max(abs(Wc-J)[mask])<=SETTINGS['max_abs']
                        assert np.array_equal((Wc<0)[mask],(J<0)[mask])
                        assert np.max(abs(op.step_numpy(Wc,ell)-Wc)[mask])<=SETTINGS['residual']
                        cold_cache[key]=True
                    rows.append(dict(tag=row['tag'],action=row['action'],synthetic_deletion=deletion,passed=True,
                                     max_abs=err,residual=res,miss=miss,extra=extra,query_error=abs(q-qr),
                                     initial_certificate=initial_check))
                    previous=W;fields[key]=W
            r=dict(case=name,stage=stage,events=rows,passed=True)
            result.append(r);print(name,stage,'audited',len(rows),'events PASS',flush=True)
    write_json(out/'acceptance.json',dict(all_passed=True,cases=result,protocol_signature=protocol['signature'],
                audit_sha256=sha(__file__),scope='Blocking replay only. Cold/reference not fed to warm arms. Sparse equals full B/W bitwise.'))


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--out',type=Path,default=OUT)
    audit(ap.parse_args().out)
