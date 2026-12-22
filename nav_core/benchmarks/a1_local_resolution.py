"""QBot A04 pilot: halve local XY spacing while preserving the physical frozen halo."""
import json
from pathlib import Path
from dataclasses import asdict
import time
import numpy as np
from numba import set_num_threads
from benchmarks.a1_gallery import detected
from benchmarks.a_scenarios import load,load_profile
from benchmarks.run import options,worker_inputs
from fast_brt import corner
from nav_core.safety import make_filter,Scene

def main():
    set_num_threads(1);cid='qbot_forward_A04';out=Path('outputs/experiment_a1_sensitivity')
    with np.load(out/(cid+'.npz')) as a:
        fields={k:a[k].copy() for k in a.files if k!='metadata'};meta=json.loads(str(a['metadata']))
    cfg=load()['study'];case=meta['case'];p,_,v=worker_inputs(case['robot'],load_profile(case['robot']).sensor.range)
    det=detected(case,cfg,p,v);kind,kw=options(cfg,p.name,'M4');gate=make_filter(p,kind,v,**kw);model=gate.scene(np.array(case['start']),det['grid'])
    xx,yy=np.meshgrid(fields['xs'],fields['ys']);states=np.column_stack([xx.ravel()/p.units.length,yy.ravel()/p.units.length,np.full(xx.size,case['start'][2]),np.full(xx.size,p.units.speed_to_model(case['start'][3]))]);q=model._v0_states(states)
    field=fields['before'].copy();records=[]
    for w in meta['windows']:
        par=v.dynamics_params;g=corner.WindowGrid4D.around(np.array(w['center_m'])/p.units.length,w['half_m']/p.units.length,.025,30,11,par['vMin'],par['vMax'])
        old=corner.WindowGrid4D.around(g.center,g.half,.05,30,11,par['vMin'],par['vMax']);dt=corner.cfl_dt_4d(g,par['aMax'],par['wMax']);old_dt=corner.cfl_dt_4d(old,par['aMax'],par['wMax'])
        pairs=[(np.array(row[:2])/p.units.length,int(row[2]),int(row[3])) for row in w['pairs']]
        spec=corner.WindowSpec(g,tuple(w['faces']),pairs);edge=corner.window_defaults(v)['edge'];halo=int(np.floor(edge/.025+1e-9))-4
        begun=time.perf_counter();win=corner.solve_window(v,model.faces,spec,tol=1e-4*dt/old_dt,max_sweeps=8000,reach=v.reach,warm_start='cold',halo_cells=halo)
        field=np.minimum(field,Scene._extended_margin(win,q,np.sqrt(v.alpha)).reshape(xx.shape))
        records.append(dict(grid=list(g.shape),dx_m=.025*p.units.length,tol=1e-4*dt/old_dt,frozen_layers=4,stats=asdict(win.stats),wall_s=time.perf_counter()-begun))
    mask=fields['physical_free']&fields['approach_side'];counts={r:int((mask&(field>=0)&(fields[r]<0)).sum()) for r in ['reference','fitted_reference','physical_fine','fitted_fine']}
    result=dict(case=cid,local_resolution=records,miss_counts=counts,scope='Local XY refinement only; same heading/speed grid and physical halo width. tol scales with dt; no full residual completion.')
    np.savez_compressed(out/(cid+'_local_fine.npz'),field=field,metadata=json.dumps(result));Path('benchmarks/results/experiment_a/a1_local_resolution.json').write_text(json.dumps(result,indent=2)+'\n');gate.close();print(json.dumps(result,indent=2),flush=True)
if __name__=='__main__':main()
