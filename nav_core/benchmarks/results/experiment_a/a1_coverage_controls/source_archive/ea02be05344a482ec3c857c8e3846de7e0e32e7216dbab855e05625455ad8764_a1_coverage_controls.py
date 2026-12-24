"""Frozen detected A1: initializer/encoding/boundary controls and safe circles.

Diagnostic only. Original cached-V0 results, production settings and physical
reference acceptance flags are immutable. No single-face field enters navigation.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from numba import set_num_threads

from benchmarks.a_scenarios import load_profile, scene
from benchmarks.a_theory_validation import comparison, digest_array, sha, write_json
from benchmarks import a1_plot_style as style
from fast_brt.corner import WindowGrid, rectangles_plane
from fast_brt.theory_reference import MonotoneReference
from nav_core.sim.world import Box

BASE = Path('benchmarks/results/experiment_a/a1_detection_free')
OUT = Path('benchmarks/results/experiment_a/a1_coverage_controls')


def boundary(field, data):
    field[[0, -1]] = data[[0, -1]]
    field[:, [0, -1]] = data[:, [0, -1]]
    return field


def circle_witnesses(r, z, samples=2048):
    """A positive lower bound certifies an indefinitely repeatable safe circle.

    Signed box distances and their minimum are 1-Lipschitz. Every point on a
    circle lies at arc distance <= radius*pi/N from a sampled point. Subtract
    this bound, in addition to the robot footprint, from the sampled clearance.
    No safety conclusion follows when this restricted control search fails.
    """
    p=load_profile('burger');world=scene(r['case'])['w']
    W,R=z['W_start'],z['physical_start'];mask=(W>=0)&(R<0)&(z['physical_clearance']>=0)
    mask[[0,-1]]=False;mask[:,[0,-1]]=False
    ii,jj=np.where(mask);scale=r['grid']['physical_length_per_model']
    xy=np.column_stack([z['x'][ii],z['y'][jj]])*scale
    theta=float(z['theta'][z['start_indices'][1]])
    best=np.full(len(xy),-np.inf);controls=np.zeros(len(xy));inside=np.zeros(len(xy),bool)
    for omega in p.phys['w_max']*np.r_[-np.linspace(.25,1,16),np.linspace(.25,1,16)]:
        phase=theta+np.sign(omega)*np.arange(samples)*2*np.pi/samples
        radius=p.phys['v']/omega
        offsets=radius*np.column_stack([np.sin(phase)-np.sin(theta),-np.cos(phase)+np.cos(theta)])
        positions=xy[:,None,:]+offsets[None,:,:]
        clearance=world.distance(positions.reshape(-1,2)).reshape(len(xy),samples)-p.footprint_radius
        bound=clearance.min(axis=1)-abs(radius)*np.pi/samples
        center=xy+radius*np.array([-np.sin(theta),np.cos(theta)])
        contained=((center[:,0]-abs(radius)>=z['x'][0]*scale)&(center[:,0]+abs(radius)<=z['x'][-1]*scale)
                   &(center[:,1]-abs(radius)>=z['y'][0]*scale)&(center[:,1]+abs(radius)<=z['y'][-1]*scale))
        better=bound>best;best[better]=bound[better];controls[better]=omega;inside[better]=contained[better]
    rows=[dict(index=[int(i),int(j)],xy_m=point.tolist(),theta_rad=theta,
               omega_rad_s=float(omega),clearance_lower_m=float(b),
               safe_periodic_witness=bool(b>1e-9),circle_inside_pde_domain=bool(within),
               method_value=float(W[i,j]),physical_reference_value=float(R[i,j]))
          for i,j,point,omega,b,within in zip(ii,jj,xy,controls,best,inside)]
    # Independent geometric check: the radii attained by a filled rectangle
    # relative to a circle center form [r_min, r_max]. A positive gap from the
    # circle radius to that interval is its exact distance to the rectangle.
    for q in rows:
        if not q['safe_periodic_witness']:continue
        radius=p.phys['v']/q['omega_rad_s']
        center=np.array(q['xy_m'])+radius*np.array([-np.sin(theta),np.cos(theta)])
        gaps=[]
        for box in world.boxes:
            local=box.to_local(center)[0];half=np.array(box.half)
            r_min=np.linalg.norm(np.maximum(abs(local)-half,0))
            r_max=np.linalg.norm(abs(local)+half)
            gaps.append(max(r_min-abs(radius),abs(radius)-r_max,0.))
        exact=float(min(gaps)-p.footprint_radius)
        assert exact>0 and exact>=q['clearance_lower_m']-1e-12
        q['independent_circle_to_boxes_clearance_m']=exact
    return dict(samples_per_circle=samples,controls_tested=32,scope='Burger constant speed; full physical scene including room walls; no disturbances; repeatable closed circle',
                clearance_bound='min sampled physical distance - robot radius - abs(v/omega)*pi/N',
                physical_free_miss=len(rows),safe_witnesses=sum(q['safe_periodic_witness'] for q in rows),
                safe_witnesses_inside_pde_domain=sum(q['safe_periodic_witness'] and q['circle_inside_pde_domain'] for q in rows),states=rows)


def solve_pair(op, ell, tol, budget):
    upper,hi=op.solve(ell,ell,mode='full_f',tol=tol,budget=budget)
    lower=boundary(np.full(ell.shape,float(ell.min())),ell)
    lower,lo=op.solve(lower,ell,mode='full_f',tol=tol,budget=budget)
    width=float(np.max(abs(upper-lower)))
    report=dict(upper=hi,lower=lo,bracket_width=width,
                passed=bool(hi['converged'] and lo['converged'] and width<1e-8))
    if not report['passed']:raise RuntimeError(('reference not converged',report))
    return upper,report


def run(name,out,tol=1e-12,budget=30000):
    set_num_threads(1)
    path=BASE/(name+'.json');r=json.loads(path.read_text())
    assert r['robot']=='burger' and r['physical_reference']['passed']
    with np.load(path.with_suffix('.npz')) as a:z={k:a[k] for k in a.files}
    p=load_profile('burger');meta=r['grid'];scale=meta['physical_length_per_model']
    g=WindowGrid(tuple(np.asarray(r['case']['focus'])/scale),meta['half'],meta['shape'][0],meta['shape'][-1],meta['lo'][-1])
    np.testing.assert_array_equal(g.axes()[0],z['x']);np.testing.assert_array_equal(g.axes()[1],z['y'])
    op=MonotoneReference(tuple(meta['shape']),g.dx[0],g.dx[1],z['theta'],z['speeds'],w_max=p.phys['w_max']*p.units.time,cfl=meta['cfl'])
    assert op.dt==meta['dt']
    frames=[(np.array(b['center']),b['half_length'],b['half_width'],b['beta']) for b in r['rectangles']]
    planes=[rectangles_plane(g,[f],20.) for f in frames]
    joint=np.minimum.reduce(planes)
    np.testing.assert_array_equal(joint,z['ell_start'])
    lift=lambda a:np.broadcast_to(a[:,:,None,None],op.shape).copy()
    ell=lift(joint);interior=np.ones(op.shape,bool);interior[[0,-1]]=False;interior[:,[0,-1]]=False
    kv,kt=z['start_indices'];sl=lambda a:a[:,:,kv,kt]
    free=interior[:,:,0,0]&(z['physical_clearance']>=0)
    counts=lambda a,b:dict(miss=int(np.sum(free&(a>=0)&(b<0))),extra=int(np.sum(free&(a<0)&(b>=0))))
    result=dict(id=name,settings=dict(tolerance=tol,budget=budget,alpha=20.),
        sources={str(f):sha(f) for f in [path,path.with_suffix('.npz'),Path(__file__),Path('../fast-brt/fast_brt/theory_reference.py'),Path('../fast-brt/fast_brt/corner.py'),Path('nav_core/sim/world.py'),Path('../robots/burger.yaml')]},
        scope='Diagnostic initializer replacement and terminal/boundary controls; current detection and geometry frozen. No changes to original method or acceptance flags.',
        circles=circle_witnesses(r,z),stages={})
    out.mkdir(parents=True,exist_ok=True)
    write_json(out/(name+'_checkpoint.json'),result)
    print(name,'safe circles',result['circles']['safe_witnesses'],'/',result['circles']['physical_free_miss'],flush=True)
    fields={k:z[k] for k in ['x','y','theta','physical_clearance','physical_start','W_start','U_start']}

    J,stats=solve_pair(op,ell,tol,budget)
    np.testing.assert_allclose(sl(J),z['J_start'],atol=1e-9,rtol=0)
    result['stages']['matched_reference']=dict(solver=stats,terminal_sha256=digest_array(ell))
    # Reproduce the original T1 construction: same-operator single-face
    # terminal-start fields at the archived export horizon. They need not be
    # stationary to satisfy J_joint <= min(V_i) <= ell_joint.
    theory_path=Path('benchmarks/results/experiment_a/theory_validation')/(name+'.json')
    theory=json.loads(theory_path.read_text());single_steps=theory['initializer']['single_steps_budget']
    result['sources'][str(theory_path)]=sha(theory_path)
    U=np.full(op.shape,np.inf);singles=[]
    for i,plane in enumerate(planes):
        term=boundary(lift(plane),ell)
        V,s=op.solve(term,term,mode='full_f',tol=0.,budget=single_steps)
        singles.append(s);np.minimum(U,V,out=U)
        print(name,'single rectangle',i+1,'/',len(planes),'sweeps',s['sweeps'],flush=True)
    W,s=op.solve(U,ell,mode='full_g',tol=tol,budget=budget)
    result['stages']['direct_single_union']=dict(single_solvers=singles,
        single_field_scope='Original T1 finite-horizon terminal-start construction, not analytic or stationary single-face BRTs',
        single_steps=single_steps,single_horizon_model_s=single_steps*op.dt,
        initializer_vs_matched_reference=comparison(U,J,interior),
        updated_vs_matched_reference=comparison(W,J,interior),update=s,
        physical_free_slice_before=counts(sl(U),z['physical_start']),
        physical_free_slice_after=counts(sl(W),z['physical_start']),
        cached_vs_direct_updated_slice_max=float(abs(sl(W)-z['W_start']).max()))
    fields.update(direct_union=sl(U),direct_updated=sl(W))
    write_json(out/(name+'_checkpoint.json'),result)
    print(name,'direct update',result['stages']['direct_single_union']['physical_free_slice_after'],flush=True)

    # Same rectangles; change only terminal encoding. Physical geometry uses
    # its archived signed-distance terminal. Common-boundary controls below
    # then isolate the effect of the outer prescribed values.
    X,Y=np.meshgrid(z['x'],z['y'],indexing='ij');xy=np.column_stack([X.ravel(),Y.ravel()])
    sdf_plane=np.minimum.reduce([Box(tuple(c),(hl,hw),beta).distance(xy).reshape(X.shape) for c,hl,hw,beta in frames])
    assert np.array_equal(joint<0,sdf_plane<0)
    physical=lift(z['physical_clearance']);sdf=lift(sdf_plane)
    common=np.minimum(ell,physical)  # Used ONLY on the outer XY boundary.
    specs=[('rectangle_sdf_native',sdf),('physical_native',physical),
           ('rectangle_linear_common',boundary(ell.copy(),common)),
           ('rectangle_sdf_common',boundary(sdf.copy(),common)),
           ('physical_common',boundary(physical.copy(),common))]
    solved={}
    for label,term in specs:
        V,st=solve_pair(op,term,tol,budget);solved[label]=V;fields[label]=sl(V)
        result['stages'][label]=dict(solver=st,terminal_sha256=digest_array(term),
            physical_free_slice_vs_original_physical=counts(sl(V),z['physical_start']),
            vs_cached_method_slice=counts(z['W_start'],sl(V)),
            max_difference_from_cached_method=float(abs(sl(V)-z['W_start']).max()))
        write_json(out/(name+'_checkpoint.json'),result)
        print(name,label,result['stages'][label]['physical_free_slice_vs_original_physical'],flush=True)
    np.testing.assert_allclose(sl(solved['physical_native']),z['physical_start'],atol=1e-9,rtol=0)
    result['controlled_comparisons']={
        'linear_vs_sdf_common':counts(fields['rectangle_linear_common'],fields['rectangle_sdf_common']),
        'rectangle_vs_physical_sdf_common':counts(fields['rectangle_sdf_common'],fields['physical_common']),
        'linear_native_vs_common':counts(z['W_start'],fields['rectangle_linear_common']),
        'physical_native_vs_common':counts(fields['physical_native'],fields['physical_common'])}
    np.savez_compressed(out/(name+'.npz'),**fields)
    write_json(out/(name+'.json'),result)
    print('DONE',name,result['controlled_comparisons'],flush=True)
    return result


def plot(out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Circle
    from matplotlib.lines import Line2D
    from benchmarks.a1_gallery import vertices
    rows=[json.loads(f.read_text()) for f in sorted(out.glob('burger_A??.json'))]
    fig,axs=plt.subplots(len(rows),3,figsize=(15,5.8*len(rows)),squeeze=False)
    for row,r in enumerate(rows):
        old=json.loads((BASE/(r['id']+'.json')).read_text());scale=old['grid']['physical_length_per_model']
        with np.load(out/(r['id']+'.npz')) as a:z={k:a[k] for k in a.files}
        xs,ys=z['x']*scale,z['y']*scale
        safe=[v for v in r['circles']['states'] if v['safe_periodic_witness'] and v['circle_inside_pde_domain']]
        w=max(safe,key=lambda q:q['clearance_lower_m'])
        for col,ax in enumerate(axs[row]):
            for b in old['case']['boxes']:ax.add_patch(Polygon(vertices(b['center'],*b['half'],b['yaw']),color=style.PHYSICAL))
            if col<2:
                fields=[(z['W_start'],style.METHOD,'-'),(z['direct_updated' if col==0 else 'rectangle_sdf_native'],'#b58628',':'),(z['physical_start'],style.REFERENCE,'--')]
                for v,color,ls in fields:ax.contour(xs,ys,v.T,levels=[0],colors=[color],linestyles=ls,linewidths=1.8)
                ax.set_title(('Cached vs single-face initializer' if col==0 else 'Same rectangles, changed encoding')+'\n'+r['id'],fontsize=11)
            else:
                ax.contour(xs,ys,z['physical_start'].T,levels=[0],colors=[style.REFERENCE],linestyles='--')
                omega=w['omega_rad_s'];theta=w['theta_rad'];radius=.1/omega
                phase=theta+np.sign(omega)*np.linspace(0,2*np.pi,512)
                path=np.array(w['xy_m'])+radius*np.column_stack([np.sin(phase)-np.sin(theta),-np.cos(phase)+np.cos(theta)])
                ax.plot(*path.T,color='#12846a',lw=2);ax.plot(*w['xy_m'],'o',color=style.ROBOT)
                ax.add_patch(Circle(w['xy_m'],old['snapshot']['footprint_radius_m'],fill=False,color=style.ROBOT,lw=1))
                ax.set_title(f'Safe forever under constant turn\nclearance lower bound {1000*w["clearance_lower_m"]:.2f} mm',fontsize=11)
            ax.set(aspect='equal',xlabel='world x (m)',ylabel='world y (m)')
            focus=np.array(old['case']['focus']);half=2*old['grid']['roi_half_model']*scale
            lo,hi=focus-half,focus+half
            if col==2:
                rho=old['snapshot']['footprint_radius_m']
                lo=np.minimum(lo,np.minimum(path.min(0)-.025,np.array(w['xy_m'])-rho-.01))
                hi=np.maximum(hi,np.maximum(path.max(0)+.025,np.array(w['xy_m'])+rho+.01))
            ax.set(xlim=(lo[0],hi[0]),ylim=(lo[1],hi[1]))
    fig.legend(handles=[Line2D([],[],color=style.METHOD,label='Current cached max/min result'),Line2D([],[],color='#b58628',ls=':',label='Controlled alternative named above'),
        Line2D([],[],color=style.REFERENCE,ls='--',label='Physical numerical reference'),Line2D([],[],color='#12846a',label='Safe periodic center trajectory')],
        loc='lower center',ncol=2,frameon=False)
    fig.suptitle('A01/A09: initializer control, encoding sensitivity and physical-reference counterexamples',fontsize=14)
    fig.subplots_adjust(left=.055,right=.985,bottom=.12,top=.88,hspace=.38,wspace=.3)
    fig.savefig(out/'controls.png',dpi=170);plt.close(fig)


def refinement(name,out):
    """Nested grids: evaluate identical proven-safe states, no interpolation."""
    set_num_threads(1)
    baseline_path=out/(name+'.json');baseline=json.loads(baseline_path.read_text())
    saved_path=BASE/(name+'.json');r=json.loads(saved_path.read_text());meta=r['grid']
    with np.load(saved_path.with_suffix('.npz')) as a:z={k:a[k] for k in a.files}
    scale=meta['physical_length_per_model'];p=load_profile('burger');world=scene(r['case'])['w']
    witnesses=[q for q in baseline['circles']['states'] if q['safe_periodic_witness'] and q['circle_inside_pde_domain']]
    ii,jj=np.array([q['index'] for q in witnesses]).T;kt=int(z['start_indices'][1])
    result=dict(id=name,source={str(f):sha(f) for f in [baseline_path,saved_path,Path(__file__),Path('../fast-brt/fast_brt/theory_reference.py')]},
        scope='Fixed physical geometry, domain, terminal function and boundary function; nested XY/theta refinement. Only the upper terminal-start iterate is solved; no new accuracy certificate.',
        witness_indices=[q['index'] for q in witnesses],clearance_lower_m=[q['clearance_lower_m'] for q in witnesses],levels=[])
    for xy_factor,theta_factor in [(1,1),(1,2),(2,1),(2,2)]:
        g=WindowGrid(tuple(np.array(r['case']['focus'])/scale),meta['half'],(meta['shape'][0]-1)*xy_factor+1,meta['shape'][-1]*theta_factor,meta['lo'][-1])
        np.testing.assert_allclose(g.axes()[0][::xy_factor],z['x'],atol=1e-14,rtol=0)
        np.testing.assert_allclose(g.axes()[-1][::theta_factor],z['theta'],atol=1e-14,rtol=0)
        shape=(*g.shape[:2],1,g.shape[-1]);X,Y=np.meshgrid(*g.axes()[:2],indexing='ij')
        plane=((world.distance(np.column_stack([X.ravel(),Y.ravel()])*scale)-p.footprint_radius)/scale).reshape(X.shape)
        ell=np.broadcast_to(plane[:,:,None,None],shape).copy()
        if (xy_factor,theta_factor)==(1,1):
            values=z['physical_start'][ii,jj];stats=r['physical_reference']['upper']
        else:
            op=MonotoneReference(shape,g.dx[0],g.dx[1],g.axes()[-1],z['speeds'],w_max=p.phys['w_max']*p.units.time,cfl=meta['cfl'])
            V,stats=op.solve(ell,ell,mode='full_f',tol=1e-12,budget=30000)
            values=V[ii*xy_factor,jj*xy_factor,0,kt*theta_factor]
        result['levels'].append(dict(xy_factor=xy_factor,theta_factor=theta_factor,shape=list(shape),
            spacing_m=g.dx[0]*scale,theta_spacing_deg=360/shape[-1],solver=stats,
            false_unsafe_at_proven_safe_states=int(np.sum(values<0)),values=values.tolist()))
        write_json(out/(name+'_refinement.json'),result)
        print(name,'REFINE',xy_factor,theta_factor,'false unsafe',int(np.sum(values<0)),'/',len(values),'converged',stats['converged'],flush=True)
    return result


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--cases',nargs='+',default=['burger_A01','burger_A09']);ap.add_argument('--out',type=Path,default=OUT)
    ap.add_argument('--refine-only',action='store_true',help='Nested-grid physical reference controls at saved safe witnesses')
    args=ap.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    archive=args.out/'source_archive';archive.mkdir(exist_ok=True)
    script=Path(__file__);(archive/(sha(script)+'_'+script.name)).write_bytes(script.read_bytes())
    for name in args.cases:
        if args.refine_only:refinement(name,args.out)
        else:run(name,args.out)
    if not args.refine_only:plot(args.out)


if __name__=='__main__':main()
