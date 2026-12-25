"""A1.1 triangle terminal ablation: one geometry rule, actual cached V0.

Geometry diagnostics cover all 32 frozen scans. PDE selection is fixed in the
protocol before solves: full-obstacle range gate and a constructed inward joint.
Physical geometry and independent witnesses are evaluators only.
"""
import argparse
import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from benchmarks.a1_boundary_coverage import BASE, boundary_samples, rectangle_world, rounded_boundary
from benchmarks.a_joint_placement import evaluate_geometry, rect_world
from benchmarks.a_scenarios import load_profile, scene
from benchmarks.a_theory_validation import sha, write_json, digest_array
from benchmarks.run import worker_inputs
from fast_brt.corner import rectangles_plane
from fast_brt.joint_terminal import triangle_level, joint_terminal_plane

OUT=BASE.parent/'a11_joint_triangles'
RECT=BASE.parent/'a11_joint_patches'


def tight_level(points, base_world, patches, scale):
    result=base_world.distance(points)
    for patch in patches:
        result=np.minimum(result,triangle_level(points,np.array(patch['triangle'])*scale))
    return result


def geometry(out):
    audit_path=BASE.parent/'a1_boundary_coverage/summary.json'
    audit=json.loads(audit_path.read_text())['cases']
    assets={r:worker_inputs(r,load_profile(r).sensor.range)[2] for r in ['burger','qbot_forward']}
    report=dict(scope='32 frozen scans; geometry diagnostics, not physical BRT acceptance. Physical boundary samples may be unobserved.',
        source_sha256={str(p):sha(p) for p in [Path(__file__),Path('../fast-brt/fast_brt/joint_terminal.py'),
            Path('../fast-brt/fast_brt/joint_placement.py'),Path('benchmarks/a_joint_placement.py')]},
        component_audit_sha256=sha(audit_path),cases={})
    records={};placements={}
    for path in sorted(BASE.glob('*_A??.json')):
        r=json.loads(path.read_text());name=r['id'];profile=load_profile(r['robot']);scale=profile.units.length
        base=rectangle_world(r);v0=assets[r['robot']]
        old,placed=evaluate_geometry(r,v0,audit[name]['detector_trace']['face_component_ids'])
        rectangle=rect_world(placed.faces,scale)
        with np.load(BASE/(name+'.npz')) as z:x,y=z['x'].copy(),z['y'].copy()
        grid=SimpleNamespace(axes=lambda:(x,y))
        ell_base=rectangles_plane(grid,placed.faces.rectangles()[:placed.base_count],v0.alpha)
        ell_rect=rectangles_plane(grid,placed.faces.rectangles(),v0.alpha)
        ell_tri=joint_terminal_plane(grid,placed.faces,placed.patches,v0.alpha)
        assert np.all(ell_rect<=ell_tri) and np.all(ell_tri<=ell_base)
        xx,yy=np.meshgrid(x*scale,y*scale,indexing='ij');xy=np.column_stack((xx.ravel(),yy.ravel()))
        d0=base.distance(xy);dr=rectangle.distance(xy);dt=tight_level(xy,base,placed.patches,scale)
        free=scene(r['case'])['w'].distance(xy)>profile.footprint_radius
        boundary=boundary_samples(r);b0=base.distance(boundary);br=rectangle.distance(boundary)
        bt=tight_level(boundary,base,placed.patches,scale)
        focus=np.array(r['case']['focus'])[None,:]
        row=dict(id=name,robot=r['robot'],patch_count=len(placed.patches),
            range_pass=audit[name]['sensing_scope']['full_physical_obstacle_in_range'],
            base_terminal_sha256=digest_array(ell_base),rectangle_terminal_sha256=digest_array(ell_rect),
            triangle_terminal_sha256=digest_array(ell_tri),terminal_ordering=True,
            unchanged_without_patch=not placed.patches and np.array_equal(ell_base,ell_tri),
            added_target_nodes_rectangle=int(np.sum((d0>0)&(dr<=0))),
            added_target_nodes_triangle=int(np.sum((d0>0)&(dt<=0))),
            added_physical_free_nodes_rectangle=int(np.sum((d0>0)&(dr<=0)&free)),
            added_physical_free_nodes_triangle=int(np.sum((d0>0)&(dt<=0)&free)),
            boundary_samples=len(boundary),uncovered_boundary_base=int(np.sum(b0>1e-9)),
            uncovered_boundary_rectangle=int(np.sum(br>1e-9)),uncovered_boundary_triangle=int(np.sum(bt>1e-9)),
            boundary_coverage_lost_vs_rectangle=int(np.sum((br<=1e-9)&(bt>1e-9))),
            focus_covered_by_base=bool(base.distance(focus)[0]<=1e-9),
            focus_covered_by_triangle=bool(tight_level(focus,base,placed.patches,scale)[0]<=1e-9),
            patches=placed.patches,snapshot_sha256=sha(path))
        if 'straight_passage' in old:
            start,goal=np.array(r['case']['start'][:2]),np.array(r['case']['goal'])
            count=old['straight_passage']['samples'];line=np.linspace(start,goal,count)
            margin=np.linalg.norm(goal-start)/(count-1)/2
            row['straight_passage']=dict(old['straight_passage'],triangle_clearance_lower_m=float(tight_level(line,base,placed.patches,scale).min()-margin))
        report['cases'][name]=row;records[name]=r;placements[name]=placed
        print(name,'patches',row['patch_count'],'target nodes',row['added_target_nodes_rectangle'],'->',row['added_target_nodes_triangle'],
              'boundary coverage lost',row['boundary_coverage_lost_vs_rectangle'],flush=True)
    report['eligible_pde_cases']=[n for n,r in report['cases'].items() if r['range_pass'] and r['patch_count']]
    protocol=json.loads((out/'protocol.json').read_text())
    assert report['eligible_pde_cases']==protocol['selected']
    write_json(out/'geometry_summary.json',report)
    plot_geometry(records,placements,out)


def plot_geometry(records,placements,out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon,Patch
    from matplotlib.lines import Line2D
    from benchmarks.a1_gallery import vertices
    from benchmarks import a1_plot_style as s
    fig,axs=plt.subplots(2,3,figsize=(16,10))
    for row,name in enumerate(['burger_A09','qbot_forward_A04']):
        r=records[name];p=load_profile(r['robot']);scale=p.units.length;placed=placements[name]
        center=np.array(r['case']['focus']);half=.24 if r['robot']=='burger' else .52
        xs=np.linspace(center[0]-half,center[0]+half,401);ys=np.linspace(center[1]-half,center[1]+half,401)
        xx,yy=np.meshgrid(xs,ys);world=scene(r['case'])['w'];physical=(world.distance(np.column_stack((xx.ravel(),yy.ravel())))-p.footprint_radius).reshape(xx.shape)
        for col,ax in enumerate(axs[row]):
            ax.contourf(xx,yy,physical,[-10,0],colors=['#e1eff7']);ax.contour(xx,yy,physical,[0],colors=[s.CSPACE],linewidths=1.5)
            for box in world.boxes:ax.add_patch(Polygon(vertices(box.center,*box.half,box.yaw),color=s.PHYSICAL))
            for k,(c,hl,hw,beta) in enumerate(placed.faces.rectangles()):
                extra=k>=placed.base_count
                if extra and col!=1:continue
                color=s.METHOD if extra else s.DETECTED
                ax.add_patch(Polygon(vertices(c*scale,hl*scale,hw*scale,beta),facecolor=color,edgecolor=color,alpha=.25 if extra else .17))
            if col==2:
                for patch in placed.patches:
                    tri=np.array(patch['triangle'])*scale
                    ax.add_patch(Polygon(tri,facecolor=s.METHOD,edgecolor=s.METHOD,alpha=.35))
                    for label,point in zip(['P','A','B'],tri):ax.annotate(label,point,xytext=(4,5),textcoords='offset points',color=s.METHOD,fontsize=10)
            for f in r['snapshot']['detected_faces']:ax.plot(*np.array([f['a'],f['b']]).T,color=s.DETECTED,lw=1.7)
            ax.plot(*center,'x',color=s.ROBOT,ms=8,mew=1.7)
            title=name.replace('burger_','Burger ').replace('qbot_forward_','forward-only QBot ')
            ax.set_title(title+'\n'+['Base rectangles','Added rectangle target','Added triangle target'][col],fontsize=11)
            ax.set(xlim=(xs[0],xs[-1]),ylim=(ys[0],ys[-1]),aspect='equal',xlabel='world x (m)',ylabel='world y (m)')
    fig.suptitle('A1.1: same joint rule, tighter terminal geometry; cached V0 remains the initializer',fontsize=14)
    fig.legend(handles=[Patch(facecolor=s.PHYSICAL,label='Physical obstacle'),Patch(facecolor='#e1eff7',edgecolor=s.CSPACE,label='Physical C-space geometry'),
        Line2D([],[],color=s.DETECTED,label='Detected C-space faces'),Patch(facecolor=s.DETECTED,alpha=.2,label='Base rectangles'),
        Patch(facecolor=s.METHOD,alpha=.3,label='Added target geometry (not BRT)'),Line2D([],[],marker='x',color=s.ROBOT,ls='',label='Physical C-space corner')],
        loc='lower center',bbox_to_anchor=(.5,.01),ncol=3,fontsize=9,frameon=False)
    fig.tight_layout(rect=(0,.09,1,.95));fig.savefig(out/'geometry_three_way.png',dpi=170);plt.close(fig)


def analyze(out):
    protocol=json.loads((out/'protocol.json').read_text());report=dict(scope='Archived independent physical-state certificates, finite candidate samples only. No new physical-reference PDE.',cases={},
        source_sha256={str(Path(__file__)):sha(Path(__file__))},requested=len(protocol['selected']))
    for name in protocol['selected']:
        path=out/(name+'.json')
        if not path.exists():continue
        r=json.loads(path.read_text())
        if 'comparisons' not in r:
            report['cases'][name]=dict(passed=False,reason=r.get('reason'));continue
        old=json.loads((BASE/(name+'.json')).read_text())
        audit_path=BASE.parent/'a1_gap_certificates'/(name+'.json');audit=json.loads(audit_path.read_text())
        with np.load(out/(name+'.npz')) as z:tri={k:z[k].copy() for k in z.files}
        with np.load(BASE/(name+'.npz')) as z:base={k:z[k].copy() for k in ['x','y','theta','speeds','start_indices','W_start']}
        for k in ['x','y','theta','speeds','start_indices']:np.testing.assert_array_equal(tri[k],base[k])
        rect=None;rect_record=None
        if (RECT/(name+'.json')).exists():
            rect_record=json.loads((RECT/(name+'.json')).read_text())
            with np.load(RECT/(name+'.npz')) as z:rect=z['W_start'].copy()
            assert r['initializer']['raw_sha256']==rect_record['initializer']['raw_sha256']
        states=[]
        for state in audit.get('states',[]):
            idx=tuple(state['index']);np.testing.assert_allclose(base['W_start'][idx],state['method_value'],rtol=0,atol=1e-12)
            item={k:state[k] for k in ['index','xy_m','label','observed_center','corner_roi']}
            item.update(base=float(base['W_start'][idx]),triangle=float(tri['W_start'][idx]))
            if rect is not None:item['rectangle']=float(rect[idx])
            states.append(item)
        groups={}
        for key,subset in [('all_archived_candidates',states),('observed_corner',[s for s in states if s['observed_center'] and s['corner_roi']])]:
            groups[key]={label:dict(total=sum(s['label']==label for s in subset),
                triangle_negative=sum(s['label']==label and s['triangle']<0 for s in subset),
                rectangle_negative=sum(s['label']==label and s.get('rectangle',float('nan'))<0 for s in subset) if rect is not None else None)
                for label in ['unavoidable_collision','safe_witness','unresolved']}
        interior=np.s_[1:-1,1:-1]
        row=dict(passed=r['passed'],certificate=r['projection']['certified'],max_sweeps=r['projection']['trace'][-1]['sweeps'],
            min_update=r['joint_update'],reference_bracket=r['reference']['bracket_width'],
            matched_comparison=r['comparisons']['updated']['interior'],seconds=r['seconds'],groups=groups,states=states,
            triangle_minus_base_max=float((tri['W_start']-base['W_start'])[interior].max()),
            inputs_sha256={str(p):sha(p) for p in [path,out/(name+'.npz'),BASE/(name+'.json'),BASE/(name+'.npz'),audit_path,
                Path('benchmarks/a1_reference_witnesses.py'),Path('nav_core/sim/world.py'),Path('../robots')/(r['robot']+'.yaml')]})
        row['all_observed_corner_circle_audit']=circle_audit(r,tri,base['W_start'],rect)
        if rect is not None:
            row.update(same_raw_initializer_as_rectangle=True,
                triangle_minus_rectangle_min=float((tri['W_start']-rect)[interior].min()),
                rectangle_seconds=rect_record['seconds'])
        report['cases'][name]=row
    report['completed']=len(report['cases']);report['passed']=sum(r['passed'] for r in report['cases'].values())
    write_json(out/'paired_summary.json',report)
    if 'burger_A01' in report['cases']:residual_geometry(out)
    if all(name in report['cases'] for name in ['burger_A09','qbot_forward_A04']):plot_fields(out,report)
    print('PDE paired summary',report['completed'],'/',report['requested'],'passed',report['passed'],flush=True)


def circle_audit(record,fields,base,rectangle):
    """Audit all observed-corner slice nodes, not only reference-disagreement samples."""
    from benchmarks.a1_reference_witnesses import circle_clearance
    profile=load_profile(record['robot']);scale=profile.units.length
    xx,yy=np.meshgrid(fields['x']*scale,fields['y']*scale,indexing='ij')
    delta=np.stack((xx,yy),axis=-1)-np.array(record['case']['focus']);yaw=record['case']['rotation']
    R=np.array([[np.cos(yaw),-np.sin(yaw)],[np.sin(yaw),np.cos(yaw)]])
    mask=(np.max(abs(delta@R),axis=-1)<=record['grid']['roi_half_model']*scale)&fields['observed_center']&(fields['physical_clearance']>=0)
    mask[[0,-1]]=False;mask[:,[0,-1]]=False
    points=np.column_stack((xx[mask],yy[mask]));kv,kt=fields['start_indices']
    heading=float(fields['theta'][kt]);speed=float(fields['speeds'][kv])*scale/profile.units.time
    lo=np.array([fields['x'][0],fields['y'][0]])*scale;hi=np.array([fields['x'][-1],fields['y'][-1]])*scale
    margins=np.full(len(points),-np.inf);omegas=np.zeros(len(points));world=scene(record['case'])['w']
    for omega in profile.phys['w_max']*np.r_[-np.linspace(.1,1,91),np.linspace(.1,1,91)]:
        d,c,r=circle_clearance(points,heading,omega,speed,profile.footprint_radius,world)
        inside=np.all(c-r>=lo,axis=1)&np.all(c+r<=hi,axis=1)
        better=inside&(d>1e-7)&(d>margins);margins[better]=d[better];omegas[better]=omega
    safe=margins>1e-7;tri=fields['W_start'][mask];bv=base[mask];rv=rectangle[mask] if rectangle is not None else None
    samples=[dict(xy_m=points[i].tolist(),clearance_lower_m=float(margins[i]),omega_rad_s=float(omegas[i]),
        base_value=float(bv[i]),triangle_value=float(tri[i]),rectangle_value=float(rv[i]) if rv is not None else None) for i in np.flatnonzero(safe)]
    return dict(scope='All observed-corner physical-free interior nodes at the archived initial heading/speed; exact forever-circle witnesses restricted inside the original PDE domain. No numerical-reference preselection.',
        tested_nodes=len(points),certified_safe=int(safe.sum()),
        base_negative=int(np.sum(safe&(bv<0))),triangle_negative=int(np.sum(safe&(tri<0))),
        rectangle_negative=int(np.sum(safe&(rv<0))) if rv is not None else None,
        newly_negative_vs_base=int(np.sum(safe&(bv>=0)&(tri<0))),safe_samples=samples)


def residual_geometry(out):
    """Diagnose a pre-existing independent witness; never alter placement."""
    name='burger_A01';r=json.loads((out/(name+'.json')).read_text())
    old=json.loads((BASE/(name+'.json')).read_text())
    selected_path=BASE.parent/'a1_gap_certificates/cross_checks.json'
    witness=json.loads(selected_path.read_text())['selected'][name]['state']
    q=np.array(witness['xy_m']);p=load_profile(r['robot']);world=scene(r['case'])['w'];base=rectangle_world(old)
    patches=r['snapshot']['joint_patches'];coarse=boundary_samples(old)
    dense=np.vstack([rounded_boundary(b,p.footprint_radius,spacing=1e-5) for b in world.boxes])
    dense=dense[(np.linalg.norm(dense-q,axis=1)<.01)&(abs(world.distance(dense)-p.footprint_radius)<1e-9)]
    level=tight_level(dense,base,patches,p.units.length);miss=dense[level>1e-9]
    scan_path=BASE/(name+'_scan.npz');snapshot=old['snapshot'];res=snapshot['map_resolution_m']
    with np.load(scan_path) as z:ii,jj=np.where(z['state']==2)
    centers=np.array(snapshot['map_origin'])+np.column_stack((jj+.5,ii+.5))*res
    delta=abs(centers-q)-res/2
    cell_clearance=np.linalg.norm(np.maximum(delta,0),axis=1)+np.minimum(np.max(delta,axis=1),0)-p.footprint_radius
    nearest=int(np.argmin(cell_clearance))
    with np.load(out/(name+'.npz')) as z:
        idx=tuple(witness['index']);value=float(z['W_start'][idx]);terminal=float(z['ell_start'][idx])
    report=dict(id=name,source_sha256={str(Path(__file__)):sha(Path(__file__))},independent_witness_sha256=sha(selected_path),
        xy_m=q.tolist(),physical_clearance_m=float(world.distance(q)[0]-p.footprint_radius),
        represented_level_m=float(tight_level(q[None],base,patches,p.units.length)[0]),
        terminal_model=terminal,updated_value=value,
        nearest_coarse_boundary_sample_distance_m=float(np.linalg.norm(coarse-q,axis=1).min()),
        dense_boundary_spacing_m=1e-5,dense_local_samples=len(dense),dense_local_uncovered=len(miss),
        dense_local_max_positive_level_m=float(level.max()),
        observed_collision_evidence=dict(scan_sha256=sha(scan_path),occupied_cells=len(centers),resolution_m=res,
            nearest_cell_index=[int(ii[nearest]),int(jj[nearest])],nearest_cell_center_m=centers[nearest].tolist(),
            inflated_cell_clearance_m=float(cell_clearance[nearest]),
            scope='Distance to an observed OCCUPIED cell inflated by the robot radius; not a claim that all occupancy cells match true geometry.'),
        conclusion='Physical-boundary point lies outside the triangle target; W equals ell there. Finite 1 mm boundary sampling missed this narrow geometry gap, not a max/min convergence failure.')
    write_json(out/'burger_A01_residual_geometry.json',report)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon,Patch
    from matplotlib.lines import Line2D
    from benchmarks.a1_gallery import vertices
    from benchmarks import a1_plot_style as s
    fig,axs=plt.subplots(1,2,figsize=(12,5.5))
    for ax,half,title in zip(axs,[.065,.002],['Joint context','Detail view: remaining target gap']):
        x=np.linspace(q[0]-half,q[0]+half,501);y=np.linspace(q[1]-half,q[1]+half,501)
        xx,yy=np.meshgrid(x,y);points=np.column_stack((xx.ravel(),yy.ravel()))
        physical=(world.distance(points)-p.footprint_radius).reshape(xx.shape)
        target=tight_level(points,base,patches,p.units.length).reshape(xx.shape)
        ax.contourf(xx,yy,physical,[-10,0],colors=['#e1eff7'])
        ax.contourf(xx,yy,target,[-10,0],colors=[s.METHOD],alpha=.25)
        ax.contour(xx,yy,physical,[0],colors=[s.CSPACE],linewidths=1.8)
        ax.contour(xx,yy,target,[0],colors=[s.METHOD],linewidths=1.8)
        for f in r['snapshot']['detected_faces']:ax.plot(*np.array([f['a'],f['b']]).T,color=s.DETECTED,lw=1.4)
        ax.plot(*q,'x',color=s.ROBOT,ms=9,mew=2,zorder=5)
        if half<.01:
            pts=coarse[np.max(abs(coarse-q),axis=1)<half]
            ax.scatter(*pts.T,s=20,c='black',zorder=6)
        ax.set(xlim=(x[0],x[-1]),ylim=(y[0],y[-1]),aspect='equal',xlabel='world x (m)',ylabel='world y (m)',title=title)
        ax.ticklabel_format(style='plain',useOffset=False,axis='both')
    fig.suptitle('Burger A01: terminal remains positive at a physical boundary point (0.348 mm level)',fontsize=12)
    fig.legend(handles=[Patch(facecolor='#e1eff7',edgecolor=s.CSPACE,label='Physical C-space geometry'),
        Patch(facecolor=s.METHOD,alpha=.25,label='Triangle + base target (not BRT)'),
        Line2D([],[],color=s.ROBOT,marker='x',ls='',label='Independent unsafe witness'),
        Line2D([],[],color='black',marker='o',ls='',label='Original 1 mm boundary samples')],
        loc='lower center',bbox_to_anchor=(.5,.01),ncol=2,fontsize=8,frameon=False)
    fig.tight_layout(rect=(0,.13,1,.94));fig.savefig(out/'burger_A01_residual_geometry.png',dpi=180);plt.close(fig)


def plot_fields(out,report):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon,Patch
    from matplotlib.lines import Line2D
    from benchmarks.a1_gallery import vertices
    from benchmarks import a1_plot_style as s
    fig,axs=plt.subplots(2,3,figsize=(16,10))
    for row,name in enumerate(['burger_A09','qbot_forward_A04']):
        r=json.loads((out/(name+'.json')).read_text());scale=r['grid']['physical_length_per_model']
        audit=json.loads((BASE.parent/'a1_gap_certificates'/(name+'.json')).read_text())
        center=np.array(r['case']['focus']);half=.24 if r['robot']=='burger' else .75
        for col,folder in enumerate([BASE,RECT,out]):
            ax=axs[row,col]
            with np.load(folder/(name+'.npz')) as z:
                W=z['W_start'];xx,yy=np.meshgrid(z['x']*scale,z['y']*scale,indexing='ij')
                ax.contourf(xx,yy,W,[float(W.min())-1.,0.],colors=[s.METHOD],alpha=.23)
                ax.contour(xx,yy,W,[0],colors=[s.METHOD],linewidths=1.6)
                ax.contour(xx,yy,z['physical_clearance'],[0],colors=[s.CSPACE],linewidths=1.2)
            for box in scene(r['case'])['w'].boxes:ax.add_patch(Polygon(vertices(box.center,*box.half,box.yaw),color=s.PHYSICAL))
            for f in r['snapshot']['detected_faces']:ax.plot(*np.array([f['a'],f['b']]).T,color=s.DETECTED,lw=1.5)
            for patch in r['snapshot']['joint_patches']:
                if col==2:ax.add_patch(Polygon(np.array(patch['triangle'])*scale,fill=False,edgecolor=s.METHOD,ls=':',lw=1.4))
            for label,marker,color in [('unavoidable_collision','x',s.ROBOT),('safe_witness','o','#278242')]:
                points=np.array([t['xy_m'] for t in report['cases'][name]['states'] if t['observed_center'] and t['corner_roi'] and t['label']==label])
                if len(points):ax.scatter(*points.T,marker=marker,s=22,linewidths=1.2,zorder=8,**(dict(facecolors='none',edgecolors=color) if marker=='o' else dict(color=color)))
            title=name.replace('burger_','Burger ').replace('qbot_forward_','forward-only QBot ')
            ax.set_title(title+' | '+['Base target','Rectangle patch','Triangle patch'][col]+f'\ntheta={np.degrees(audit["slice_heading_rad"]):.0f} deg, v={audit["slice_speed_m_s"]:.3g} m/s',fontsize=10)
            ax.set(xlim=(center[0]-half,center[0]+half),ylim=(center[1]-half,center[1]+half),aspect='equal',xlabel='world x (m)',ylabel='world y (m)')
    fig.suptitle('A1.1: complete max/min update with a fixed cached-primitive construction',fontsize=14)
    fig.legend(handles=[Patch(facecolor=s.METHOD,alpha=.23,label='Complete update: W < 0 fill, W = 0 boundary'),
        Line2D([],[],color=s.CSPACE,label='Physical C-space boundary (not BRT)'),Line2D([],[],color=s.DETECTED,label='Detected C-space faces'),
        Line2D([],[],marker='x',color=s.ROBOT,ls='',label='Independently physical-unsafe'),Line2D([],[],marker='o',mfc='none',color='#278242',ls='',label='Independent physical-safe witness'),
        Line2D([],[],color=s.METHOD,ls=':',label='Triangle target boundary')],loc='lower center',bbox_to_anchor=(.5,.01),ncol=3,fontsize=9,frameon=False)
    fig.tight_layout(rect=(0,.09,1,.95));fig.savefig(out/'brt_three_way.png',dpi=170);plt.close(fig)


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--out',type=Path,default=OUT)
    ap.add_argument('--analyze-pde',action='store_true');args=ap.parse_args();args.out.mkdir(parents=True,exist_ok=True)
    if args.analyze_pde:analyze(args.out)
    else:geometry(args.out)


if __name__=='__main__':main()
