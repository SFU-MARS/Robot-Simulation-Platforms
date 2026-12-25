"""A1.1 joint-patch ablation on frozen detected faces and actual cached V0."""
import argparse
import json
from pathlib import Path
import numpy as np
from benchmarks.a_scenarios import scene, load_profile
from benchmarks.a_theory_validation import sha, write_json
from benchmarks.a1_boundary_coverage import BASE, boundary_samples, rectangle_world
from benchmarks.run import worker_inputs
from fast_brt.joint_placement import place_with_joints
from nav_core.sim.world import World, Box

OUT=BASE.parent/'a11_joint_patches'


def rect_world(faces, scale):
    return World([Box(tuple(c*scale),(hl*scale,hw*scale),beta) for c,hl,hw,beta in faces.rectangles()])


def evaluate_geometry(record, v0, components):
    p=load_profile(record['robot']);scale=p.units.length
    frozen=record['snapshot']['detected_faces']
    a,b,n=[np.array([f[key] for f in frozen]) for key in ['a','b','normal']]
    placed=place_with_joints(v0,a/scale,b/scale,n,components)
    for frame,saved in zip(placed.faces.rectangles()[:placed.base_count],record['rectangles']):
        np.testing.assert_allclose(np.r_[frame[0],frame[1:]],np.r_[saved['center'],saved['half_length'],saved['half_width'],saved['beta']],atol=1e-12,rtol=0)
    before=rectangle_world(record);after=rect_world(placed.faces,scale)
    points=boundary_samples(record)
    old_d=before.distance(points);new_d=after.distance(points)
    assert np.all(new_d<=old_d+1e-12)
    focus=np.array(record['case']['focus'])
    # These are geometry samples, not claims about unobserved obstacle coverage.
    r=dict(id=record['id'],world=record['world'],robot=record['robot'],snapshot_sha256=sha(BASE/(record['id']+'.json')),
           base_faces=placed.base_count,patch_count=len(placed.patches),patches=placed.patches,skipped=placed.skipped,
           corner_boundary_samples=len(points),uncovered_before=int(np.sum(old_d>1e-9)),uncovered_after=int(np.sum(new_d>1e-9)),
           focus_rectangle_distance_before_m=float(before.distance(focus)[0]),focus_rectangle_distance_after_m=float(after.distance(focus)[0]))
    # Primitive query uses the actual asset, not a recomputed single-face field.
    theta=record['case']['start'][2];state=[focus[0]/scale,focus[1]/scale]
    if len(v0.n)==4:state.append(record['case']['start'][3]*p.units.time/scale)
    state.append(theta)
    original=v0.place(a/scale,b/scale,n)
    r['cached_focus_value_before']=float(v0.value([state],original)[0])
    r['cached_focus_value_after']=float(v0.value([state],placed.faces)[0])
    # Measure added physical-free grid nodes only; no continuous area claim.
    with np.load(BASE/(record['id']+'.npz')) as z:
        x,y=z['x']*scale,z['y']*scale
    xx,yy=np.meshgrid(x,y,indexing='ij');xy=np.column_stack((xx.ravel(),yy.ravel()))
    physical=scene(record['case'])['w'].distance(xy)-p.footprint_radius
    old=before.distance(xy);new=after.distance(xy)
    r['added_target_nodes']=int(np.sum((old>0)&(new<=0)))
    r['added_physical_free_target_nodes']=int(np.sum((old>0)&(new<=0)&(physical>0)))
    if record['world'] in ['corridor','separated']:
        start,goal=np.array(record['case']['start'][:2]),np.array(record['case']['goal'])
        count=max(2,int(np.ceil(np.linalg.norm(goal-start)/.001))+1)
        line=np.linspace(start,goal,count);margin=np.linalg.norm(goal-start)/(count-1)/2
        r['straight_passage']=dict(samples=count,
            physical_clearance_lower_m=float((scene(record['case'])['w'].distance(line)-p.footprint_radius).min()-margin),
            before_clearance_lower_m=float(before.distance(line).min()-margin),
            after_clearance_lower_m=float(after.distance(line).min()-margin))
    return r,placed


def plot(records, placements, summary, out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon,Patch
    from matplotlib.lines import Line2D
    from benchmarks.a1_gallery import vertices
    from benchmarks import a1_plot_style as s
    fig,axs=plt.subplots(2,2,figsize=(12,11))
    for row,name in enumerate(['burger_A09','qbot_forward_A04']):
        r=records[name];placement=placements[name];scale=r['grid']['physical_length_per_model'];p=load_profile(r['robot'])
        point=np.array(r['case']['focus']);half=.24 if r['robot']=='burger' else .52
        xs=np.linspace(point[0]-half,point[0]+half,601);ys=np.linspace(point[1]-half,point[1]+half,601)
        xx,yy=np.meshgrid(xs,ys);d=(scene(r['case'])['w'].distance(np.column_stack((xx.ravel(),yy.ravel())))-p.footprint_radius).reshape(xx.shape)
        for col,ax in enumerate(axs[row]):
            ax.contourf(xx,yy,d,[-10,0],colors=['#e1eff7']);ax.contour(xx,yy,d,[0],colors=[s.CSPACE],linewidths=1.6)
            for b in scene(r['case'])['w'].boxes:ax.add_patch(Polygon(vertices(b.center,*b.half,b.yaw),color=s.PHYSICAL))
            for k,(c,hl,hw,beta) in enumerate(placement.faces.rectangles()):
                extra=k>=placement.base_count
                if extra and not col:continue
                ax.add_patch(Polygon(vertices(c*scale,hl*scale,hw*scale,beta),facecolor=s.METHOD if extra else s.DETECTED,
                                     edgecolor=s.METHOD if extra else s.DETECTED,alpha=.28 if extra else .18,lw=1.5))
            for f in r['snapshot']['detected_faces']:ax.plot(*np.array([f['a'],f['b']]).T,c=s.DETECTED,lw=2)
            ax.plot(*point,'x',c=s.ROBOT,ms=9,mew=2)
            gap=summary[name]['focus_rectangle_distance_after_m' if col else 'focus_rectangle_distance_before_m']
            title=name.replace('burger_','Burger ').replace('qbot_forward_','forward-only QBot ')
            ax.set_title(f'{title} | '+('With joint patch' if col else 'Independent rectangles')+f'\nCorner signed clearance: {1000*gap:.2f} mm',fontsize=11)
            ax.set(xlim=(xs[0],xs[-1]),ylim=(ys[0],ys[-1]),aspect='equal',xlabel='world x (m)',ylabel='world y (m)')
    fig.suptitle('A1.1: joint completion with one extra cached primitive per inward joint',fontsize=14)
    fig.legend(handles=[Patch(facecolor=s.PHYSICAL,label='Physical obstacle'),Patch(facecolor='#e1eff7',edgecolor=s.CSPACE,label='Physical C-space geometry'),
        Line2D([],[],color=s.DETECTED,lw=2,label='Detected C-space faces'),Patch(facecolor=s.DETECTED,alpha=.2,label='Original rectangles'),
        Patch(facecolor=s.METHOD,alpha=.3,label='Added primitive rectangle (not BRT)'),Line2D([],[],color=s.ROBOT,marker='x',ls='',label='Physical C-space corner')],
        loc='lower center',bbox_to_anchor=(.5,.015),ncol=2,fontsize=9,frameon=False)
    fig.tight_layout(rect=(0,.13,1,.95));fig.savefig(out/'geometry_before_after.png',dpi=180);plt.close(fig)


def analyze_pde(out):
    """Pair completed solves with archived independent state certificates."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Patch
    from matplotlib.lines import Line2D
    from benchmarks.a1_gallery import vertices
    from benchmarks.a1_reference_witnesses import circle_clearance
    from benchmarks import a1_plot_style as style
    result = dict(source_sha256={str(Path(__file__)):sha(Path(__file__))}, cases={},
        scope='Two frozen scans; complete matched-geometry solves. Rechecks the existing finite independent physical-state certificates, not all states or navigation.')
    fig, axs = plt.subplots(2, 2, figsize=(12, 11))
    selected = json.loads((BASE.parent/'a1_gap_certificates/cross_checks.json').read_text())['selected']
    for row, name in enumerate(['burger_A09', 'qbot_forward_A04']):
        old = json.loads((BASE/(name+'.json')).read_text())
        new = json.loads((out/(name+'.json')).read_text())
        audit_path = BASE.parent/'a1_gap_certificates'/(name+'.json')
        audit = json.loads(audit_path.read_text())
        scale = old['grid']['physical_length_per_model']
        with np.load(BASE/(name+'.npz')) as z:
            before = {key:z[key].copy() for key in z.files}
        with np.load(out/(name+'.npz')) as z:
            after = {key:z[key].copy() for key in z.files}
        for key in ['x', 'y', 'theta', 'speeds', 'start_indices']:
            np.testing.assert_array_equal(before[key], after[key])
        physical = scene(old['case'])['w']
        old_world, new_world = rectangle_world(old), rectangle_world(new)
        observations = []
        for state in audit['states']:
            index = tuple(state['index'])
            np.testing.assert_allclose(before['W_start'][index], state['method_value'], atol=1e-12, rtol=0)
            item = {key:state[key] for key in ['index', 'xy_m', 'label', 'observed_center', 'corner_roi']}
            item.update(before=float(before['W_start'][index]), after=float(after['W_start'][index]))
            witness = state.get('safe')
            if witness and witness['type'] == 'circle':
                gaps = {}
                for label, world, radius in [('physical', physical, load_profile(old['robot']).footprint_radius),
                                             ('before', old_world, 0.), ('after', new_world, 0.)]:
                    clearance, _, _ = circle_clearance(np.array([state['xy_m']]), audit['slice_heading_rad'],
                        witness['omega_rad_s'], audit['slice_speed_m_s'], radius, world)
                    gaps[label] = float(clearance[0])
                item['same_circle_clearance_m'] = gaps
            observations.append(item)
        groups = {}
        for group, subset in [('all_archived_candidates', observations),
                ('observed_corner', [s for s in observations if s['observed_center'] and s['corner_roi']])]:
            groups[group] = {label:dict(total=sum(s['label']==label for s in subset),
                after_negative=sum(s['label']==label and s['after']<0 for s in subset))
                for label in ['unavoidable_collision', 'safe_witness', 'unresolved']}
        record = dict(passed=new['passed'], patch_count=new['snapshot']['joint_patch_faces'],
            initializer_certified=new['projection']['certified'], max_sweeps=new['projection']['trace'][-1]['sweeps'],
            min_update=new['joint_update'], reference_bracket_width=new['reference']['bracket_width'],
            matched_comparison=new['comparisons']['updated']['interior'], seconds=new['seconds'],
            groups=groups, archived_candidates=observations,
            inputs_sha256={str(p):sha(p) for p in [BASE/(name+'.json'), BASE/(name+'.npz'),out/(name+'.json'),out/(name+'.npz'),audit_path]})
        if name in selected:
            witness = selected[name]['state']; idx = tuple(witness['index'])
            record['selected_physical_unsafe_state'] = dict(index=list(idx), xy_m=witness['xy_m'],
                before=float(before['W_start'][idx]), after=float(after['W_start'][idx]))
        result['cases'][name] = record
        point = np.array(old['case']['focus']); half = .24 if old['robot']=='burger' else .75
        xs, ys = before['x']*scale, before['y']*scale
        xx, yy = np.meshgrid(xs, ys, indexing='ij')
        for col, (data, geometry) in enumerate([(before, old), (after, new)]):
            ax = axs[row, col]; W = data['W_start']
            ax.contourf(xx, yy, W, [float(W.min())-1., 0.], colors=[style.METHOD], alpha=.23)
            ax.contour(xx, yy, W, [0], colors=[style.METHOD], linewidths=1.8)
            ax.contour(xx, yy, before['physical_clearance'], [0], colors=[style.CSPACE], linewidths=1.3)
            for box in physical.boxes:
                ax.add_patch(Polygon(vertices(box.center, *box.half, box.yaw), facecolor=style.PHYSICAL))
            for f in old['snapshot']['detected_faces']:
                ax.plot(*np.array([f['a'], f['b']]).T, c=style.DETECTED, lw=1.4)
            for rectangle in geometry['rectangles'][len(old['rectangles']):]:
                ax.add_patch(Polygon(vertices(np.array(rectangle['center'])*scale, rectangle['half_length']*scale,
                    rectangle['half_width']*scale, rectangle['beta']), fill=False, edgecolor=style.METHOD, ls=':', lw=1.4))
            for label, marker, color in [('unavoidable_collision','x',style.ROBOT), ('safe_witness','o','#278242')]:
                points = np.array([s['xy_m'] for s in observations if s['observed_center'] and s['corner_roi'] and s['label']==label])
                if len(points):
                    kwargs=dict(facecolors='none', edgecolors=color) if marker=='o' else dict(color=color)
                    ax.scatter(*points.T, marker=marker, s=22, linewidths=1.2, zorder=8, **kwargs)
            title=name.replace('burger_','Burger ').replace('qbot_forward_','forward-only QBot ')
            ax.set_title(f'{title} | '+('Joint patch + complete update' if col else 'Baseline complete update')+
                f'\nSlice: theta={np.degrees(audit["slice_heading_rad"]):.0f} deg, v={audit["slice_speed_m_s"]:.3g} m/s',fontsize=10)
            ax.set(xlim=(point[0]-half,point[0]+half),ylim=(point[1]-half,point[1]+half),aspect='equal',xlabel='world x (m)',ylabel='world y (m)')
    fig.suptitle('A1.1: geometry fix removes a false-safe gap, but adds conservatism',fontsize=14)
    fig.legend(handles=[Patch(facecolor=style.METHOD,edgecolor=style.METHOD,alpha=.23,label='Complete update: W < 0 fill, W = 0 boundary'),
        Line2D([],[],color=style.CSPACE,label='Physical C-space boundary (not BRT)'),
        Line2D([],[],color=style.DETECTED,label='Detected C-space faces'),Line2D([],[],color=style.METHOD,ls=':',label='Added rectangle'),
        Line2D([],[],color=style.ROBOT,marker='x',ls='',label='Independently proved physical-unsafe'),
        Line2D([],[],color='#278242',marker='o',mfc='none',ls='',label='Independent physical-safe witness')],
        loc='lower center',bbox_to_anchor=(.5,.015),ncol=2,fontsize=9,frameon=False)
    fig.tight_layout(rect=(0,.13,1,.95));fig.savefig(out/'brt_before_after.png',dpi=180);plt.close(fig)
    write_json(out/'paired_pde_summary.json',result)


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--out',type=Path,default=OUT)
    parser.add_argument('--analyze-pde',action='store_true',help='Analyze the two already completed paired PDE solves');args=parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    if args.analyze_pde:
        analyze_pde(args.out)
        return
    audit=json.loads((BASE.parent/'a1_boundary_coverage/summary.json').read_text())
    assets={robot:worker_inputs(robot,load_profile(robot).sensor.range)[2] for robot in ['burger','qbot_forward']}
    result=dict(source_sha256={str(p):sha(p) for p in [Path(__file__),Path('../fast-brt/fast_brt/joint_placement.py')]},
                component_audit_sha256=sha(BASE.parent/'a1_boundary_coverage/summary.json'),
                assets_sha256={robot:sha(Path('..')/load_profile(robot).base_value) for robot in assets},cases={})
    records,placements={},{}
    for path in sorted(BASE.glob('*_A??.json')):
        r=json.loads(path.read_text());name=r['id'];records[name]=r
        ids=audit['cases'][name]['detector_trace']['face_component_ids']
        row,placed=evaluate_geometry(r,assets[r['robot']],ids);placements[name]=placed;result['cases'][name]=row
        print(name,'patches',row['patch_count'],'boundary miss',row['uncovered_before'],'->',row['uncovered_after'],flush=True)
    result['scope']='Frozen detected faces, no true geometry used for placement; 32 geometry diagnostics, not 32 PDE solves. Boundary samples include unseen geometry and are not acceptance rates.'
    write_json(args.out/'geometry_summary.json',result);plot(records,placements,result['cases'],args.out)


if __name__=='__main__':main()
