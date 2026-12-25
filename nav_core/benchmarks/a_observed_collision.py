"""Frozen observed-cell target audit; physical geometry is an evaluator only."""
import argparse
import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from nav_core.mapping.collision import occupied_cell_level
from nav_core.mapping.occupancy import OCCUPIED
from nav_core.sim.world import Box, World
from benchmarks.a1_boundary_coverage import rectangle_world, rounded_boundary
from benchmarks.a_scenarios import scene
from benchmarks.a_theory_validation import sha, write_json
from benchmarks.a1_reference_witnesses import circle_clearance
from benchmarks.a1_gap_certificates import segment, prefix_clearance

OUT = Path('benchmarks/results/experiment_a/a11_observed_cells')
BASE = OUT.parent / 'a1_detection_free'


def load_arrays(path):
    with np.load(path) as data:
        return {k: data[k].copy() for k in data.files}


def observed_grid(record, scan):
    return SimpleNamespace(origin=np.array(record['snapshot']['map_origin']),
        res=record['snapshot']['map_resolution_m'], state=lambda: scan['state'])


def analyze(out=OUT):
    # Output is explicit so Burger and QBot pilots retain separate protocols.
    global OUT
    OUT = out
    protocol = json.loads((OUT/'protocol.json').read_text())
    report = dict(scope='Frozen observed-target preservation and matched discrete solve; not physical or online safety.',
                  source_sha256={str(p): sha(p) for p in [Path(__file__), Path('nav_core/mapping/collision.py')]}, cases={})
    for name in protocol['selected']:
        r = json.loads((OUT/(name+'.json')).read_text())
        old = json.loads((BASE/(name+'.json')).read_text())
        fields = load_arrays(OUT/(name+'.npz')); base = load_arrays(BASE/(name+'.npz'))
        scan = load_arrays(OUT/(name+'_scan.npz')); grid = observed_grid(r, scan)
        scale = r['grid']['physical_length_per_model']; radius = r['snapshot']['footprint_radius_m']
        assert r['snapshot']['map_state_sha256'] == old['snapshot']['map_state_sha256']
        assert r['initializer']['raw_sha256'] == old['initializer']['raw_sha256']
        for key in ['x', 'y', 'theta', 'speeds', 'start_indices']:
            np.testing.assert_array_equal(fields[key], base[key])
        xx, yy = np.meshgrid(fields['x']*scale, fields['y']*scale, indexing='ij')
        xy = np.stack((xx, yy), axis=-1)
        level = occupied_cell_level(grid, xy, radius)
        np.testing.assert_allclose(level/scale, fields['ell_start'], rtol=0, atol=1e-13)
        # Independent existing Box geometry checks cell indexing and footprint.
        boxes = [Box(grid.origin+(np.array([j, i])+.5)*grid.res, [grid.res/2]*2)
                 for i, j in np.argwhere(scan['state']==OCCUPIED)]
        oracle = World(boxes).distance(xy.reshape(-1, 2)).reshape(xx.shape)-radius
        np.testing.assert_allclose(level, oracle, rtol=0, atol=1e-14)
        boundary = np.vstack([rounded_boundary(b, radius, spacing=.002) for b in boxes])
        boundary_level = occupied_cell_level(grid, boundary, radius)
        old_level = rectangle_world(old).distance(xy.reshape(-1, 2)).reshape(xx.shape)
        physical = scene(r['case'])['w'].distance(xy.reshape(-1, 2)).reshape(xx.shape)-radius
        interior = np.ones(xx.shape, bool); interior[[0,-1]]=False; interior[:,[0,-1]]=False
        old_miss = (level<=0)&(old_level>0)&interior
        observed = (level<=0)&interior
        states = []
        audit_path = OUT.parent/'a1_gap_certificates'/(name+'.json')
        audit=json.loads(audit_path.read_text())
        for state in audit.get('states', []):
            if not (state['observed_center'] and state['corner_roi']):
                continue
            idx = tuple(state['index'])
            item=dict(index=list(idx), xy_m=state['xy_m'], label=state['label'],
                baseline_value=float(base['W_start'][idx]), observed_value=float(fields['W_start'][idx]),
                target_level_m=float(level[idx]))
            witness=state.get('safe')
            if witness and witness['type']=='circle':
                kv,kt=fields['start_indices']
                speed=audit['slice_speed_m_s']
                clearance,_,_=circle_clearance(np.array([state['xy_m']]),float(fields['theta'][kt]),
                    witness['omega_rad_s'],speed,radius,World(boxes))
                item['circle_witness']=dict(omega_rad_s=witness['omega_rad_s'],
                    physical_clearance_lower_m=witness['clearance_lower_m'],
                    observed_target_clearance_m=float(clearance[0]),inside_old_domain=witness['inside_old_domain'],
                    scope='Positive clearance certifies this whole circle for the new target. Nonpositive only rejects this witness, not all controls.')
            elif witness and witness['type']=='prefix_circle':
                kv,kt=fields['start_indices'];point=np.array([state['xy_m']])
                offsets,heading,speed,error=segment(float(fields['theta'][kt]),audit['slice_speed_m_s'],
                    witness['prefix_omega_rad_s'],witness['prefix_accel_m_s2'],witness['prefix_duration_s'])
                prefix=float(prefix_clearance(point,offsets,error,World(boxes),radius)[0])
                sampled=float((World(boxes).distance(point+offsets)-radius).min())
                circle,_,_=circle_clearance(point+offsets[-1],heading,witness['final_omega_rad_s'],speed,radius,World(boxes))
                item['prefix_circle_witness']=dict(prefix_clearance_lower_m=prefix,
                    prefix_sampled_min_m=sampled,circle_clearance_m=float(circle[0]),
                    still_safe=bool(min(prefix,circle[0])>0),
                    proven_intersection=bool(min(sampled,circle[0])<0),
                    scope='Negative prefix lower bound alone is inconclusive; sampled collision or exact circle intersection rejects this trajectory, not all controls.')
            states.append(item)
        groups = {label: dict(total=sum(s['label']==label for s in states),
                    observed_negative=sum(s['label']==label and s['observed_value']<0 for s in states))
                  for label in ['unavoidable_collision', 'safe_witness', 'unresolved']}
        focus = np.array(r['case']['focus'])
        row = dict(same_scan=True, same_raw_cached_initializer=True, occupied_cells=len(boxes),
            solver_passed=r['passed'], matched_comparison=r['comparisons']['updated']['interior'],
            certificate=r['projection']['certified'],
            target_nodes=int(observed.sum()), baseline_omitted_observed_target_nodes=int(old_miss.sum()),
            observed_target_nodes_with_positive_updated_value=int(np.sum(observed&(fields['W_start']>0))),
            sampled_inflated_cell_boundary_points=len(boundary),
            sampled_boundary_omitted=int(np.sum(boundary_level>1e-12)),
            sampled_boundary_max_positive_m=float(np.maximum(boundary_level,0).max()),
            physical_free_target_nodes=int(np.sum(observed&(physical>0))),
            baseline_physical_free_target_nodes=int(np.sum(interior&(old_level<=0)&(physical>0))),
            focus_baseline_level_m=float(rectangle_world(old).distance(focus)[0]),
            focus_observed_level_m=float(occupied_cell_level(grid,focus,radius)),
            groups=groups, states=states,
            timings=dict(target_and_detection_seconds=r['snapshot']['seconds'],
                cached_query_seconds=r['initializer']['seconds'],
                max_seconds=r['projection']['trace'][-1]['seconds'],
                min_seconds=r['joint_update']['seconds'],total_with_references_seconds=r['seconds']),
            inputs_sha256={str(p):sha(p) for p in [OUT/(name+'.json'),OUT/(name+'.npz'),
                OUT/(name+'_scan.npz'),BASE/(name+'.json'),audit_path]})
        row['safe_circle_diagnosis']=dict(
            still_safe_for_observed_target=sum(s.get('circle_witness',{}).get('observed_target_clearance_m',-np.inf)>0 for s in states),
            still_safe_but_updated_negative=sum(s.get('circle_witness',{}).get('observed_target_clearance_m',-np.inf)>0 and s['observed_value']<0 for s in states),
            witness_intersects_observed_target=sum(s.get('circle_witness',{}).get('observed_target_clearance_m',np.inf)<=0 for s in states))
        row['safe_trajectory_diagnosis']=dict(
            still_safe=row['safe_circle_diagnosis']['still_safe_for_observed_target']+sum(s.get('prefix_circle_witness',{}).get('still_safe',False) for s in states),
            rejected=row['safe_circle_diagnosis']['witness_intersects_observed_target']+sum(s.get('prefix_circle_witness',{}).get('proven_intersection',False) for s in states),
            scope='Rechecks only the archived observed-corner safe trajectories; not an exhaustive safe-set search.')
        if name.endswith('A15'):
            # Geometry-only centerline check, not a closed-loop or heading claim.
            line = np.linspace(r['case']['start'][:2],r['case']['goal'],5001)
            half_step = np.linalg.norm(line[1]-line[0])/2
            row['passage'] = dict(samples=len(line),scope='Whole straight start-goal segment; 1-Lipschitz sampled lower bound. Geometry only; no dynamics feasibility claim.',
                physical_clearance_lower_m=float((scene(r['case'])['w'].distance(line)-radius).min()-half_step),
                observed_clearance_lower_m=float(occupied_cell_level(grid,line,radius).min()-half_step),
                baseline_clearance_lower_m=float(rectangle_world(old).distance(line).min()-half_step))
        report['cases'][name]=row
        plot(r,old,fields,base,grid,row)
        print(name,json.dumps({k:row[k] for k in ['solver_passed','baseline_omitted_observed_target_nodes',
            'observed_target_nodes_with_positive_updated_value','focus_observed_level_m','groups','timings']}),flush=True)
    write_json(OUT/'analysis.json',report)


def plot(r,old,z,base,grid,row):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Circle, Patch
    from matplotlib.lines import Line2D
    from matplotlib.colors import ListedColormap
    from benchmarks.a1_gallery import vertices
    from benchmarks import a1_plot_style as s
    scale=r['grid']['physical_length_per_model'];radius=r['snapshot']['footprint_radius_m']
    xs=z['x']*scale;ys=z['y']*scale;start=np.array(r['case']['start'])
    fig,axs=plt.subplots(2,2,figsize=(12,11))
    fig.subplots_adjust(left=.075,right=.97,top=.84,bottom=.18,hspace=.3,wspace=.2)
    titles=['A  Original rectangle geometry','B  Occupied cells + robot footprint',
            'C  Same cached V0, capped by new ell','D  Complete max/min update']
    oldtarget=base['ell_start']<=0;target=z['ell_start']<=0
    for k,(ax,title) in enumerate(zip(axs.flat,titles)):
        if k<2:
            mask=oldtarget if k==0 else target
            ax.pcolormesh(xs,ys,mask.T,cmap=ListedColormap(['white','#f5d9bb']),vmin=0,vmax=1,shading='nearest')
        else:
            key='U_start' if k==2 else 'W_start'
            ax.pcolormesh(xs,ys,(z[key]<0).T,cmap=ListedColormap(['white','#dbc4e5']),vmin=0,vmax=1,shading='nearest')
            if z[key].min()<0<z[key].max():ax.contour(xs,ys,z[key].T,[0],colors=[s.METHOD],linewidths=1.6)
            ax.contour(xs,ys,z['ell_start'].T,[0],colors=[s.DETECTED],linewidths=1.,linestyles=':')
        for b in r['case']['boxes']:
            ax.add_patch(Polygon(vertices(b['center'],*b['half'],b['yaw']),color=s.PHYSICAL,zorder=3))
        ax.contour(xs,ys,z['physical_clearance'].T,[0],colors=[s.CSPACE],linewidths=1.2)
        if k<2:
            for f in r['snapshot']['detected_faces']:
                ax.plot(*np.array([f['a'],f['b']]).T,color=s.DETECTED,lw=1.3)
        if k==1:
            for i,j in np.argwhere(grid.state()==OCCUPIED):
                c=grid.origin+(np.array([j,i])+.5)*grid.res
                ax.add_patch(Polygon(vertices(c,grid.res/2,grid.res/2,0),color='#ba5a0f',alpha=.65,zorder=4))
        if xs[0]<=start[0]<=xs[-1] and ys[0]<=start[1]<=ys[-1]:
            ax.add_patch(Circle(start[:2],radius,fill=False,color=s.ROBOT,lw=1.3,zorder=8))
            ax.annotate('',xy=start[:2]+radius*np.array([np.cos(start[2]),np.sin(start[2])]),xytext=start[:2],
                        arrowprops=dict(arrowstyle='->',color=s.ROBOT),zorder=8)
        if r['id'].endswith('A15'):
            line=np.array([start[:2],r['case']['goal']]);ax.plot(*line.T,color='#12846a',ls='--',lw=1.3,zorder=7)
        else:ax.plot(*r['case']['focus'],'x',color=s.ROBOT,ms=7,zorder=8)
        ax.set(xlim=(xs[1],xs[-2]),ylim=(ys[1],ys[-2]),aspect='equal',xlabel='world x (m)',ylabel='world y (m)')
        ax.set_title(title,loc='left',fontsize=12,color=s.INK,weight='bold')
    label=r['id'].replace('burger_','Burger ').replace('qbot_forward_','forward-only QBot ')
    fig.suptitle(label+' | Observed obstacles and cached V0',x=.075,ha='left',fontsize=17,color=s.INK,weight='bold',y=.98)
    kv,kt=z['start_indices']
    fig.text(.075,.94,f'One scan; unknown=free; original cached V0 initializer unchanged; grid heading {np.degrees(z["theta"][kt]):.1f} deg.',fontsize=10)
    fig.text(.075,.914,f'Occupied cells: {row["occupied_cells"]}; footprint radius {radius:.3f} m; map resolution {grid.res:.3f} m. No joint patches.',fontsize=10)
    fig.text(.075,.888,f'Same-ell solver: max error {row["matched_comparison"]["max_abs"]:.2e}; miss/extra {row["matched_comparison"]["miss"]}/{row["matched_comparison"]["extra"]}; strict max certificate passed.',fontsize=10)
    fig.text(.075,.12,'Blue = physical C-space GEOMETRY, not a BRT reference. Purple = computed BRT slice.\nPreserving observed obstacles does not establish complete physical coverage or online safety.',fontsize=10)
    fig.legend(handles=[Patch(color=s.PHYSICAL,label='Physical obstacles'),Line2D([],[],color=s.CSPACE,label='Physical C-space boundary'),
        Line2D([],[],color=s.DETECTED,label='Detected C-space boundary (A/B)'),Patch(color='#f5d9bb',label='Obstacle region, ell <= 0 (A/B)'),
        Patch(color='#ba5a0f',label='Observed occupied cells (B)'),Patch(color='#dbc4e5',label='Computed BRT (C/D)'),
        Line2D([],[],color=s.DETECTED,ls=':',label='Obstacle boundary, ell = 0 (C/D)'),
        Line2D([],[],color=s.ROBOT,marker='x',ls='',label='Case focus (except A15)'),
        Line2D([],[],color='#12846a',ls='--',label='Start-goal segment (A15)')],loc='lower center',ncol=3,fontsize=9,frameon=False)
    fig.savefig(OUT/(r['id']+'_observed.png'),dpi=180);plt.close(fig)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,default=OUT)
    analyze(parser.parse_args().out)
