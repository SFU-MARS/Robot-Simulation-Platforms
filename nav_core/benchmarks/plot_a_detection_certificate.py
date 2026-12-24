"""Four-panel frozen-detection gallery; shared A1 colors and world coordinates."""
import argparse
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.colors import ListedColormap, BoundaryNorm
from matplotlib.patches import Circle, Polygon, Rectangle, Patch
from benchmarks import a1_plot_style as s
from benchmarks.a1_gallery import vertices
from benchmarks.a_scenarios import scene, axis
from benchmarks.a_theory_validation import write_json

OUT=Path('benchmarks/results/experiment_a/a1_detection_free')


def render(path):
    r=json.loads(path.read_text());case=r['case'];snap=r['snapshot']
    with np.load(path.with_suffix('.npz')) as a:z={k:a[k] for k in a.files}
    scale=r['grid']['physical_length_per_model'];xs=z['x']*scale;ys=z['y']*scale
    policy=snap['unknown']
    start=np.array(case['start']);radius=snap['footprint_radius_m'];kv,kt=z['start_indices']
    # Use profile conversion rather than relying on a dynamics-name convention.
    from benchmarks.a_scenarios import load_profile
    profile=load_profile(case['robot']);v=z['speeds'][kv]*profile.units.length/profile.units.time
    pts=np.vstack([vertices(b['center'],*b['half'],b['yaw']) for b in case['boxes']]+[start[None,:2]])
    pad=radius+(.20 if case['robot']=='burger' else .70)
    lo=pts.min(0)-pad;hi=pts.max(0)+pad
    center=(hi+lo)/2;half=max(hi-lo)/2
    lo=np.maximum(center-half,[xs[1],ys[1]]);hi=np.minimum(center+half,[xs[-2],ys[-2]])
    fig,axs=plt.subplots(2,2,figsize=(13.5,12.6))
    fig.subplots_adjust(left=.065,right=.975,top=.855,bottom=.205,wspace=.19,hspace=.28)
    robot='Burger' if case['robot']=='burger' else 'forward-only QBot'
    fig.suptitle(f'{robot} {case["id"][-3:]} | Frozen detection + complete max/min update',x=.065,ha='left',y=.98,fontsize=18,weight='bold',color=s.INK)
    speed=start[3] if len(start)==4 else profile.phys['v']
    fig.text(.065,.947,f'Initial state: ({start[0]:.3f}, {start[1]:.3f}) m | heading {np.rad2deg(start[2]):.1f} deg | speed {speed:.3f} m/s | radius {radius:.3f} m',fontsize=10.5)
    fig.text(.065,.922,f'BRT slice: nearest grid heading {np.rad2deg(z["theta"][kt]):.1f} deg, speed {v:.3f} m/s. B-D share world-coordinate Detail view.',fontsize=10)
    err=r['comparisons']['updated']['interior']['max_abs'];counts=r['comparisons']['updated']['interior']
    fig.text(.065,.896,f'Same detected-geometry reference: max error {err:.2e}; full-state miss / extra {counts["miss"]} / {counts["extra"]}. Certificate: {r["projection"]["certified"]}.',fontsize=10,color=s.INK)
    def setup(ax,title,detail=True):
        ax.set_title(title,loc='left',fontsize=12,weight='bold',color=s.INK)
        if detail:ax.set(xlim=(lo[0],hi[0]),ylim=(lo[1],hi[1]))
        else:ax.set(xlim=(-case['room_half'],case['room_half']),ylim=(-case['room_half'],case['room_half']))
        ax.set(aspect='equal',xlabel='world x (m)',ylabel='world y (m)')
        ax.tick_params(labelsize=9)
    def physical(ax):
        for b in scene(case)['w'].boxes:
            ax.add_patch(Polygon(vertices(b.center,*b.half,b.yaw),facecolor=s.PHYSICAL,edgecolor=s.PHYSICAL,lw=.5,zorder=5))
    def robot_state(ax):
        ax.add_patch(Circle(start[:2],radius,fill=False,edgecolor=s.ROBOT,lw=1.5,zorder=10))
        ax.plot(*start[:2],'o',ms=3,color=s.ROBOT,zorder=11)
        ax.annotate('',xy=start[:2]+1.7*radius*axis(start[2]),xytext=start[:2],arrowprops=dict(arrowstyle='-|>',color=s.ROBOT,lw=1.7),zorder=11)
    def detected(ax,fill=False):
        if fill:
            for i,b in enumerate(r['rectangles']):
                color=s.DETECTED if i<snap['obstacle_faces'] else s.FRONTIER
                ax.add_patch(Polygon(vertices(np.array(b['center'])*scale,b['half_length']*scale,b['half_width']*scale,b['beta']),facecolor=color,edgecolor=color,alpha=.14,lw=.5,zorder=2))
        for edge in snap['frontiers']:ax.plot(*np.array(edge).T,color=s.FRONTIER,ls=':',lw=.9,zorder=6)
        for f in snap['detected_faces']:ax.plot(*np.array([f['a'],f['b']]).T,color=s.DETECTED,lw=1.7,zorder=8)
    ax=axs[0,0];setup(ax,'A  Physical scene and initial state',False);physical(ax);robot_state(ax)
    ax.plot(*case['goal'],'*',color='#12846a',ms=12,zorder=9)
    ax.add_patch(Rectangle(lo,*(hi-lo),fill=False,ls='--',edgecolor='#333',lw=1.1,zorder=9))
    ax.text(lo[0],hi[1]+.02*case['room_half'],'Detail view (B-D)',fontsize=9)
    ax=axs[0,1];setup(ax,'B  C-space geometry: true vs detected');detected(ax,True);physical(ax)
    if z['physical_clearance'].min()<0<z['physical_clearance'].max():
        ax.contour(xs,ys,z['physical_clearance'].T,levels=[0],colors=[s.CSPACE],linewidths=1.7,zorder=7)
    detected(ax);robot_state(ax)
    ref=z.get('physical_start',np.zeros_like(z['U_start']));physical_ok=r['physical_reference']['passed']
    physical_counts=slice_comparison(r,path.parent) if physical_ok else None
    for ax,key,title in zip(axs[1],['U_start','W_start'],['C  Cached primitive union (terminal capped)','D  Complete max/min update']):
        setup(ax,title);field=z[key]
        # A budget-exhausted physical iterate is not an accepted reference.
        # Preserve its arrays for diagnosis, but omit its overlay from this plot.
        classes=(ref<0).astype(int)*int(physical_ok)+2*(field<0).astype(int)
        # Categorical classes must not be interpolated: interpolating 0 -> 2
        # would manufacture a thin class-1 (blue) band with no reference data.
        ax.pcolormesh(xs,ys,classes.T,cmap=ListedColormap(s.FILLS),
                      norm=BoundaryNorm([-.5,.5,1.5,2.5,3.5],4),shading='nearest',zorder=0)
        physical(ax);detected(ax)
        if field.min()<0<field.max():ax.contour(xs,ys,field.T,levels=[0],colors=[s.METHOD],linewidths=2,zorder=8)
        if physical_ok and ref.min()<0<ref.max():ax.contour(xs,ys,ref.T,levels=[0],colors=[s.REFERENCE],linewidths=1.8,linestyles='--',zorder=9)
        robot_state(ax)
        if physical_counts is not None:
            label='raw' if key=='U_start' else 'updated'
            counts_physical=physical_counts[label]['physical_free']
            ax.text(.02,.98,f'vs physical reference: miss / extra = {counts_physical["miss"]} / {counts_physical["extra"]}\n'
                    'Whole interior XY slice; physical collision-free centers only',
                    transform=ax.transAxes,va='top',fontsize=7.5,zorder=20,
                    bbox=dict(facecolor='white',edgecolor='none',alpha=.9))
    fig.text(.065,.165,f'Method: one scan; unknown = {policy}; full interior; no corner/window restriction or deadline. Raw PDE values, no CBF extensions.',fontsize=9)
    reference_note=('Dashed physical reference: passed discrete convergence checks; continuum accuracy is not certified.' if physical_ok else
        (f'Physical overlay WITHHELD: stationary reference not converged; upper/lower bracket = {r["physical_reference"]["bracket_width"]:.3g}.'
         if 'bracket_width' in r['physical_reference'] else 'Physical reference: separate diagnostic, not run in this solver-only job.'))
    accuracy_audit=path.parent.parent/'a1_coverage_controls'/(r['id']+'.json')
    if physical_ok and accuracy_audit.exists():
        witness=json.loads(accuracy_audit.read_text())['circles']
        reference_note=(f'Physical reference: KNOWN false-unsafe at {witness["safe_witnesses"]} discrepancy states '
                        f'({witness["safe_witnesses_inside_pde_domain"]} in-domain safe circles). Discrete solve converged.')
    fig.text(.065,.143,reference_note,fontsize=9,color=s.INK if physical_ok else '#a33b32')
    fig.text(.065,.121,'Cross-geometry shading is diagnostic, not a convergence test. Counts above compare against the SAME detected rectangles; all interior states.',fontsize=9)
    handles=[Patch(facecolor=s.PHYSICAL,label='Physical obstacles'),Line2D([],[],color=s.CSPACE,lw=1.8,label='C-space obstacle boundary'),
        Line2D([],[],color=s.DETECTED,lw=1.8,label='Detected C-space obstacle boundary'),Patch(facecolor=s.DETECTED,alpha=.18,label='Obstacle rectangle approximation'),
        Line2D([],[],color=s.FRONTIER,ls=':',label=('Unknown frontier (grey rectangles in B)' if policy=='occupied' else 'Observed frontier (excluded from BRT)')),Line2D([],[],color=s.METHOD,lw=2,label='Computed BRT boundary')]
    if physical_ok:
        handles.extend([Line2D([],[],color=s.REFERENCE,lw=1.8,ls='--',label='Physical numerical reference BRT'),Patch(facecolor=s.FILLS[1],label='Physical reference only'),
                        Patch(facecolor=s.FILLS[2],label='Computed BRT only'),Patch(facecolor=s.FILLS[3],label='Overlap')])
    else:
        handles.append(Patch(facecolor=s.FILLS[2],label='Computed BRT (physical overlay withheld)'))
    fig.legend(handles=handles,loc='lower center',bbox_to_anchor=(.5,.005),ncol=3,frameon=False,fontsize=8.5)
    fig.savefig(path.with_suffix('.png'),dpi=170);plt.close(fig)


def slice_comparison(r,folder):
    """Geometry diagnostics on collision-free nearest-initial-state XY slices."""
    with np.load(folder/(r['id']+'.npz')) as z:
        if 'physical_start' not in z:return None
        X,Y=np.meshgrid(z['x'],z['y'],indexing='ij')
        scale=r['grid']['physical_length_per_model'];focus=np.array(r['case']['focus'])/scale
        X-=focus[0];Y-=focus[1];yaw=r['case']['rotation'];width=r['grid']['roi_half_model']
        roi=(abs(X*np.cos(yaw)+Y*np.sin(yaw))<=width)&(abs(-X*np.sin(yaw)+Y*np.cos(yaw))<=width)
        interior=np.ones(X.shape,bool);interior[[0,-1]]=False;interior[:,[0,-1]]=False
        free=z['physical_clearance']>=0;observed=z['observed_center']
        masks=dict(interior=interior,physical_free=interior&free,roi_physical_free=interior&roi&free,
                   observed_center_physical_free=interior&observed&free,
                   observed_center_roi_physical_free=interior&observed&roi&free)
        ref=z['physical_start'];out={}
        for label,key in [('raw','U_start'),('updated','W_start')]:
            field=z[key];out[label]={}
            for name,m in masks.items():
                miss=m&(field>=0)&(ref<0);extra=m&(field<0)&(ref>=0)
                out[label][name]=dict(samples=int(m.sum()),miss=int(miss.sum()),extra=int(extra.sum()),reference_negative=int(np.sum(m&(ref<0))))
        return out


def reference_scope_audit(folder):
    """Separate same-problem solver agreement from physical-scene coverage.

    Read saved slices only; never rerun a PDE or alter acceptance flags.
    Counts use strict V < 0, matching the current A1 tables.
    """
    import hashlib
    rows={}
    for path in sorted(folder.glob('*_A??.json')):
        r=json.loads(path.read_text())
        if 'comparisons' not in r or not path.with_suffix('.npz').exists():continue
        with np.load(path.with_suffix('.npz')) as z:
            W,J=z['W_start'],z['J_start']
            interior=np.ones(W.shape,bool)
            interior[[0,-1]]=False;interior[:,[0,-1]]=False
            same=dict(miss=int(np.sum(interior&(W>=0)&(J<0))),
                      extra=int(np.sum(interior&(W<0)&(J>=0))),
                      max_abs=float(np.max(np.abs(W-J)[interior])))
            rows[r['id']]=dict(
                source_json_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                source_npz_sha256=hashlib.sha256(path.with_suffix('.npz').read_bytes()).hexdigest(),
                same_geometry_full_state=r['comparisons']['updated']['interior'],
                same_geometry_initial_slice=same,
                physical_reference_accepted=bool(r.get('physical_reference',{}).get('passed')),
                physical_initial_slice=slice_comparison(r,folder) if r.get('physical_reference',{}).get('passed') else None)
    write_json(folder/'reference_scope_audit.json',dict(
        definition='miss = count(mask AND method >= 0 AND reference < 0); extra reverses the signs. '
                   'Same-geometry full-state and initial XY slice counts are separate. '
                   'Physical counts require an independently accepted discrete reference; '
                   'its continuum accuracy is not certified. observed_center is not whole-footprint visibility.',
        cases=rows))
    examples=[name for name in ['burger_A01','burger_A09']
              if name in rows and rows[name]['physical_initial_slice'] is not None]
    # Partial and solver-only reproduction runs need not contain both pilots.
    if not examples:return rows
    fig,axs=plt.subplots(len(examples),2,figsize=(11,5*len(examples)),squeeze=False)
    for row,name in enumerate(examples):
        path=folder/(name+'.json');r=json.loads(path.read_text())
        with np.load(path.with_suffix('.npz')) as a:z={k:a[k] for k in a.files}
        scale=r['grid']['physical_length_per_model'];xs=z['x']*scale;ys=z['y']*scale
        focus=np.array(r['case']['focus']);half=1.8*r['grid']['roi_half_model']*scale
        W=z['W_start'];free=z['physical_clearance']>=0
        for col,(ref,label) in enumerate([(z['J_start'],'same detected rectangles'),(z['physical_start'],'physical obstacles')]):
            ax=axs[row,col]
            # Grey cells are excluded from the collision-free coverage check.
            classes=(ref<0).astype(int)+2*(W<0).astype(int)
            classes[~free]=4
            ax.pcolormesh(xs,ys,classes.T,cmap=ListedColormap(s.FILLS+['#e5e5e5']),
                          norm=BoundaryNorm(np.arange(-.5,5,1),5),shading='nearest')
            for field,color,style in [(W,s.METHOD,'-'),(ref,s.REFERENCE,'--')]:
                if field.min()<0<field.max():
                    ax.contour(xs,ys,field.T,levels=[0],colors=[color],linestyles=style,linewidths=1.7)
            for f in r['snapshot']['detected_faces']:
                ax.plot(*np.array([f['a'],f['b']]).T,color=s.DETECTED,lw=1.4)
            for b in r['case']['boxes']:
                ax.add_patch(Polygon(vertices(b['center'],*b['half'],b['yaw']),facecolor=s.PHYSICAL,zorder=6))
            ax.set(xlim=(focus[0]-half,focus[0]+half),ylim=(focus[1]-half,focus[1]+half),
                   aspect='equal',xlabel='world x (m)',ylabel='world y (m)')
            counts=rows[name]['physical_initial_slice']['updated']
            matched=rows[name]['same_geometry_full_state']
            detail=(f'full-state miss / extra = {matched["miss"]} / {matched["extra"]}' if col==0 else
                    f'physical-free slice miss = {counts["physical_free"]["miss"]}; rotated ROI miss = {counts["roi_physical_free"]["miss"]}')
            ax.set_title(f'{name.replace("burger_","Burger ")} | {label}\n{detail}',fontsize=10,color=s.INK)
    fig.suptitle('Same updated field W, different reference problems',fontsize=16,color=s.INK)
    fig.text(.5,.935,'Initial nearest heading/speed slices; corner detail. Grey = physical C-space collision region (excluded from free-space counts).',ha='center',fontsize=9)
    fig.text(.5,.055,'Physical-reference-only blue cells remain even though W matches the detected-rectangle reference.\n'
             'This does not identify geometry, terminal encoding, boundary and discretization contributions separately.',ha='center',fontsize=9)
    fig.legend(handles=[Line2D([],[],color=s.METHOD,label='Updated W'),Line2D([],[],color=s.REFERENCE,ls='--',label='Reference named in each panel'),
        Line2D([],[],color=s.DETECTED,label='Detected C-space boundary'),Patch(facecolor=s.FILLS[1],label='Reference only'),
        Patch(facecolor=s.FILLS[2],label='Method only'),Patch(facecolor=s.FILLS[3],label='Overlap')],
        loc='lower center',ncol=3,frameon=False,fontsize=9)
    fig.subplots_adjust(top=.88,bottom=.13,hspace=.32,wspace=.24)
    fig.savefig(folder/'reference_scope_audit.png',dpi=170);plt.close(fig)
    return rows


def summarize(folder):
    rows=[json.loads(p.read_text()) for p in sorted(folder.glob('*_A??.json'))]
    slice_rows={r['id']:v for r in rows if 'comparisons' in r
                for v in [slice_comparison(r,folder)] if v is not None}
    valid={r['id']:bool(r['physical_reference']['passed']) for r in rows if 'comparisons' in r}
    write_json(folder/'physical_free_slice_comparison.json',dict(definition='Raw diagnostic XY counts at nearest initial heading/speed; physical clearance >= 0; observed_center does not certify whole-footprint visibility. Unaccepted physical iterates are retained here only, excluded from accepted aggregates.',physical_reference_accepted=valid,cases=slice_rows))
    aggregate={}
    for robot in ['burger','qbot_forward']:
        rr=[r for r in rows if r['robot']==robot]
        if not rr:continue
        passed=[r for r in rr if 'comparisons' in r]
        if not passed:continue
        aggregate[robot]=dict(completed=len(rr),passed=sum(r['passed'] for r in rr),
            physical_reference_passed=sum(r['physical_reference']['passed'] for r in passed),
            physical_reference_completed=sum('upper' in r['physical_reference'] for r in passed),
            max_error=max(r['comparisons']['updated']['interior']['max_abs'] for r in passed),
            max_residual=max(r['joint_update']['residual_F'] for r in passed),
            max_reference_bracket=max(r['reference']['bracket_width'] for r in passed),
            max_physical_bracket=max((r['physical_reference']['bracket_width'] for r in passed if 'bracket_width' in r['physical_reference']),default=None),
            certificate_sweeps=[min(r['projection']['trace'][-1]['sweeps'] for r in passed),max(r['projection']['trace'][-1]['sweeps'] for r in passed)],
            certificate_seconds=[min(r['projection']['trace'][-1]['seconds'] for r in passed),max(r['projection']['trace'][-1]['seconds'] for r in passed)],
            min_seconds=[min(r['joint_update']['seconds'] for r in passed),max(r['joint_update']['seconds'] for r in passed)],
            signs={label:{metric:sum(r['comparisons'][label]['interior'][metric] for r in passed) for metric in ['miss','extra']} for label in ['raw','certified','updated']},
            physical_signs={label:{mask:{metric:sum(r['physical_reference']['signs'][label].get(mask,{}).get(metric,0) for r in passed if valid[r['id']]) for metric in ['samples','miss','extra']} for mask in ['interior','roi','observed_center','observed_center_roi']} for label in ['raw','updated']})
    for robot in aggregate:
        aggregate[robot]['physical_free_slice_signs']={label:{mask:{metric:sum(slice_rows[r['id']][label][mask][metric] for r in rows if r['robot']==robot and r['id'] in slice_rows and valid[r['id']]) for metric in ['samples','miss','extra','reference_negative']} for mask in ['physical_free','roi_physical_free','observed_center_physical_free','observed_center_roi_physical_free']} for label in ['raw','updated']}
        aggregate[robot]['physical_comparison_scope']='Only physical_reference.passed cases; discrete convergence is not continuum accuracy.'
    write_json(folder/'aggregate.json',aggregate)
    fig,axs=plt.subplots(2,2,figsize=(13,8))
    for row,robot in enumerate(['burger','qbot_forward']):
        rr=[r for r in rows if r['robot']==robot and 'comparisons' in r];x=np.arange(len(rr))
        if not rr:continue
        ax=axs[row,0]
        ax.semilogy(x,[max(r['comparisons']['updated']['interior']['max_abs'],1e-16) for r in rr],'o-',color=s.METHOD)
        ax.axhline(1e-8,color='gray',ls='--');ax.set_ylabel(f'{robot}: max value error');ax.set_title('Solver: same detected-geometry reference')
        ax=axs[row,1]
        for label,color in [('miss',s.REFERENCE),('extra',s.METHOD)]:
            ax.plot(x,[slice_rows[r['id']]['updated']['physical_free'][label] if valid[r['id']] else np.nan for r in rr],'o-',label=label,color=color)
        ax.set_title(f'Physical comparison: {sum(valid[r["id"]] for r in rr)}/{len(rr)} references accepted');ax.legend()
        if not any(valid[r['id']] for r in rr):ax.text(.5,.5,'WITHHELD: physical references not converged',transform=ax.transAxes,ha='center',fontsize=10)
        for ax in axs[row]:ax.set_xticks(x,[r['id'][-3:] for r in rr],rotation=60);ax.grid(alpha=.2)
    fig.tight_layout();fig.savefig(folder/'all_cases.png',dpi=170);plt.close(fig)
    return aggregate


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--out',type=Path,default=OUT);ap.add_argument('--cases',nargs='*');args=ap.parse_args()
    for p in sorted(args.out.glob('*_A??.json')):
        if args.cases and p.stem not in args.cases:continue
        if p.with_suffix('.npz').exists():render(p)
    print(json.dumps(summarize(args.out),indent=2))
    reference_scope_audit(args.out)

if __name__=='__main__':main()
