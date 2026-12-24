"""A1 certificate gallery and a concrete distinction from leaking corners."""
import argparse,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap,SymLogNorm,BoundaryNorm
from matplotlib.lines import Line2D
from matplotlib.patches import Polygon,Patch,Circle,Rectangle
from benchmarks import a1_plot_style as style
from benchmarks.plot_theory_cases import vertices
from benchmarks.a_theory_validation import write_json
from fast_brt.theory_reference import MonotoneReference

OUT=Path('benchmarks/results/experiment_a/a1_initializer_certificate')


def plot_overview(r):
    """Four-panel reader view; saved fields only, no PDE or record mutation."""
    from benchmarks.a_scenarios import scene,load_profile
    name=r['id'];case=r['case'];profile=load_profile(r['robot'])
    with np.load(OUT/(name+'.npz')) as archive:
        z={k:archive[k] for k in archive.files}
    scale=r['grid']['physical_length_per_model'];x=z['x']*scale;y=z['y']*scale
    start=np.asarray(case['start']);radius=profile.footprint_radius
    world=scene(case)['w'];X,Y=np.meshgrid(x,y,indexing='ij')
    region=(z['U_start']<0)|(z['B_start']<0)|(z['J_start']<0)
    region[[0,-1]]=False;region[:,[0,-1]]=False
    pts=[vertices(b['center'],*b['half'],b['yaw']) for b in case['boxes']]
    pts.extend(vertices(np.asarray(b['center'])*scale,b['half_length']*scale,
                        b['half_width']*scale,b['beta']) for b in r['rectangles'])
    if region.any():pts.append(np.column_stack([X[region],Y[region]]))
    pts=np.vstack(pts);pad=radius+.1*scale
    lo=pts.min(0)-pad;hi=pts.max(0)+pad;center=(lo+hi)/2;half=max(hi-lo)/2
    lo=np.maximum(center-half,[x[1],y[1]]);hi=np.minimum(center+half,[x[-2],y[-2]])
    # Geometry-only sampling is independent of the PDE reference field.
    gx,gy=np.linspace(lo[0],hi[0],401),np.linspace(lo[1],hi[1],401)
    xx,yy=np.meshgrid(gx,gy,indexing='ij')
    physical_clearance=(world.distance(np.column_stack([xx.ravel(),yy.ravel()]))-radius).reshape(xx.shape)
    fig,axs=plt.subplots(2,2,figsize=(13.5,12.6))
    fig.subplots_adjust(left=.065,right=.975,top=.855,bottom=.205,wspace=.19,hspace=.28)
    label='Burger' if r['robot']=='burger' else 'forward-only QBot'
    iv,it=map(int,z['start_indices']);speed=start[3] if len(start)==4 else profile.phys['v']
    slice_speed=z['speeds'][iv]*profile.units.length/profile.units.time
    stats=r['comparisons']['updated']['interior']
    fig.suptitle(f'{label} {name.rsplit("_",1)[-1]} | A1: ideal geometry + max/min update',
                 x=.065,ha='left',y=.98,fontsize=16,weight='bold',color=style.INK)
    fig.text(.065,.947,f'Initial state: ({start[0]:.3f}, {start[1]:.3f}) m | heading {np.rad2deg(start[2]):.1f} deg | speed {speed:.3f} m/s | radius {radius:.3f} m',fontsize=10.5)
    fig.text(.065,.922,f'BRT slice: nearest grid heading {np.rad2deg(z["theta"][it]):.1f} deg, speed {slice_speed:.3f} m/s. B-D share one world-coordinate Detail view.',fontsize=10)
    fig.text(.065,.896,f'Matched rectangle reference: max error {stats["max_abs"]:.2e}; full-state miss / extra {stats["miss"]} / {stats["extra"]}. Max certificate: {r["projection"]["certified"]}.',fontsize=10,color=style.INK)
    def setup(ax,title,detail=True):
        ax.set_title(title,loc='left',fontsize=12,weight='bold',color=style.INK)
        if detail:ax.set(xlim=(lo[0],hi[0]),ylim=(lo[1],hi[1]))
        else:ax.set(xlim=(-case['room_half'],case['room_half']),ylim=(-case['room_half'],case['room_half']))
        ax.set(aspect='equal',xlabel='world x (m)',ylabel='world y (m)')
        ax.tick_params(labelsize=9)
        for spine in ax.spines.values():spine.set_color(style.SPINE)
    def physical(ax):
        for b in world.boxes:
            ax.add_patch(Polygon(vertices(b.center,*b.half,b.yaw),facecolor=style.PHYSICAL,edgecolor=style.PHYSICAL,lw=.5,zorder=5))
    def robot(ax):
        ax.add_patch(Circle(start[:2],radius,fill=False,edgecolor=style.ROBOT,lw=1.5,zorder=10))
        ax.plot(*start[:2],'o',ms=3,color=style.ROBOT,zorder=11)
        ax.annotate('',xy=start[:2]+1.7*radius*np.array([np.cos(start[2]),np.sin(start[2])]),xytext=start[:2],arrowprops=dict(arrowstyle='-|>',color=style.ROBOT,lw=1.7),zorder=11)
    def placed(ax,fill=False):
        for b in r['rectangles']:
            ax.add_patch(Polygon(vertices(np.asarray(b['center'])*scale,b['half_length']*scale,b['half_width']*scale,b['beta']),
                facecolor=style.DETECTED if fill else 'none',edgecolor=style.DETECTED,alpha=.18 if fill else .65,lw=.7,zorder=6))
        for a,b,_ in case['faces']:ax.plot(*np.asarray([a,b]).T,color=style.DETECTED,lw=1.7,zorder=8)
    ax=axs[0,0];setup(ax,'A  Physical scene and initial robot state',False);physical(ax);robot(ax)
    ax.plot(*case['goal'],'*',color='#12846a',ms=12,zorder=9)
    ax.add_patch(Rectangle(lo,*(hi-lo),fill=False,ls='--',edgecolor='#333',lw=1.1,zorder=9))
    ax.text(lo[0],hi[1]+.02*case['room_half'],'Detail view (B-D)',fontsize=9)
    ax=axs[0,1];setup(ax,'B  C-space geometry and rectangle placement');physical(ax);placed(ax,True);robot(ax)
    if physical_clearance.min()<0<physical_clearance.max():
        ax.contour(gx,gy,physical_clearance.T,[0],colors=[style.CSPACE],linewidths=1.7,zorder=7)
    J=z['J_start']
    for ax,key,title in zip(axs[1],['U_start','W_start'],['C  Cached primitive union (terminal capped)','D  Complete max/min update']):
        setup(ax,title);field=z[key];classes=(J<0).astype(int)+2*(field<0).astype(int)
        ax.pcolormesh(x,y,classes.T,cmap=ListedColormap(style.FILLS),norm=BoundaryNorm([-.5,.5,1.5,2.5,3.5],4),shading='nearest',zorder=0)
        physical(ax);placed(ax);robot(ax)
        if field.min()<0<field.max():ax.contour(x,y,field.T,[0],colors=[style.METHOD],linewidths=2,zorder=8)
        if J.min()<0<J.max():ax.contour(x,y,J.T,[0],colors=[style.REFERENCE],linestyles='--',linewidths=1.6,zorder=9)
    fig.text(.065,.166,'Method: actual cached V0; ideal faces (NO detection); full-domain max certificate + complete min update; no online deadline.',fontsize=9)
    fig.text(.065,.143,'Dashed BRT reference: SAME represented rectangles / grid / operator / boundary. It is not the physical-obstacle BRT.',fontsize=9,color=style.INK)
    fig.text(.065,.120,'Physical geometry in A-B is context, not the PDE target. Certified B, worst-ordering slice and error heatmaps remain in the supplemental diagnostic.',fontsize=9)
    fig.legend(handles=[Patch(facecolor=style.PHYSICAL,label='Physical obstacles'),Line2D([],[],color=style.CSPACE,label='Physical C-space boundary (B)'),
        Line2D([],[],color=style.DETECTED,label='Ideal C-space faces (no detection)'),Patch(facecolor=style.DETECTED,alpha=.18,label='Represented rectangles (B)'),
        Line2D([],[],color=style.METHOD,label='Displayed method BRT boundary'),Line2D([],[],color=style.REFERENCE,ls='--',label='Matched rectangle-reference BRT'),
        Patch(facecolor=style.FILLS[1],label='Reference only'),Patch(facecolor=style.FILLS[2],label='Method only'),Patch(facecolor=style.FILLS[3],label='Overlap')],
        loc='lower center',bbox_to_anchor=(.5,.005),ncol=3,frameon=False,fontsize=8.5)
    fig.savefig(OUT/(name+'_overview.png'),dpi=170);plt.close(fig)


def witness():
    source=OUT.parent/'primitive_initializer_bound'
    r=json.loads((source/'burger_oblique37.json').read_text())
    z=np.load(source/'burger_oblique37.npz');x,y=z['x'],z['y'];U,J=z['U'],z['J']
    ia=tuple(r['witness']['index'][:2]);mask=(U>=0)&(J<0)
    assert mask.any()
    ib=np.unravel_index(np.argmax(np.where(mask,-J,-np.inf)),U.shape)
    # Independent diagnostic: the sign miss survives stationary single-face
    # solves, so finite single-face horizon is not its explanation here.
    with np.load(source/'burger_oblique37_full.npz') as full:ell=full['terminal']
    grid=r['grid'];op=MonotoneReference(ell.shape,grid['source_spacing'][0],grid['source_spacing'][1],
        np.array(grid['axes'][-1]),np.ones(1))
    X,Y=np.meshgrid(x,y,indexing='ij');single=[];single_stats=[]
    for (cx,cy),angle in [((0,0),0),((.4,.4),37)]:
        c,s=np.cos(np.deg2rad(angle)),np.sin(np.deg2rad(angle));xx,yy=X-cx,Y-cy
        plane=np.maximum(abs(c*xx+s*yy),np.sqrt(20)*abs(-s*xx+c*yy))-.5
        term=np.broadcast_to(plane[:,:,None,None],ell.shape).copy()
        term[[0,-1]]=ell[[0,-1]];term[:,[0,-1]]=ell[:,[0,-1]]
        field,stats=op.solve(term,term,mode='full_f',tol=1e-12,budget=12000)
        assert stats['converged'];single.append(field[:,:,0,r['witness']['index'][-1]]);single_stats.append(stats)
    stationary_union=np.minimum(single[0],single[1]);assert stationary_union[ib]>=0
    points=[(ia,'A: lower-order violation','*'),(ib,'B: sign miss','^')]
    fig,axes=plt.subplots(1,3,figsize=(15,5.8),constrained_layout=True)
    cat=(J<0).astype(int)+2*(U<0).astype(int)
    axes[0].pcolormesh(x,y,cat.T,cmap=ListedColormap(style.FILLS),vmin=0,vmax=3,shading='nearest')
    im=axes[1].pcolormesh(x,y,(U-J).T,cmap='RdBu_r',vmin=-.15,vmax=.15,shading='nearest')
    fig.colorbar(im,ax=axes[1],shrink=.7,label='U − J_h (clipped ±0.15)')
    for ax in axes[:2]:
        for center,angle in [((0,0),0),((.4,.4),37)]:
            ax.add_patch(Polygon(vertices(center,.5,.5/np.sqrt(20),np.deg2rad(angle)),
                                facecolor=style.PHYSICAL,edgecolor=style.PHYSICAL,alpha=.25))
        ax.contour(x,y,U.T,[0],colors=[style.METHOD],linewidths=1.8)
        ax.contour(x,y,J.T,[0],colors=[style.REFERENCE],linestyles='--',linewidths=1.3)
        for idx,label,marker in points:
            ax.plot(x[idx[0]],y[idx[1]],marker,color='black',ms=10)
            ax.annotate(label[0],(x[idx[0]],y[idx[1]]),xytext=(7,7),textcoords='offset points',weight='bold')
        ax.set(aspect='equal',xlabel="anchor x′ [model units]",ylabel="anchor y′ [model units]")
    axes[0].set_title('Same geometry and heading slice: θ = 36°')
    axes[1].set_title('Blue: U < J_h; red: U > J_h')
    ax=axes[2];ax.axis('off')
    aU=float(U[ia]);aD=float(z['D1'][ia]);aJ=float(J[ia]);bU=float(U[ib]);bJ=float(J[ib])
    ax.text(0,1,'A: initializer ordering fails',va='top',fontsize=13,weight='bold',color=style.METHOD)
    ax.text(0,.89,f"State: ({x[ia[0]]:.2f}, {y[ia[1]]:.2f}, 36°)\n"
        f"Cached V₁ = U   {aU:+.6f}\nV₁ direct             {aD:+.6f}\nJoint J_h             {aJ:+.6f}\n\n"
        f"V₁ direct − J_h = {aD-aJ:+.6f}\nCached V₁ − V₁ direct = {aU-aD:+.6f}\n"
        f"Total: U − J_h = {aU-aJ:+.6f}\nBoth values are negative: no sign miss here.",va='top',fontsize=10.5,linespacing=1.5)
    ax.text(0,.38,'B: union misses the joint negative set',va='top',fontsize=12,weight='bold',color=style.REFERENCE)
    ax.text(0,.28,f"State: ({x[ib[0]]:.2f}, {y[ib[1]]:.2f}, 36°)\n"
        f"U = {bU:+.6f} ≥ 0\nStationary min Vᵢ direct = {stationary_union[ib]:+.6f}\n"
        f"J_h = {bJ:+.6f} < 0\nRequires a downward joint update.",va='top',fontsize=10.5,linespacing=1.3)
    fig.suptitle('Burger 37° witness: a lower-order defect and a sign miss are different errors\n'
                 'Two represented rectangles; numerical J_h under the same grid/operator/boundary; no LiDAR',fontsize=12)
    fig.legend(handles=[Patch(facecolor=style.PHYSICAL,alpha=.25,label='Represented rectangles'),
        Line2D([],[],color=style.METHOD,label='Cached union U = 0'),
        Line2D([],[],color=style.REFERENCE,ls='--',label='Joint J_h = 0'),
        Patch(facecolor=style.FILLS[1],label='J_h negative only: sign miss'),
        Patch(facecolor=style.FILLS[3],label='Both negative')],loc='outside lower center',ncol=3,fontsize=9)
    OUT.mkdir(parents=True,exist_ok=True);fig.savefig(OUT/'ordering_vs_leaking.png',dpi=170);plt.close(fig)
    write_json(OUT/'witness.json',dict(source=str(source/'burger_oblique37.json'),
        ordering=dict(index=list(map(int,ia)),U=aU,V_direct=aD,J=aJ),
        sign_miss=dict(index=list(map(int,ib)),state=[float(x[ib[0]]),float(y[ib[1]]),float(z['theta'])],
            U=bU,J=bJ,stationary_single_values=[float(a[ib]) for a in single]),
        stationary_single_controls=single_stats))


def plot_case(r):
    name=r['id'];z=np.load(OUT/(name+'.npz'));scale=r['grid']['physical_length_per_model']
    x,y=z['x']*scale,z['y']*scale
    label='Burger' if r['robot']=='burger' else 'Forward-only QBot'
    fig,axes=plt.subplots(2,4,figsize=(16,8.7),constrained_layout=True)
    for row,suffix in enumerate(['start','witness']):
        J=z['J_'+suffix];idx=z['start_indices'] if row==0 else z['witness_indices'][2:]
        iv,it=map(int,idx);theta=float(z['theta'][it]);v=float(z['speeds'][iv])
        for col,key in enumerate(['U','B','W','error']):
            ax=axes[row,col];field=z[('W' if key=='error' else key)+'_'+suffix]
            if col<3:
                cat=(J<0).astype(int)+2*(field<0).astype(int)
                ax.pcolormesh(x,y,cat.T,cmap=ListedColormap(style.FILLS),vmin=0,vmax=3,shading='nearest')
                ax.contour(x,y,field.T,[0],colors=[style.METHOD],linewidths=1.4)
                ax.contour(x,y,J.T,[0],colors=[style.REFERENCE],linestyles='--',linewidths=1)
                for rect in r['rectangles']:
                    ax.add_patch(Polygon(vertices(np.array(rect['center'])*scale,rect['half_length']*scale,
                        rect['half_width']*scale,rect['beta']),facecolor=style.PHYSICAL,edgecolor=style.PHYSICAL,alpha=.2))
                for a,b,_ in r['case']['faces']:ax.plot(*np.array([a,b]).T,color=style.DETECTED,lw=1)
                # Show complete represented/BRT region on the same scale in all three panels.
                X,Y=np.meshgrid(x,y,indexing='ij');negative=(z['U_'+suffix]<0)|(z['B_'+suffix]<0)|(J<0)
                if negative.any():
                    pts=np.column_stack([X[negative],Y[negative]])
                    lo=pts.min(0)-.15*scale;hi=pts.max(0)+.15*scale;mid=(lo+hi)/2;half=max(hi-lo)/2
                    ax.set_xlim(mid[0]-half,mid[0]+half);ax.set_ylim(mid[1]-half,mid[1]+half)
            else:
                err=field-J;lim=max(float(abs(err).max()),1e-14)
                im=ax.pcolormesh(x,y,err.T,cmap='RdBu_r',norm=SymLogNorm(linthresh=1e-13,vmin=-lim,vmax=lim),shading='nearest')
                fig.colorbar(im,ax=ax,shrink=.8,label='W − J_h (model value, symlog)')
            if row==1:
                ix,iy=map(int,z['witness_indices'][:2]);ax.plot(x[ix],y[iy],'*',color='black',ms=8)
            ax.set(aspect='equal',xlabel='World x [m]',ylabel='World y [m]')
            ax.set_title(['Raw cached union U','After upward certificate B','After descending update W','Final error: complete XY domain'][col]+
                         f'\nθ={np.rad2deg(theta):.1f}°, v={v:.3g} model units',fontsize=9)
    err=r['comparisons']['updated']['interior'];cert=r['projection']['trace'][-1]
    fig.suptitle(f"{label} {name.rsplit('_',1)[-1]} | actual V₀ → max + certificate → min update\n"
                 f"Full interior: certificate violations={cert['violating_nodes']}, max error={err['max_abs']:.3g}, "
                 f"miss/extra={err['miss']}/{err['extra']} | top: initial-state slice; bottom: worst initial deficit slice",fontsize=11)
    fig.legend(handles=[Line2D([],[],color=style.DETECTED,label='Ideal C-space faces (no detection)'),
        Patch(facecolor=style.PHYSICAL,alpha=.2,label='Represented rectangles'),
        Line2D([],[],color=style.METHOD,label='Displayed field = 0'),
        Line2D([],[],color=style.REFERENCE,ls='--',label='Matched joint J_h = 0'),
        Patch(facecolor=style.FILLS[1],label='Reference negative only (miss)'),
        Patch(facecolor=style.FILLS[2],label='Method negative only (extra)')],loc='outside lower center',ncol=3,fontsize=8)
    fig.savefig(OUT/(name+'.png'),dpi=150);plt.close(fig)


def aggregate(records):
    groups={}
    for robot in ['burger','qbot_forward']:
        rows=[r for r in records if r['robot']==robot]
        if not rows:continue
        groups[robot]=dict(cases=len(rows),passed=sum(r['passed'] for r in rows),
            certificates=sum(r['projection']['certified'] for r in rows),
            max_initial_lower_gap=max(-r['comparisons']['raw']['interior']['min_difference'] for r in rows),
            max_final_error=max(r['comparisons']['updated']['interior']['max_abs'] for r in rows),
            max_bracket=max(r['reference']['bracket_width'] for r in rows),
            max_full_residual=max(r['joint_update']['residual_F'] for r in rows),
            final_miss=sum(r['comparisons']['updated']['interior']['miss'] for r in rows),
            final_extra=sum(r['comparisons']['updated']['interior']['extra'] for r in rows),
            max_sign_disagreement_reference_abs=max(r['comparisons']['updated']['interior']['sign_disagreement_reference_abs_max'] for r in rows),
            stage_sign_counts={stage:dict(miss=sum(r['comparisons'][stage]['interior']['miss'] for r in rows),
                extra=sum(r['comparisons'][stage]['interior']['extra'] for r in rows)) for stage in ['raw','certified','updated']},
            max_roi_final_error=max(r['comparisons']['updated']['roi']['max_abs'] for r in rows),
            projection_sweeps=[min(r['projection']['trace'][-1]['sweeps'] for r in rows),max(r['projection']['trace'][-1]['sweeps'] for r in rows)],
            projection_seconds=[min(r['projection']['trace'][-1]['seconds'] for r in rows),max(r['projection']['trace'][-1]['seconds'] for r in rows)])
    write_json(OUT/'aggregate.json',dict(groups=groups))
    fig,axes=plt.subplots(2,2,figsize=(13,7),constrained_layout=True)
    for row,robot in enumerate(['burger','qbot_forward']):
        rows=[r for r in records if r['robot']==robot];x=np.arange(len(rows))
        for label,color in [('raw',style.METHOD),('certified',style.DETECTED),('updated',style.REFERENCE)]:
            axes[row,0].plot(x,[max(r['comparisons'][label]['interior']['max_abs'],1e-16) for r in rows], 'o-',label=label,color=color,ms=3)
        axes[row,0].set_yscale('log');axes[row,0].set_ylabel('Full-interior max |value − J_h|')
        axes[row,1].bar(x,[r['projection']['trace'][-1]['sweeps'] for r in rows],color=style.METHOD)
        axes[row,1].set_ylabel('Full upward sweeps to strict certificate')
        for ax in axes[row]:
            ax.set_xticks(x,[r['id'].rsplit('_',1)[-1] for r in rows],rotation=60)
            ax.set_title('Burger' if robot=='burger' else 'Forward-only QBot');ax.grid(axis='y',alpha=.2)
    axes[0,0].legend();fig.suptitle('A1 frozen represented geometry: actual cached V₀, complete grid, common operator/boundary\n'
        'An ordered initializer need not equal J_h; subsequent descending updates remove the remaining gap.',fontsize=12)
    fig.savefig(OUT/'all_cases.png',dpi=170);plt.close(fig)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    group=ap.add_mutually_exclusive_group()
    group.add_argument('--witness-only',action='store_true')
    group.add_argument('--overview-only',action='store_true',help='Render four-panel overviews from saved fields; do not solve PDEs or rewrite records')
    args=ap.parse_args()
    if not args.overview_only:
        witness()
        if args.witness_only:return
    records=[]
    for p in sorted(OUT.glob('*_A*.json')):
        if p.name.endswith('_checkpoint.json'):continue
        r=json.loads(p.read_text())
        if 'comparisons' in r:
            plot_overview(r)
            if not args.overview_only:plot_case(r)
            records.append(r)
    if records and not args.overview_only:aggregate(records)


if __name__=='__main__':main()
