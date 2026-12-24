"""A1 certificate gallery and a concrete distinction from leaking corners."""
import argparse,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap,SymLogNorm
from matplotlib.lines import Line2D
from matplotlib.patches import Polygon,Patch
from benchmarks import a1_plot_style as style
from benchmarks.plot_theory_cases import vertices
from benchmarks.a_theory_validation import write_json
from fast_brt.theory_reference import MonotoneReference

OUT=Path('benchmarks/results/experiment_a/a1_initializer_certificate')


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
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--witness-only',action='store_true');args=ap.parse_args()
    witness()
    if args.witness_only:return
    records=[]
    for p in sorted(OUT.glob('*_A*.json')):
        if p.name.endswith('_checkpoint.json'):continue
        r=json.loads(p.read_text())
        if 'comparisons' in r:plot_case(r);records.append(r)
    if records:aggregate(records)


if __name__=='__main__':main()
