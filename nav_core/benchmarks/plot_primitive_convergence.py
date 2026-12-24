"""Convergence and witness plots for actual-V0 ordering controls."""
from pathlib import Path
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

OUT=Path('benchmarks/results/experiment_a/primitive_convergence')
CASES=['single_L1.0','parallel','orthogonal','oblique37']
ROBOTS=['burger','qbot_forward']


def precision_witness(r):
    w=r['witness']; q=w['canonical_state']
    ell0=max(abs(q[0]),np.sqrt(20)*abs(q[1]))
    source_query=w['winning_primitive_value']+r['geometry'][w['winner']][2]/2
    rounded=float(np.float32(ell0))
    return dict(canonical_terminal=ell0,float32_terminal=rounded,
        queried_source_value=source_query,terminal_roundoff=rounded-ell0,
        at_source_node=bool(max(abs(np.array(w['off_node_fraction'])))<1e-9),
        matches_quantized_terminal=abs(source_query-rounded)<1e-12)


def main():
    records=[]
    for path in sorted(OUT.glob('*.json')):
        r=json.loads(path.read_text())
        if isinstance(r,dict) and 'ordering_control' in r:records.append(r)
    (OUT/'summary.json').write_text(json.dumps([dict(robot=r['robot'],name=r['name'],lift=r['lift'],
        bracket=r['reference_bracket_width'],raw=r['raw']['trace'][-1],ordered=r['ordering_control']['trace'][-1],
        witness=r['witness'],precision_witness=precision_witness(r)) for r in records],indent=2)+'\n')
    lookup={(r['robot'],r['name']):r for r in records}
    if not all((robot,name) in lookup for robot in ROBOTS for name in CASES):return
    for metric, filename, title in [
        ('max_error_to_upper','convergence.png','Complete-domain error to the cold upper reference'),
        ('full_F_residual','full_residual.png','Full-F residual: queue exhaustion / G stationarity is insufficient')]:
        fig,axes=plt.subplots(2,4,figsize=(16,7.8),constrained_layout=True)
        for row,robot in enumerate(ROBOTS):
            for col,name in enumerate(CASES):
                ax=axes[row,col];r=lookup[robot,name]
                for key,color in [('raw','#8d329e'),('ordering_control','#186a86')]:
                    trace=r[key]['trace'];x=[t['sweeps'] for t in trace];y=[max(t[metric],1e-16) for t in trace]
                    ax.plot(x,y,'o-',color=color,markersize=3)
                if metric=='max_error_to_upper':ax.axhline(max(r['reference_bracket_width'],1e-16),ls=':',color='#777777')
                ax.set_xscale('symlog',linthresh=1);ax.set_yscale('log');ax.set_ylim(3e-16,10)
                ax.set_xlim(0,1.15*max(r[key]['trace'][-1]['sweeps'] for key in ['raw','ordering_control']))
                ax.grid(alpha=.2);ax.set_xlabel('Actual full-grid sweeps')
                ax.set_title(('Burger' if row==0 else 'Forward-only QBot')+' | '+name.replace('_',' '),fontsize=10)
                ax.text(.03,.05,f"δ_ref={r['lift']:.3g}",transform=ax.transAxes,fontsize=9)
                if col==0:ax.set_ylabel('Full-interior maximum [model value]')
        handles=[Line2D([0],[0],color='#8d329e',marker='o',label='Actual cached union, unchanged'),
            Line2D([0],[0],color='#186a86',marker='o',label='Same union + reference-assisted scalar lift (diagnostic only)')]
        if metric=='max_error_to_upper':handles.append(Line2D([0],[0],color='#777777',ls=':',label='Upper/lower reference bracket width'))
        fig.legend(handles=handles,loc='outside lower center',ncol=1,fontsize=9)
        fig.suptitle(title+'\nIdentical geometry, operator, boundary, native V₀ axes; all interior state nodes updated',fontsize=12)
        fig.savefig(OUT/filename,dpi=170);plt.close(fig)
    fig,axes=plt.subplots(2,3,figsize=(13,8),constrained_layout=True)
    for row,robot in enumerate(ROBOTS):
        z=np.load(OUT/(robot+'_oblique37.npz'));r=lookup[robot,'oblique37']
        for col,key in enumerate(['U','raw_final','ordered_final']):
            ax=axes[row,col];err=z[key]-z['reference']
            im=ax.pcolormesh(z['x'],z['y'],err.T,shading='nearest',cmap='RdBu_r',vmin=-.15,vmax=.15)
            ax.plot(*r['witness']['local_state'][:2],marker='*',color='black',markersize=10)
            ax.set_aspect('equal');ax.set_xlabel("anchor x′ [model units]");ax.set_ylabel("anchor y′ [model units]")
            ax.set_title(('Burger' if row==0 else 'Forward-only QBot')+' | '+['initial cached union','raw union after G','ordering control after G'][col],fontsize=10)
        axes[row,2].text(.03,.03,f"Full-domain error={r['ordering_control']['trace'][-1]['max_error_to_upper']:.3g}",transform=axes[row,2].transAxes,fontsize=9)
    fig.colorbar(im,ax=axes,label='Value − numerical reference; blue = lower-order violation; clipped ±0.15')
    fig.suptitle('37° pair: initializer ordering controls the attainable descending-update limit\nScalar lift uses a reference; this is a theorem diagnostic, not an online algorithm',fontsize=12)
    fig.savefig(OUT/'oblique_control.png',dpi=170);plt.close(fig)


if __name__=='__main__':main()
