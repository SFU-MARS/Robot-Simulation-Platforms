"""Visualize the archived A16 reference audit without modifying old figures."""
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch, Polygon
from benchmarks.a16_reference_audit import OUT, CACHE
from benchmarks.a1_gallery import vertices
from benchmarks.a_scenarios import load
from benchmarks import a1_plot_style as s


def main():
    labels=['legacy','constrained','theta60','speed21','xy_half']
    titles=['Archived kernel | XY 8 cm','Corrected speed boundary | XY 8 cm',
            'Heading nodes: 30 to 60 | XY 8 cm','Speed nodes: 11 to 21 | XY 8 cm',
            'Spatial spacing: 8 to 4 cm']
    records=[json.loads((OUT/('audit_'+name+'.json')).read_text()) for name in labels]
    time_control=json.loads((OUT/'audit_time_fine.json').read_text())
    witness=json.loads((OUT/'qbot_forward_A16.json').read_text())
    case=next(c for c in load()['cases'] if c['id']=='qbot_forward_A16')
    state=np.array(witness['state_xy_theta_v']);direction=np.array([np.cos(state[2]),np.sin(state[2])])
    path=state[:2]+np.linspace(0,1.45,150)[:,None]*direction
    fig,axs=plt.subplots(2,3,figsize=(15,10))
    fig.subplots_adjust(left=.055,right=.98,bottom=.19,top=.86,wspace=.27,hspace=.35)
    fig.suptitle('forward-only QBot A16 | Physical numerical reference audit',fontsize=18,weight='bold',y=.975)
    fig.text(.055,.935,'Same physical geometry, domain, query state and T = 3.22382 s. Blue means computed value < 0, not certified physical unsafety.',fontsize=11)
    fig.text(.055,.903,'Except for the legacy replay, all variants use the corrected speed boundary. Each axis refinement is separate.',fontsize=10)
    for ax,label,title,r in zip(axs.flat,labels,titles,records):
        with np.load(CACHE/(label+'.npz')) as z:
            xs,ys,field,clear=z['xs'],z['ys'],z['field'],z['clearance']
        ax.contourf(xs,ys,(field<0).astype(int),levels=[-.5,.5,1.5],colors=['white',s.FILLS[1]])
        ax.contour(xs,ys,field,levels=[0],colors=[s.REFERENCE],linestyles='--',linewidths=1.4)
        ax.contour(xs,ys,clear,levels=[0],colors=[s.CSPACE],linewidths=1)
        for b in case['boxes']:
            ax.add_patch(Polygon(vertices(b['center'],*b['half'],b['yaw']),facecolor=s.PHYSICAL,edgecolor=s.PHYSICAL,zorder=3))
        ax.plot(*path.T,color='#158054',lw=1.6,zorder=4)
        ax.plot(*state[:2],'o',color=s.ROBOT,ms=5,zorder=5)
        ax.set(xlim=(-.95,.95),ylim=(-.95,.95),aspect='equal',xlabel='world x (m)',ylabel='world y (m)')
        ax.set_title(title+'\n'+f'Value at red state = {r["query_value"]:+.6f}',fontsize=10)
    ax=axs.flat[-1];values=[r['query_value'] for r in records]+[time_control['query_value']]
    ax.bar(np.arange(len(values)),values,color=[s.REFERENCE]*len(values))
    ax.axhline(0,color='#555',lw=1)
    bound=witness['continuous_value_lower_bound_model']
    ax.axhline(bound,color='#158054',ls='--',label=f'Continuous value lower bound: {bound:.5f}')
    ax.set_xticks(np.arange(len(values)),['legacy','speed\nboundary','theta60','speed21','XY4cm','dt only'],fontsize=8)
    ax.set(title='Independent straight-control witness',ylabel='value (model units)',ylim=(min(values)-.01,bound+.012))
    ax.legend(fontsize=8,loc='upper center');ax.grid(axis='y',alpha=.2)
    fig.legend(handles=[Patch(facecolor=s.FILLS[1],label='Computed negative-value region'),
        Line2D([],[],color=s.REFERENCE,ls='--',label='Computed zero contour'),
        Patch(facecolor=s.PHYSICAL,label='Physical obstacles'),
        Line2D([],[],color=s.CSPACE,label='Physical C-space obstacle boundary'),
        Line2D([],[],color='#158054',label='Safe straight trajectory'),
        Line2D([],[],color=s.ROBOT,marker='o',ls='',label='Identical test state')],
        loc='lower center',bbox_to_anchor=(.5,.045),ncol=2,frameon=False,fontsize=10)
    fig.text(.055,.02,'A positive refined value at one witness does not certify the full contour or establish grid convergence. Historical artifacts are preserved.',fontsize=9)
    fig.savefig(OUT/'reference_audit.png',dpi=170);plt.close(fig)


if __name__=='__main__':main()
