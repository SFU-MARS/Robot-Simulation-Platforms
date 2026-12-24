"""Shared A1 colors for independent-axis and production-boundary checks."""
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.lines import Line2D
import numpy as np
from benchmarks import a1_plot_style as s
from benchmarks.plot_theory_cases import vertices
AXIS=Path('benchmarks/results/experiment_a/primitive_axis_refinement')
PROD=Path('benchmarks/results/experiment_a/production_boundary')

def refinement():
    rows=json.loads((AXIS/'summary.json').read_text())['cases']
    fig,axs=plt.subplots(2,2,figsize=(11,7.5));fig.subplots_adjust(bottom=.15,top=.87,hspace=.42,wspace=.28)
    for i,r in enumerate(('burger','qbot_forward')):
        for j,kind in enumerate(('theta','xy')):
            use=[d for d in rows if d['robot']==r and (d['dx']==.1 if j==0 else d['nt']==48)]
            use=sorted(use,key=lambda d:d['nt'] if j==0 else -d['dx'])
            x=np.arange(len(use));ax=axs[i,j]
            for key,label,color,ls in [('comparison','Paired-grid direct',s.METHOD,'-'),('against_fixed_fine_direct','Fixed fine direct',s.REFERENCE,'--')]:
                ax.plot(x,[d[key]['mean_abs'] for d in use],marker='o',color=color,ls=ls,label=label)
            ax.set_xticks(x,[str(d['nt'] if j==0 else d['dx']) for d in use]);ax.set_xlabel('Number of theta nodes (dx=0.1)' if j==0 else 'XY spacing (theta=48)')
            ax.set_ylabel('Mean absolute value discrepancy');ax.grid(alpha=.2)
            ax.set_title(('Burger' if i==0 else 'Forward-only QBot')+' | '+kind+' refinement',fontsize=11)
    fig.suptitle('37-degree rectangle | Separate XY and theta refinement',fontsize=15)
    fig.legend(*axs[0,0].get_legend_handles_labels(),loc='lower center',ncol=2,frameon=False)
    fig.savefig(AXIS/'axis_refinement.png',dpi=160);plt.close(fig)
    fig,axs=plt.subplots(2,3,figsize=(13,9.3));fig.subplots_adjust(bottom=.13,top=.87,hspace=.42,wspace=.18)
    for i,r in enumerate(('burger','qbot_forward')):
        for j,(dx,nt) in enumerate(((.1,48),(.1,96),(.05,48))):
            z=np.load(AXIS/f'{r}_dx{dx}_nt{nt}.npz');u,d=z['reuse_slice'],z['direct_slice'];ax=axs[i,j]
            ax.pcolormesh(z['x'],z['y'],((d<0).astype(int)+2*(u<0)).T,cmap=ListedColormap(s.FILLS),vmin=0,vmax=3,shading='nearest')
            for a,c,ls in [(u,s.METHOD,'-'),(d,s.REFERENCE,'--')]:ax.contour(z['x'],z['y'],a.T,[0],colors=[c],linestyles=ls,linewidths=1.6)
            v=vertices((0,0),.5,.5/np.sqrt(20),np.deg2rad(37));ax.plot(*np.vstack([v,v[0]]).T,color=s.DETECTED,lw=1.4)
            ax.set(title=f'{"Burger" if i==0 else "Forward-only QBot"}\ndx={dx}, theta={nt}',xlabel='World x (model units)',ylabel='World y (model units)',aspect='equal');ax.grid(alpha=.15)
    fig.suptitle('Fixed world slice: heading=-53 deg; QBot v=0.5625\nPaired-grid finite-horizon fields, not continuum ground truth',fontsize=13)
    fig.legend(handles=[Line2D([],[],color=s.METHOD,label='Transported V0 - L/2'),Line2D([],[],color=s.REFERENCE,ls='--',label='Same-grid direct rectangle'),Line2D([],[],color=s.DETECTED,label='Rectangle boundary')],loc='lower center',ncol=3,frameon=False)
    fig.savefig(AXIS/'axis_contours.png',dpi=160);plt.close(fig)

def production():
    for name in ['burger_A09','burger_A15','qbot_forward_A04','qbot_forward_A15']:
        path=PROD/(name+'.json')
        if not path.exists():continue
        d=json.loads(path.read_text());z=np.load(PROD/(name+'.npz'));modes=[c['mode'] for c in d['cases']]
        fig,axs=plt.subplots(1,len(modes),figsize=(6.3*len(modes),6.3),squeeze=False);fig.subplots_adjust(bottom=.2,top=.8,wspace=.22)
        scale=d['grid']['physical_length_per_model'];x,y=z['x']*scale,z['y']*scale
        for ax,mode,row in zip(axs.flat,modes,d['cases']):
            u,j=z[mode+'_reuse'],z[mode+'_cold'];ax.pcolormesh(x,y,((j<0).astype(int)+2*(u<0)).T,cmap=ListedColormap(s.FILLS),vmin=0,vmax=3,shading='nearest')
            for a,c,ls in [(u,s.METHOD,'-'),(j,s.REFERENCE,'--')]:
                if a.min()<0<a.max():ax.contour(x,y,a.T,[0],colors=[c],linestyles=ls,linewidths=1.7)
            for rr in d['rectangles']:
                v=vertices(np.array(rr['center'])*scale,rr['half_length']*scale,rr['half_width']*scale,rr['beta']);ax.plot(*np.vstack([v,v[0]]).T,color=s.DETECTED,lw=1.2)
            support=(u<0)|(j<0);xx,yy=np.meshgrid(x,y,indexing='ij')
            if support.any():
                lo=np.array([xx[support].min(),yy[support].min()]);hi=np.array([xx[support].max(),yy[support].max()]);mid=(lo+hi)/2;span=max(hi-lo)+.16;ax.set_xlim(mid[0]-span/2,mid[0]+span/2);ax.set_ylim(mid[1]-span/2,mid[1]+span/2)
            ax.set(title=mode+' speed operator' if len(modes)>1 else 'Burger control (no speed axis)',xlabel='World x (m)',ylabel='World y (m)',aspect='equal');ax.grid(alpha=.15)
            miss=int(((u>=0)&(j<0)).sum());extra=int(((u<0)&(j>=0)).sum())
            ax.text(.02,.98,f'Slice miss / extra: {miss} / {extra}\nFull-domain rF(reuse): {row["residuals"]["reuse"]["full_F"]:.3g}',transform=ax.transAxes,va='top',fontsize=9,bbox=dict(facecolor='white',alpha=.9,edgecolor='none'))
        label=name.replace('qbot_forward','Forward-only QBot').replace('burger','Burger')
        fig.suptitle(f'{label} | Actual V0 + complete-domain update\nNative heading={np.rad2deg(z["theta"]):.1f} deg; model speed={z["speed"]:.3f}',fontsize=13)
        fig.legend(handles=[Line2D([],[],color=s.METHOD,label='Updated actual V0 initializer'),Line2D([],[],color=s.REFERENCE,ls='--',label='Terminal-start production baseline'),Line2D([],[],color=s.DETECTED,label='Represented rectangles')],loc='lower center',ncol=1,frameon=False,fontsize=9)
        fig.savefig(PROD/(name+'.png'),dpi=160);plt.close(fig)
if __name__=='__main__':refinement();production()
