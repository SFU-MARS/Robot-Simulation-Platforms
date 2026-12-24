"""Scientific figures and aggregate tables for single-rectangle validation."""
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Patch
from matplotlib.colors import ListedColormap
from matplotlib.lines import Line2D
import numpy as np
from scipy.spatial import cKDTree
import contourpy
from benchmarks import a1_plot_style as style
from benchmarks.a_theory_validation import write_json
from benchmarks.a_primitive_validation import OUT,metrics

LABEL={'burger':'Burger','qbot_forward':'Forward-only QBot'}

def read(name):return json.loads((OUT/(name+'.json')).read_text())
def contour_points(x,y,z):
    lines=contourpy.contour_generator(x=x,y=y,z=z.T).lines(0.)
    points=[]
    for line in lines:
        for a,b in zip(line[:-1],line[1:]):
            n=max(2,int(np.ceil(np.linalg.norm(b-a)/.002)))
            points.append(np.linspace(a,b,n))
    return np.vstack(points) if points else np.empty((0,2))

def zero_distance(a):
    p=contour_points(a['x'],a['y'],a['reuse']);q=contour_points(a['x'],a['y'],a['direct'])
    if not len(p) or not len(q):return None
    return float(max(cKDTree(q).query(p)[0].max(),cKDTree(p).query(q)[0].max()))

def overlay(ax,a,title):
    x,y=a['x'],a['y'];u,d=a['reuse'],a['direct'];L=float(a.get('length',1.));angle=float(a.get('angle',0.))
    ax.pcolormesh(x,y,((d<0).astype(int)+2*(u<0)).T,cmap=ListedColormap(style.FILLS),vmin=0,vmax=3,shading='nearest')
    ax.contour(x,y,u.T,[0],colors=[style.METHOD],linewidths=2.2)
    ax.contour(x,y,d.T,[0],colors=[style.REFERENCE],linestyles='--',linewidths=1.4)
    r=np.array([[-1,-1],[1,-1],[1,1],[-1,1]])*np.array([L/2,L/(2*np.sqrt(20))])
    c,s=np.cos(angle),np.sin(angle);r=r@np.array([[c,s],[-s,c]])
    ax.add_patch(Polygon(r,fill=False,edgecolor=style.DETECTED,lw=1))
    ax.set(title=title,xlabel='Model x',ylabel='Model y',aspect='equal');ax.grid(alpha=.2)

def save_overlay(fig,name):
    handles=[Line2D([],[],color=style.METHOD,lw=2,label='Primitive reuse: zero'),
             Line2D([],[],color=style.REFERENCE,ls='--',label='Direct solve: zero'),
             Line2D([],[],color=style.DETECTED,label='Terminal rectangle'),
             Patch(facecolor=style.FILLS[1],label='Direct negative only'),
             Patch(facecolor=style.FILLS[2],label='Reuse negative only'),
             Patch(facecolor=style.FILLS[3],label='Both negative')]
    fig.legend(handles=handles,loc='upper center',bbox_to_anchor=(.5,-.025),ncol=3,frameon=False,fontsize=9)
    fig.savefig(OUT/name,dpi=165,bbox_inches='tight',pad_inches=.12);plt.close(fig)

def main():
    OUT.mkdir(parents=True,exist_ok=True);summary=dict(p1={},p2={},p3_boundary={},p3_export={})
    fig,axs=plt.subplots(2,3,figsize=(12,8.5),constrained_layout=True)
    fig.set_constrained_layout_pads(h_pad=.15,w_pad=.05,hspace=.12,wspace=.08)
    for i,robot in enumerate(LABEL):
        d=read(robot+'_p1');summary['p1'][robot]=d
        with np.load(OUT/(robot+'_p1.npz')) as z:
            for j,L in enumerate([.4,1.,2.]):
                a=dict(x=z['x'],y=z['y'],reuse=z['reuse_'+str(L)],direct=z['direct_'+str(L)],length=L)
                overlay(axs[i,j],a,f"{LABEL[robot]}, L={L}\nmax error={d['lengths'][j]['comparison']['max_abs']:.2e}")
                axs[i,j].set(xlim=(-1.5,1.5),ylim=(-.5,1.6))
    fig.suptitle('P1 | Same-grid constant shift: local finite-horizon solve\nPurple: V0 - L/2; teal dashed: direct rectangle; orange: target rectangle',fontsize=12)
    save_overlay(fig,'primitive_shift.png')
    fig,axs=plt.subplots(2,2,figsize=(10,7),constrained_layout=True)
    ex,exs=plt.subplots(2,2,figsize=(10,7),constrained_layout=True)
    for i,robot in enumerate(LABEL):
        rows=[]
        for level in [0,1,2]:
            d=read(robot+'_p2_h'+str(level)+'_a37')
            with np.load(OUT/(robot+'_p2_h'+str(level)+'_a37.npz')) as z:
                d['zero_contour_distance']=zero_distance(z)
                if level in (0,2):overlay(exs[i,0 if level==0 else 1],z,f"{LABEL[robot]} | dx={d['grid']['dx']:.2f}, theta cells={d['grid']['shape'][-1]}")
                if level<2:
                    with np.load(OUT/(robot+'_p2_h2_a37.npz')) as fine:
                        d['direct_vs_finest']=metrics(z['common_direct'],fine['common_direct'])
            rows.append(d)
        summary['p2'][robot]=rows
        h=[r['grid']['dx'] for r in rows];color=style.REFERENCE if i==0 else style.DETECTED
        axs[0,0].loglog(h,[r['comparison']['max_abs'] for r in rows],'o-',color=color,label=LABEL[robot])
        axs[0,1].loglog(h,[r['zero_contour_distance'] for r in rows],'o-',color=color,label=LABEL[robot])
        axs[1,0].plot(h,[-r['ordering']['min_U_minus_J'] for r in rows],'o-',color=color,label=LABEL[robot])
        axs[1,1].plot(h,[100*r['ordering']['below_J_1e4']/r['ordering']['samples'] for r in rows],'o-',color=color,label=LABEL[robot])
    for ax in axs.flat:ax.invert_xaxis();ax.grid(alpha=.2);ax.legend(fontsize=8);ax.set_xlabel('Spatial dx (theta / speed refined jointly)')
    axs[0,0].set_title('37 deg | max reuse - direct discrepancy');axs[0,1].set_title('37 deg | slice contour distance (model units)')
    axs[1,0].set_title('Native ROI: max(J_stationary - capped U)');axs[1,1].set_title('Native ROI: U < J_stationary - 1e-4 (%)')
    fig.savefig(OUT/'rotation_refinement.png',dpi=165);plt.close(fig)
    ex.suptitle('P2 | 37 deg rotation, fixed L=1; heading=-53 deg\nPurple: rotated V0 reuse; teal dashed: direct rotated rectangle; no fallback',fontsize=12)
    save_overlay(ex,'rotation_examples.png')
    for robot in LABEL:
        summary['p3_boundary'][robot]=read(robot+'_p3_boundary')
        summary['p3_export'][robot]=read(robot+'_p3_export')
    d=summary['p3_boundary']['qbot_forward'];fig,axs=plt.subplots(2,2,figsize=(10,7),constrained_layout=True)
    with np.load(OUT/'qbot_forward_p3_boundary.npz') as z:
        for ax,row in zip(axs.flat,d['cases']):
            key=row['mode'];a=dict(x=z['x'],y=z['y'],reuse=z[key+'_reuse'],direct=z[key+'_direct'],length=1.)
            xy,speed=key.split('_')
            overlay(ax,a,f"XY: {xy}; speed: {speed}\nFull-grid max error={row['comparison']['max_abs']:.3g}")
            ax.set(xlim=(-1.2,1.2),ylim=(-.6,.6))
    fig.suptitle('P3 | Forward-only QBot: isolate boundary treatment\nV0 - 0.5 versus direct ell_L; T=1.6, v=0.5625, heading=-90 deg',fontsize=12)
    save_overlay(fig,'speed_boundary.png')
    write_json(OUT/'aggregate.json',summary)
    print('Wrote 4 figures and aggregate.json')
if __name__=='__main__':main()
