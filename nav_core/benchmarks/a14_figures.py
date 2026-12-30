"""Render the A1.4 proposal and the recorded QBot paths, without a simulator."""
from argparse import ArgumentParser
import json
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Polygon, Circle
from matplotlib.lines import Line2D

INK,TEAL,RED,BLUE = '#193650','#007766','#b64224','#275ead'


def graph(out):
    fig,ax = plt.subplots(figsize=(12,8.6))
    fig.subplots_adjust(0,0,1,1)
    ax.set(xlim=(0,12),ylim=(0,8.6))
    ax.axis('off')
    def node(x,y,w,h,title,detail,color=INK,fill='#f1f6fa'):
        ax.add_patch(FancyBboxPatch((x-w/2,y-h/2),w,h,boxstyle='round,pad=.025,rounding_size=.1',
                                    facecolor=fill,edgecolor=color,lw=1.25))
        ax.text(x,y+.15,title,weight='bold',fontsize=12,ha='center',va='center',color=color)
        ax.text(x,y-.16,detail,fontsize=10.5,ha='center',va='center',color=INK)
    def arrow(points,c=INK):
        x,y=zip(*points)
        ax.plot(x[:-1],y[:-1],color=c,lw=1.4)
        ax.annotate('',xy=points[-1],xytext=points[-2],
                    arrowprops=dict(arrowstyle='-|>',color=c,mutation_scale=14,lw=1.4,shrinkA=0))
    ax.text(.45,8.23,'A1.4    Proposed online loop',weight='bold',size=17,color=INK)
    ax.text(11.54,8.23,'10 Hz scan    /    20 Hz control',size=12,color=TEAL,ha='right')
    node(2,7.36,3,.86,'Scan + pose','timestamp and align')
    node(6,7.36,3.9,.86,'Immutable snapshot','occupancy, faces, terminal, version')
    node(10,7.36,3,.86,'State + goal','nominal and candidates')
    arrow([(3.54,7.36),(4,7.36)])
    node(6,6.02,5.6,.82,'Bind query to snapshot and intended execution time','state, successors, candidate order, deadline')
    arrow([(6,6.91),(6,6.46)])
    arrow([(10,6.91),(10,6.02),(8.84,6.02)])
    for x in (2.08,6,9.92):
        arrow([(6,5.59),(6,5.25),(x,5.25),(x,4.97)] if x!=6 else [(6,5.59),(6,4.97)])
    node(2.08,4.48,3.28,.90,'0 faces','check map and visibility')
    node(6,4.48,3.28,.90,'1 face   /   M6','pose transform + length shift',TEAL,'#e7f7ef')
    node(9.92,4.48,3.28,.90,'2+ faces   /   union','screen interactions and errors',TEAL,'#e7f7ef')
    node(9.92,3.12,3.28,.86,'Joint update if needed','expand or use full reference',BLUE,'#eef3ff')
    arrow([(9.92,4.0),(9.92,3.58)],BLUE)
    node(5.52,3.12,4.2,.86,'Decision with explicit status','pass, intervene, infeasible, unresolved')
    arrow([(8.23,3.12),(7.67,3.12)])
    arrow([(6,4),(6,3.58)])
    arrow([(2.08,4),(2.08,3.12),(3.38,3.12)])
    node(5.52,1.74,4.2,.86,'Validate before execution','snapshot, state, field age and deadline')
    arrow([(5.52,2.67),(5.52,2.20)])
    node(9.92,1.74,3.28,.86,'Unavailable or rejected','verified fallback or abort test',RED,'#fff0eb')
    arrow([(7.67,1.74),(8.24,1.74)],RED)
    node(5.52,.49,4.2,.78,'Apply command and log','measured motion feeds the next tick',TEAL,'#e7f7ef')
    arrow([(5.52,1.29),(5.52,.91)],TEAL)
    arrow([(3.37,.49),(.21,.49),(.21,7.36),(.47,7.36)],TEAL)
    ax.text(.6,1.66,'Feedback',color=TEAL,size=12,weight='bold')
    ax.text(.6,1.31,'pose + next scan',color=TEAL,size=11)
    fig.savefig(out/'online.png',dpi=155)
    plt.close(fig)


def paths(data,out):
    fig,axes = plt.subplots(1,2,figsize=(11.8,5.4))
    fig.subplots_adjust(left=.07,bottom=.19,right=.98,top=.87,wspace=.22)
    for ax,(name,case) in zip(axes,data.items()):
        for box in case['boxes']:
            t = box['yaw']
            xy = np.array([[-1,-1],[1,-1],[1,1],[-1,1]])*box['half']
            xy = xy@np.array([[np.cos(t),np.sin(t)],[-np.sin(t),np.cos(t)]])+box['center']
            ax.add_patch(Polygon(xy,color=INK))
        for points,col in [(case['path'],TEAL),(case['nominal']['path'],RED)]:
            x,y = np.array(points).T
            ax.plot(x,y,color=col,lw=2.2,ls='--' if col==RED else '-')
            ax.scatter(x[-1],y[-1],s=43,color=col,zorder=4)
            if ((col==RED and case['nominal']['outcome']=='collision')
                    or (col==TEAL and case['step']['outcome']=='infeasible')):
                ax.add_patch(Circle((x[-1],y[-1]),case['radius'],edgecolor=col,
                                    facecolor=col+'20',lw=1.5))
        ax.scatter(*case['goal'][:2],marker='*',s=175,c=BLUE,zorder=5)
        ax.scatter(*case['path'][0],s=50,marker='s',c=INK,zorder=6)
        ax.autoscale_view()
        ax.margins(.09)
        ax.set_aspect('equal',adjustable='datalim')
        ax.grid(alpha=.18)
        ax.spines[['top','right']].set_visible(False)
        ax.set(xlabel='x (m)',ylabel='y (m)')
        ax.set_title(name[-3:]+('    L corner' if name.endswith('04') else '    Corridor'),color=INK,
                     loc='left',weight='bold',size=14)
    fig.legend(handles=[Line2D([],[],color=RED,ls='--',label='Pursuit only'),
                        Line2D([],[],color=TEAL,label='Step filter'),
                        Line2D([],[],color=INK,marker='s',ls='',label='Start'),
                        Line2D([],[],color=BLUE,marker='*',ls='',markersize=12,label='Goal')],
               loc='lower center',ncol=4,frameon=False)
    fig.savefig(out/'qbot.png',dpi=160)
    plt.close(fig)


if __name__=='__main__':
    ap=ArgumentParser()
    ap.add_argument('--src',type=Path,required=True)
    ap.add_argument('--out',type=Path,required=True)
    args=ap.parse_args()
    args.out.mkdir(exist_ok=False,parents=True)
    graph(args.out)
    paths(json.loads(args.src.read_text())['cases'],args.out)
