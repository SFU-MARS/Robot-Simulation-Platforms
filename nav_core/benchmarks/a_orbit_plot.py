"""Visualize two last-turn opportunities on the original delayed A2 trajectories."""
import argparse
import json
from pathlib import Path

from benchmarks.a_plots import draw, INK, GREEN, RED, BLUE
from benchmarks.a_scenarios import load, load_profile

import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Patch
import numpy as np


def plot(root, dest):
    cases = {c['id']:c for c in load()['cases']}
    p = load_profile('burger')
    r = p.model.v / p.model.w_max
    rows = json.loads((root/'burger_audit/cases.json').read_text())
    fig, axes = plt.subplots(1,2,figsize=(11.5,6.7))
    fig.subplots_adjust(left=.055, right=.945, top=.78, bottom=.15, wspace=.1)
    fig.text(.055,.925,'Burger   /   A turn still available',size=20,weight='bold',color=INK)
    fig.text(.055,.88,'Last control tick with a collision-free full circle   •   Physical geometry, offline diagnostic',color=INK)
    for ax, (slot,ctrl) in zip(axes,[('A05','pursuit'),('A12','local_mppi')]):
        name = 'burger_'+slot
        row = next(q for q in rows if q['id']==name and q['controller']==ctrl)
        tr = json.loads((root/ctrl/(name+'_M5.json')).read_text())
        t = row['last_orbit_s']
        x,y,theta = tr['decisions'][round(t/p.ctrl_dt)]['state']
        draw(ax,cases[name])
        pos = np.array([x,y])
        centre = pos + np.sign(row['orbit_w'])*r*np.array([-np.sin(theta),np.cos(theta)])
        ax.add_patch(Circle(centre,r+p.footprint_radius,color=GREEN,alpha=.11,lw=0))
        ax.add_patch(Circle(centre,r+p.footprint_radius,fill=False,ec=GREEN,ls=':',lw=1.5))
        ax.add_patch(Circle(centre,r,fill=False,ec=GREEN,lw=2.2))
        path = np.array(tr['trajectory'])[:,:2]
        ax.plot(*path.T,color=RED,lw=2.5)
        ax.add_patch(Circle(path[-1],p.footprint_radius,fill=False,ec=RED,ls='--',lw=1.5))
        ax.plot(*path[-1],'x',color=RED,mew=2,ms=10)
        ax.plot(*pos,'o',color=BLUE,mec='white',ms=8)
        mid = (centre + path[-1]) / 2
        ax.set(xlim=mid[0]+np.array([-.45,.45]), ylim=mid[1]+np.array([-.45,.45]))
        label = 'Local MPPI' if ctrl=='local_mppi' else 'Pursuit'
        ax.set_title(f"{slot}   /   {label} at {t:.1f} s     •     {row['orbit_clearance_mm']:.1f} mm clearance",
                     size=11,weight='bold',color=INK,pad=10)
    handles = [Patch(color=INK,label='Obstacle'), Line2D([],[],color=RED,label='M5 path'),
               Line2D([],[],marker='o',ls='',color=BLUE,label='Decision'),
               Line2D([],[],color=GREEN,label='Full turn'), Patch(color=GREEN,alpha=.2,label='Swept disk'),
               Line2D([],[],ls='--',color=RED,label='Footprint at contact')]
    fig.legend(handles=handles,ncol=6,frameon=False,loc='lower center',bbox_to_anchor=(.5,.035))
    fig.savefig(dest,dpi=160)
    plt.close(fig)


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('root', type=Path)
    ap.add_argument('dest', type=Path)
    args=ap.parse_args()
    plot(args.root,args.dest)
