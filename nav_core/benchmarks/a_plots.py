"""Render the frozen scenarios before navigation. Paths are offline references."""
from pathlib import Path
import argparse

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Polygon, Patch
import numpy as np

from benchmarks.a_scenarios import axis, load, reference, load_profile, scene

INK, BLUE, GREEN, RED = '#15334a','#1c6eab','#00826e','#c34d31'


def draw(ax, case):
    for box in scene(case)['w'].boxes:
        mat=np.array([axis(box.yaw),axis(box.yaw+np.pi/2)])
        points=(np.array([[-1,-1],[1,-1],[1,1],[-1,1]])*box.half)@mat+box.center
        ax.add_patch(Polygon(points,color=INK))
    h=case['room_half']+.04
    ax.set(xlim=(-h,h),ylim=(-h,h),xticks=[],yticks=[],aspect='equal',facecolor='#f4f7fa')
    for s in ax.spines.values():
        s.set_visible(False)


def atlas(data,name,dest):
    fig,axes=plt.subplots(4,4,figsize=(11,12))
    fig.subplots_adjust(left=.045,right=.955,top=.887,bottom=.069,hspace=.29,wspace=.1)
    p=load_profile(name)
    robot='forward-only QBot' if p.model.n_state==4 else 'Burger'
    fig.text(.055,.954,robot+'   /   Experiment A',size=20,weight='bold',color=INK)
    fig.text(.055,.925,'12 concave corners and 4 controls    •    seed 46    •    '+('speed in m/s' if p.model.n_state==4 else 'distance to vertex in m'),color=INK)
    for ax,c in zip(axes.flat,[c for c in data['cases'] if c['robot']==name]):
        ref=reference(p,c,data['study'])
        assert np.isclose(c['reference_m'],ref.validate(c))
        path=[np.array(c['start'])]
        for j in c['reference']:
            for _ in range(10):
                path.append(p.model.step(path[-1],ref.actions[j],ref.dt/10))
        path=np.array(path)
        draw(ax,c)
        x=path[0]
        h=c['room_half']
        ax.plot(*path[:,:2].T,color=BLUE,lw=1.7)
        ax.plot(*x[:2],'o',color=RED,ms=6)
        ax.arrow(*x[:2],*(axis(x[2])*.22*h),color=RED,width=.012*h,head_width=.07*h,length_includes_head=True,zorder=5)
        ax.plot(*c['goal'],'*',color=GREEN,ms=12,mec='white',mew=.55)
        label=f"{c['angle_deg']:.0f}°" if c['world']=='L' else c['world'].title()
        val=f'v = {x[3]:.2f}' if len(x)==4 else f'd = {np.linalg.norm(x[:2]):.2f}'
        ax.set_title(f"{c['id'][-3:]}   {label}   {val}",fontsize=10,weight='bold',loc='left',color=INK)
    fig.legend(handles=[Patch(color=INK,label='Physical obstacle'),Line2D([],[],marker='>',color=RED,label='Start and heading'),
                        Line2D([],[],color=BLUE,label='Feasible reference'),Line2D([],[],color=GREEN,ls='',marker='*',ms=12,label='Goal')],
               loc='lower center',bbox_to_anchor=(.5,.013),ncol=4,frameon=False)
    fig.savefig(dest/f'experiment_a_{name}.png',dpi=150)
    plt.close(fig)


def values(data, folder, dest):
    """A06, the same near-right-angle slot for both robots. Middle heading slice."""
    fig, axes = plt.subplots(2, 3, figsize=(11, 8.4))
    fig.subplots_adjust(left=.083, right=.97, top=.84, bottom=.13, wspace=.17, hspace=.32)
    fig.text(.065, .942, 'A1   /   What changes at the corner?', color=INK, size=19, weight='bold')
    fig.text(.065, .902, 'A06   •   heading toward the vertex from the right   •   local coordinates in metres', color=INK)
    for row, name in enumerate(data['profiles']):
        case = next(c for c in data['cases'] if c['id'] == name+'_A06')
        with np.load(folder/'values'/(case['id']+'.npz')) as field:
            s, mask, direct = field['xy_m'], field['mask'], field['direct'][1]
            for col, key in enumerate(['primitive', 'repair', 'direct']):
                ax = axes[row, col]
                h = field[key][1]
                ax.contourf(s, s, np.where(mask, (h < 0).astype(int), 2),
                            levels=[-.5,.5,1.5,2.5], colors=['#e2f2f1','#e68c6a',INK])
                ax.contour(s, s, np.ma.masked_where(~mask, direct), levels=[0],
                           colors=['#7b2141'], linewidths=1.6, linestyles='--')
                if row == 0:
                    ax.set_title(['Primitive union', 'Fresh local update', 'Direct HJ'][col], color=INK, weight='bold', pad=10)
                if col == 0:
                    label = 'Burger' if row == 0 else 'forward-only QBot'
                    ax.set_ylabel(f"{label}   /   {case['angle_deg']:.1f}°", weight='bold', color=INK)
                ax.set_aspect('equal')
                ax.tick_params(labelsize=8, colors=INK)
                for spine in ax.spines.values():
                    spine.set_visible(False)
    fig.legend(handles=[Patch(color=INK, label='Placed rectangle'), Patch(color='#e68c6a',label='Negative value'),
                        Patch(color='#e2f2f1', label='Nonnegative value'),
                        Line2D([],[],color='#7b2141',ls='--',label='Direct HJ zero contour')],
               loc='lower center', bbox_to_anchor=(.5,.025), ncol=4, frameon=False)
    fig.savefig(dest/'experiment_a_values.png', dpi=155)
    plt.close(fig)


def outcomes(data, folder, dest):
    import json
    from matplotlib.colors import ListedColormap
    rows = json.loads((folder/'a2.json').read_text())['records']
    fig, axes = plt.subplots(1, 2, figsize=(12, 9))
    fig.subplots_adjust(left=.115, right=.98, top=.803, bottom=.104, wspace=.26)
    fig.text(.045,.949,'A2   /   All 288 navigation runs',weight='bold',size=20,color=INK)
    fig.text(.045,.91,'M0   nominal only       M4   primitive HJ-CBF       M5   HJ-CBF with delayed FIFO local update',color=INK,size=11)
    labels = ['A%02d'%(i+1) for i in range(12)] + ['A13  Wall','A14  Convex','A15  Corridor','A16  Gap']
    for ax, name in zip(axes, data['profiles']):
        lookup = {(r['id'],r['controller']):r for r in rows if r['robot']==name}
        methods = data['design']['methods']
        matrix = [[lookup[c['id'],ctrl][m]['status'] for ctrl in data['design']['controllers']
                   for m in methods] for c in data['cases'] if c['robot']==name]
        statuses = ['reached','collision','timeout']
        colors = ['#c9ede4','#f6b8a8','#fce8a8']
        ax.imshow([[statuses.index(s) for s in row] for row in matrix], cmap=ListedColormap(colors),
                  origin='upper', vmin=0, vmax=2, aspect='auto')
        for i, row in enumerate(matrix):
            for j, status in enumerate(row):
                ax.text(j,i,status[0].upper(),ha='center',va='center',color=INK,size=10)
        for j in (2.5,5.5):
            ax.axvline(j,color='white',lw=4)
        ax.axhline(11.5,color='white',lw=4)
        ax.set(xticks=range(9), xticklabels=methods*3, yticks=range(16), yticklabels=labels)
        ax.tick_params(length=0, pad=6, labelsize=9, colors=INK)
        ax.xaxis.tick_top()
        for x, label in zip([1,4,7],['Pursuit','Local MPPI','Geodesic MPPI']):
            ax.text(x,-1.32,label,ha='center',color=INK,weight='bold',size=10)
        ax.set_title('Burger' if name=='burger' else 'forward-only QBot', size=14, weight='bold', pad=37, color=INK)
        for spine in ax.spines.values():
            spine.set_visible(False)
    fig.legend(handles=[Patch(color=color, label=s[0].upper()+'   '+s) for color,s in zip(colors,statuses)],
               loc='lower center', bbox_to_anchor=(.5,.022), ncol=3, frameon=False)
    fig.savefig(dest/'experiment_a_outcomes.png', dpi=155)
    plt.close(fig)


def paths(data, folder, dest):
    """Same controller and slot in both panels. Mark the footprint at contact."""
    import json
    from matplotlib.patches import Circle
    fig, axes = plt.subplots(1, 2, figsize=(11.5, 6.6))
    fig.subplots_adjust(left=.055, right=.945, top=.79, bottom=.135, wspace=.09)
    fig.text(.055, .932, 'A06   /   Local MPPI with HJ-CBF', color=INK, size=19, weight='bold')
    fig.text(.055, .881, 'Robot centre paths in the physical map   •   dashed circles show the footprint at collision', color=INK)
    for ax, name in zip(axes, data['profiles']):
        p = load_profile(name)
        case = next(c for c in data['cases'] if c['id']==name+'_A06')
        draw(ax,case)
        for m, color, style in [('M5',GREEN,'-'), ('M4',RED,'--')]:
            trace=json.loads((folder/'local_mppi'/(case['id']+'_'+m+'.json')).read_text())
            xy = np.asarray(trace['trajectory'])[:,:2]
            ax.plot(*xy.T,ls=style,lw=3.5 if m=='M5' else 2,color=color)
            if m=='M4':
                ax.add_patch(Circle(xy[-1],p.footprint_radius,ls='--',fill=False,ec=RED,lw=1.6))
                ax.plot(*xy[-1],'x',ms=9,mew=2,color=RED)
        ax.plot(*case['start'][:2],'o',color=BLUE,ms=7)
        ax.plot(*case['goal'],'*',ms=15,color=GREEN,mec='white',mew=.7)
        ax.set_title('Burger   /   M5 reaches the goal' if name=='burger' else
                     'forward-only QBot   /   identical paths to collision', color=INK, weight='bold', pad=10)
    fig.legend(handles=[Patch(color=INK,label='Obstacle'),Line2D([],[],marker='o',ls='',color=BLUE,label='Start'),
                        Line2D([],[],marker='*',ls='',color=GREEN,ms=13,label='Goal'),
                        Line2D([],[],color=RED,ls='--',lw=2,label='M4'),
                        Line2D([],[],color=GREEN,lw=3.5,label='M5'),
                        Line2D([],[],marker='x',ls='',color=RED,label='Centre at contact')],
               loc='lower center',bbox_to_anchor=(.5,.035),ncol=6,frameon=False)
    fig.savefig(dest/'experiment_a_paths.png',dpi=155)
    plt.close(fig)


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('dest',type=Path)
    ap.add_argument('--results', type=Path, help='Also plot A1 slices and A2 outcomes')
    args=ap.parse_args()
    dest=args.dest
    dest.mkdir(exist_ok=True,parents=True)
    data=load()
    for name in data['profiles']:
        atlas(data,name,dest)
    if args.results:
        values(data, args.results, dest)
        outcomes(data, args.results, dest)
        paths(data, args.results, dest)
