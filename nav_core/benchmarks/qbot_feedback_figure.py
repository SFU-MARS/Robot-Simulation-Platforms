"""Plot the end of QBot 058 and the paired MPPI control history for 022."""
import argparse
import json
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon
import numpy as np

from experiments.filter_batch import worlds
from nav_core.robots import load_profile


def routes(old, new, out):
    profile = load_profile('qbot')
    maps = worlds(profile)
    cases = json.loads((old/'scenarios.json').read_text())['cases']
    fig, axes = plt.subplots(1, 2, figsize=(10,5.5))
    for ax,i in zip(axes, [22,58]):
        case = cases[i]
        world = maps[case['world']]['w']
        for box in world.boxes:
            c, s = np.cos(box.yaw), np.sin(box.yaw)
            corners = np.array([[-1,-1],[1,-1],[1,1],[-1,1]])*box.half
            pts = corners @ np.array([[c,s],[-s,c]]) + box.center
            ax.add_patch(Polygon(pts, color='#b3bec9', linewidth=0))
        file = case['id']+'_M5.json'
        for root,label,color,ls in [(new/'D','D   last executed','#007c77','-'),
                                    (old/'trajectories','A   shifted plan','#c15130','--')]:
            xy = np.array(json.loads((root/file).read_text())['trajectory'])[:,:2]
            ax.plot(*xy.T, ls, lw=2, color=color, label=label, zorder=3)
            if root == old/'trajectories':
                ax.add_patch(Circle(xy[-1], profile.footprint_radius, facecolor='#c1513022',
                                    edgecolor=color, lw=1.3, label='A   final footprint'))
        ax.scatter(*case['start'][:2], s=42, zorder=5, color='#183044', label='Start')
        ax.scatter(*case['goal'], marker='*', s=165, zorder=5, color='#b68210', label='Goal')
        ax.set(xlim=(-3.25,3.25),ylim=(-3.25,3.25),aspect='equal', xlabel='x (m)')
        ax.set_title(f'normal-QBot {i:03d}    /    '+('timeout → reached' if i==22 else 'collision → reached'),
                     loc='left',weight='bold',fontsize=12)
        ax.set_axisbelow(True)
        ax.grid(alpha=.15)
        for sp in ax.spines.values():
            sp.set_color('#b3bec9')
    axes[0].set_ylabel('y (m)')
    fig.legend(*axes[0].get_legend_handles_labels(),loc='lower center',ncol=5,frameon=False,fontsize=9)
    fig.tight_layout(rect=(0,.075,1,1))
    fig.savefig(out,dpi=165)
    plt.close(fig)


def plot(contact, old, new, out):
    data = json.loads(contact.read_text())
    fig, axes = plt.subplots(2, 2, figsize=(11.5, 6.5))
    colors = ['#185e82', '#c15130']
    for ax, name, label, color in zip(axes[0], ['tight','support'], ['4 cm','6 cm + support'], colors):
        run = data[name]
        rows = run['rows']
        t = np.array([r['t'] for r in rows])-run['end_t']
        failure = run['first_failure_in_tail']
        ax.axhline(0, color='#637886', lw=.9)
        ax.plot(t, [r['h_mm'] for r in rows], 'o-', ms=4, lw=2, color=color, label='M5 margin at current pose')
        ax.plot(t, [r['end_rect_mm'] for r in rows], '--', lw=2, color='#674693',
                label='Rectangle margin at future contact')
        ax.axvline(failure['t']-run['end_t'], color='#273741', ls=':', label='First strict failure in final 3 s')
        ax.set(title=f'058    /    {label}', xlim=(-1.45,.025), ylim=(-65,140), ylabel='Margin (mm)',
               xlabel='Time relative to contact (s)')
        ax.legend(loc='upper right', fontsize=8, frameon=True)
    for ax, folder, title in zip(axes[1], [old/'trajectories',new/'D'], ['A   shifted plan','D   last executed action']):
        log = json.loads((folder/'qbot_test_022_M5.json').read_text())['decisions']
        ticks = [r for r in log if 4. <= r['t'] <= 16.]
        t = np.array([r['t'] for r in ticks])
        ax.plot(t, [r['nominal'][0] for r in ticks],color=colors[0], lw=1.7,label='Proposed')
        ax.plot(t, [np.mean(np.array(r['commands'])[:,0]) for r in ticks],color=colors[1],lw=1.25,label='Applied period mean')
        ax.set(title=f'022    /    {title}', xlabel='Simulation time (s)', xlim=(4,16), ylim=(-.57,.7),
               ylabel='Acceleration (m/s²)')
        ax.legend(ncol=2, loc='upper right', frameon=False, fontsize=8)
    for ax in axes.flat:
        ax.spines[['right','top']].set_visible(False)
        ax.grid(axis='y',alpha=.18)
        ax.set_axisbelow(True)
        ax.title.set_fontweight('bold')
    fig.tight_layout(pad=1.3)
    fig.savefig(out, dpi=150)
    plt.close(fig)


if __name__ == '__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    for name in ['contact','old','new','out']:
        ap.add_argument(name,type=Path)
    a=ap.parse_args()
    plot(a.contact,a.old,a.new,a.out)
    routes(a.old,a.new,a.out.with_name(a.out.stem+'_routes.png'))
