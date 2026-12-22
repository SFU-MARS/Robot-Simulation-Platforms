"""Plot same-clock traces and the independently checked physical obstruction."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
import numpy as np

from benchmarks.forward_leak import envelope, ROBOT
from nav_core.robots import load_profile
from experiments.filter_batch import worlds

BLUE,RED,INK,GREEN = '#126897','#bf452b','#23354b','#007d6c'


def panels(title,sub):
    plt.rcParams.update({'font.size':10,'text.color':INK,'axes.labelcolor':INK,'axes.spines.top':False,
                         'axes.spines.right':False,'axes.edgecolor':'#abbaca','xtick.color':INK,'ytick.color':INK})
    fig,axes=plt.subplots(1,2,figsize=(11.4,5.7))
    fig.subplots_adjust(top=.77,bottom=.16,left=.08,right=.96,wspace=.26)
    fig.text(.055,.913,title,size=19,weight='bold')
    fig.text(.055,.852,sub,size=11)
    for ax in axes:
        ax.set_axisbelow(True)
        ax.grid(color='#e1e8ef',lw=.7)
    return fig,axes


def plot(root,dest):
    p=load_profile(ROBOT)
    world=worlds(p)['arena']['w']
    def trajectory(i,m):
        name=f'qbot_forward_test_{i:03d}_{m}.json'
        return np.asarray(json.loads((root/(m+'_shifted')/'trajectories'/name).read_text())['trajectory'])
    left,right=trajectory(3,'M4'),trajectory(3,'M5')
    start=next(i for i,(a,b) in enumerate(zip(left,right)) if not np.array_equal(a,b))-1
    end=len(right)-1
    dt=p.ctrl_dt/10
    assert (start,end)==(510,566)
    fig,(ax,bx)=panels('003   |   A 15.6 mm separation changes the outcome',
        'forward-only QBot   /   shifted MPPI   /   delayed M5   /   both panels use the same plant samples')
    base=left[start,:2]
    for arr,c,ls,m in [(left,BLUE,'-','M4'),(right,RED,'--','M5')]:
        xy=(arr[start-7:end+1,:2]-base)*1000
        ax.plot(*xy.T,color=c,ls=ls,lw=2.6,label=m)
        ax.scatter(*xy[-1],color=c,s=56,zorder=5,marker='X' if m=='M5' else 'o')
        clear=(world.distance(arr[:,:2])-p.footprint_radius)*1000
        times=np.arange(len(clear))*dt
        mask=(times>=4.99)&(times<=6.)
        bx.plot(times[mask],clear[mask],ls=ls,color=c,lw=2.6)
        bx.plot(times[end],clear[end],marker='X' if m=='M5' else 'o',color=c,ms=8)
        bx.annotate(f'{m}  {clear[end]:+.2f} mm',(times[end],clear[end]),xytext=(9,9 if m=='M4' else 8),
                    textcoords='offset points',color=c,weight='bold')
    ax.plot(0,0,'o',color=INK,ms=6)
    ax.annotate('5.10 s   first different turn',(0,0),xytext=(12,3),textcoords='offset points',weight='bold')
    ax.plot(*(1000*(np.stack((left[end,:2],right[end,:2]))-base)).T,ls=':',color=INK)
    ax.text(-5,-44,'5.66 s   endpoints',fontsize=9)
    ax.set_aspect('equal')
    ax.set(xlabel='East displacement (mm)',ylabel='North displacement (mm)',xlim=(-8,53),ylim=(-51,10))
    ax.legend(loc='upper right',bbox_to_anchor=(1,.85),frameon=False)
    bx.axhspan(-6,0,fc='#fbeae5')
    bx.axvline(start*dt,color=INK,ls=':',lw=1.1)
    bx.axvline(end*dt,color=INK,ls=':',lw=1.1)
    bx.axhline(0,color=INK,lw=1)
    bx.set(xlabel='Simulation time (s)',ylabel='Signed clearance (mm)',xlim=(4.99,6.02),ylim=(-5,42))
    bx.text(5.02,-3.5,'Contact or penetration',color=RED,fontsize=9)
    ax.set_title('Robot center relative to the split',loc='left',weight='bold',pad=12)
    bx.set_title('True obstacle distance minus 285 mm radius',loc='left',weight='bold',pad=12)
    fig.savefig(dest/'forward_003.png',dpi=170)
    plt.close(fig)

    d=next(r for r in json.loads((root/'evidence.json').read_text()) if r['id'].endswith('_027'))
    x=d['state']
    z=envelope(x,.1,.5,.5)
    fig,axes=panels('027   |   Two walls, two incompatible turns',
        'Same M4 state at 2.70 s   /   braking to the speed floor with maximum left or right turn   /   distances in metres')
    for i,ax in enumerate(axes):
        for b in d['fit_near'] if i else d['near_gt']:
            beta=b.get('yaw',0)
            co,si=np.cos(beta),np.sin(beta)
            poly=(np.array([[-1,-1],[1,-1],[1,1],[-1,1]])*(np.array(b['half'])+(0 if i else p.footprint_radius)))@np.array([[co,si],[-si,co]])+b['center']
            ax.add_patch(Polygon(poly,fc='#cad4e1',ec='#627991',alpha=.8))
        for path,c,lab in zip(z,[BLUE,RED],['Left turn','Right turn']):
            ax.plot(*path.T,color=c,lw=2.2,label=lab)
        ax.plot(*x[:2],'o',color=INK,ms=7)
        ax.set(xlim=(1.29,1.685),ylim=(1.285,1.68),xlabel='x (m)',ylabel='y (m)')
        ax.set_aspect('equal')
        ax.legend(loc='lower right',frameon=True,framealpha=.95,fontsize=9)
    # Both walls overlap in this crop. Every center path crosses this section.
    j=next(j for j in range(1,z.shape[1]) if np.max(world.distance(np.linspace(*z[:,j],257)))<p.footprint_radius-.002)
    axes[0].plot(*z[:,j].T,lw=2.8,color=GREEN)
    axes[0].annotate('Blocked section',xy=z[:,j].mean(axis=0)+np.array([.003,.005]),xytext=(1.46,1.64),color=GREEN,
                     arrowprops=dict(arrowstyle='->',color=GREEN),weight='bold')
    axes[0].set_title('True walls inflated by the robot radius',loc='left',weight='bold',pad=12)
    axes[1].set_title('Inward rectangles from LiDAR',loc='left',weight='bold',pad=12)
    fig.savefig(dest/'forward_027.png',dpi=170)
    plt.close(fig)


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('root',type=Path)
    ap.add_argument('dest',type=Path)
    args=ap.parse_args()
    plot(args.root,args.dest)
