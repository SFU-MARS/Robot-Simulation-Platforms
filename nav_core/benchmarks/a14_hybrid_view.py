"""Geometry and one-frame counterfactuals for the H32 intervention. No simulation."""
import argparse
from pathlib import Path
import matplotlib.pyplot as plt
import numpy as np

from benchmarks.a14_online import cases, obs, scene_inputs
from benchmarks.a14_online_report import read, sha


def plot(src,archive,out):
    failure=read(src/'failure.json')
    name='qbot_forward_S2029_01_MF_H_32_40_0'
    if name not in failure:
        return
    a=failure[name]
    log=src/'online'/(name+'.json')
    assert a['source']==sha(log)
    row=read(log)['rows'][-1]
    case=cases(archive/'novel.json')[a['case']]
    _,_,p,v0,_=scene_inputs(case)
    world=obs.scene(case)['w']
    x,y,theta,_=row['state']
    print('True gap at decision (m)',world.distance(np.array([[x,y]]))[0]-p.footprint_radius)
    fig,(ax,b)=plt.subplots(1,2,figsize=(11.2,4.7),layout='constrained')
    xx,yy=np.meshgrid(np.linspace(-2.05,.55,450),np.linspace(-1.17,1.04,380))
    dist=world.distance(np.stack([xx,yy],axis=-1).reshape(-1,2)).reshape(xx.shape)
    ax.contourf(xx,yy,dist,levels=[-10,0,p.footprint_radius],colors=['#34445d','#e3e9ef'])
    ax.contour(xx,yy,dist,levels=[p.footprint_radius],colors='#526176',linewidths=1)
    for f in a['faces']:
        if f['alone']['best']>0:
            continue
        c,s=np.cos(f['beta']),np.sin(f['beta'])
        half=[f['length']/2,min(f['length'],v0.l_ref)/(2*np.sqrt(v0.alpha))]
        rect=np.array([[-1,-1],[-1,1],[1,1],[1,-1],[-1,-1]])*half
        rect=(rect@np.array([[c,s],[-s,c]])+f['center'])*p.units.length
        color='#ba5231' if f['id']==2 else '#287698'
        ax.fill(*rect.T,alpha=.14,color=color)
        ax.plot(*rect.T,lw=1.4,color=color,label='Placement '+str(f['id']))
        ax.plot(*rect[1:3].T,lw=3,color=color)
    ax.scatter([x],[y],marker='o',color='#181a20',s=40,zorder=5,label='Robot center')
    ax.arrow(x,y,.2*np.cos(theta),.2*np.sin(theta),width=.012,color='#181a20',zorder=4)
    ax.set_aspect('equal')
    ax.set(xlabel='x (m)',ylabel='y (m)',title='QBot S2029_01   /   11.24 s')
    ax.legend(fontsize=8,loc='lower left',framealpha=.93)
    names=['Skip insertion','Insert 0','Insert 1','Insert 2','Insert 3','Insert 4','Insert all','All, 64 steps']
    vals=[a['tests']['P32']['best']]+[f['alone']['best'] for f in a['faces']]+[a['tests'][k]['best'] for k in ['H32','H64']]
    b.barh(names,vals,color=['#147860' if v>0 else '#ba5231' for v in vals])
    b.invert_yaxis()
    b.axvline(0,color='black',lw=.9)
    b.set(xlabel='Maximum successor value (model units)',title='Same incoming field   /   32 steps unless indicated')
    for axis in (ax,b):
        axis.spines[['top','right']].set_visible(False)
    fig.savefig(out,dpi=150)
    plt.close(fig)


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    for k in ('src','archive','out'):
        ap.add_argument('--'+k,type=Path,required=True)
    args=ap.parse_args()
    if args.out.exists():
        raise FileExistsError(args.out)
    plot(args.src,args.archive,args.out)
