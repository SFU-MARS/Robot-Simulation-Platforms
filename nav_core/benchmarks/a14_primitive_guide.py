"""CPU-only figures for the QBot length bank and the original Outer placement."""
import argparse
import json
from pathlib import Path

import numpy as np
import matplotlib as mpl
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
from matplotlib.lines import Line2D

from benchmarks.a14_capsule_bank import examples, terminal
from benchmarks.a14_cases import scene_inputs
from nav_core.safety.scene import place_faces

INK, MUTED, TEAL, RED, GOLD, BLUE = '#102c42','#496173','#00796f','#ae4039','#bc6018','#2e58a0'
mpl.rcParams.update({'font.family':'DejaVu Sans','text.color':INK,'axes.labelcolor':MUTED,
                     'xtick.color':MUTED,'ytick.color':MUTED,'axes.spines.top':False,
                     'axes.spines.right':False,'axes.edgecolor':'#b7c8cc','font.size':10})
CM=LinearSegmentedColormap.from_list('signed',[(0,'#a92b37'),(.2,'#f3ad91'),(.3,'#fff9e8'),
                                              (.54,'#b4e4db'),(1,'#278890')])

class Slice:
    def __init__(self, root):
        meta=json.loads((root/'meta.json').read_text())
        self.a=np.load(root/'bank.npy',mmap_mode='r')
        _,op,p,self.old,_=scene_inputs(next(examples('q4'))[1],(2,1,1))
        self.L,self.r,self.dx,self.pitch=meta['scale'],meta['radius'],meta['meters'],meta['pitch']
        self.ns=meta['shape'][0]
        self.theta=np.array(meta['theta'])
        self.speed=np.array(meta['speed'])
        self.unit_v=p.units.length/p.units.time
        assert self.old.encoding=='linear' and self.old.alpha==20
        np.testing.assert_allclose(op.speeds,self.speed)
        np.testing.assert_allclose(op.theta,self.theta)
        self.x=np.arange(-32,33)*self.dx
        self.y=np.arange(0,34)*self.dx
        self.X,self.Y=np.meshgrid(self.x,self.y)

    def query(self,d,iv,angle):
        # Top side of an ideal outer rectangle, in the physical face frame.
        L,r,x,y=self.L,self.r,self.X,self.Y
        seg=[(np.array([-d/2-r,r])/L,np.array([d/2+r,r])/L,np.array([0.,1.]))]
        f=place_faces(self.old,seg,'inward',None)
        states=np.column_stack([x.ravel()/L,y.ravel()/L,np.full(x.size,self.speed[iv]),np.full(x.size,angle)])
        assert self.old.local(states,f)[1].all() and f.collapse[0]==0
        old=self.old.value(states,f).reshape(x.shape)*L
        # Same XY nodes, interpolation only in heading and length.
        t=((angle-self.theta[0])%(2*np.pi))*len(self.theta)/(2*np.pi)
        k=d/self.pitch
        it,ik=int(t),int(k)
        c=self.ns//2
        new=np.zeros_like(x)
        for l,w in ((ik,1-(k-ik)),(ik+1,k-ik)):
            for j,z in ((it,1-(t-it)),((it+1)%len(self.theta),t-it)):
                new+=w*z*self.a[l,iv,j,c-32:c+33,c:c+34].T.astype(float)*L
        return old,new
def base(title,subtitle):
    fig=plt.figure(figsize=(12,5.25))
    fig.text(.045,.912,title,fontsize=19,weight='bold')
    fig.text(.046,.852,subtitle,fontsize=11,color=MUTED)
    return fig


def geometry(s,out):
    d,r=1.05,s.r
    fig=base('01    What counts as contact?', 'Forward QBot   /   1.05 m physical face   /   disk radius 0.285 m   /   view from the free side')
    ax=fig.add_axes([.06,.236,.48,.474])
    ax.set_aspect('equal')
    x=np.linspace(-d/2-r,d/2+r,500)
    y=np.sqrt(np.maximum(0,r*r-np.maximum(0,np.abs(x)-d/2)**2))
    ax.fill_between(x,0,r,color='#f7dbc0')
    ax.fill_between(x,0,y,color='#baebe3')
    ax.plot(x,y,color=TEAL,lw=2.5)
    ax.plot([x[0],x[0],x[-1],x[-1]],[0,r,r,0],ls='--',color=GOLD,lw=2)
    ax.plot([-d/2,d/2],[0,0],color=INK,lw=4,solid_capstyle='round')
    ax.plot([.76],[.2],'o',color=RED,ms=7,zorder=6)
    ax.plot([.525,.76],[0,.2],ls=':',c=INK)
    ax.annotate('A    (0.76, 0.20)',(.76,.2),(.33,.445),arrowprops=dict(arrowstyle='->',color=RED),color=RED,weight='bold')
    ax.text(0,-.104,'physical segment',ha='center',weight='bold',color=INK)
    ax.text(0,.115,'contact or overlap',ha='center',color=TEAL,weight='bold')
    ax.set(xlim=(-.99,.99),ylim=(-.18,.58),xlabel='Tangent x  (m)',ylabel='Normal y  (m)',yticks=[0,r,.5])
    ax.set_yticklabels(['0','0.285','0.50'])
    fig.text(.058,.728,'A    Square corner vs. circular end cap',fontsize=12,weight='bold')
    fig.legend([Line2D([],[],ls='--',c=GOLD,lw=2),Line2D([],[],c=TEAL,lw=2)],
               ['Outer cover','Physical segment + disk'],loc='center',bbox_to_anchor=(.289,.676),ncol=2,frameon=False)
    ax=fig.add_axes([.622,.235,.335,.42])
    a=np.linspace(0,.15)
    ax.plot(100*a,np.sqrt(20)*a,c=GOLD,lw=2.7)
    ax.plot(100*a,a,c=TEAL,lw=2.7)
    ax.axvline(10,color=MUTED,lw=1,ls=':')
    for v,c,label in [(np.sqrt(20)*.1,GOLD,'0.447'),(.1,TEAL,'0.100')]:
        ax.scatter(10,v,s=40,color=c)
        ax.text(10.5,v-.008,label,color=c,weight='bold',va='top')
    ax.text(1.2,.46,'Outer    ×4.47',color=GOLD,weight='bold')
    ax.text(5,.153,'Capsule    ×1',color=TEAL,weight='bold')
    ax.set(xlim=(0,15),ylim=(0,.72),xlabel='Physical clearance  (cm)',ylabel='Terminal score  Lℓ')
    fig.text(.58,.728,'B    Moving away from the face midpoint',fontsize=12,weight='bold')
    fig.text(.046,.054,'A     Outer says inside. The robot clears the endpoint by 2.36 cm.',color=RED,weight='bold',fontsize=10)
    fig.text(.588,.054,'B     Same zero crossing, different value scale.',color=INK,weight='bold',fontsize=10)
    fig.savefig(out/'geometry.png',dpi=150)
    plt.close(fig)


def propagation(s,out):
    d=1.05
    old,new=s.query(d,5,-np.pi/2)
    ell=terminal(s.X,s.Y,d,s.r)
    fig=base('02    Geometry and reachability give different answers',
             'Same QBot state P   /   x = 0,  y = 0.84 m   /   heading toward the wall at 0.45 m/s   /   one face only')
    for j,(field,title) in enumerate(((ell,'Physical terminal'),(old,'Outer HJ lookup'),(new,'Capsule HJ lookup'))):
        left=.046+j*.32
        ax=fig.add_axes([left,.35,.29,.35])
        mesh=ax.pcolormesh(s.x,s.y,field,cmap=CM,vmin=-.3,vmax=.7,shading='gouraud')
        ax.contour(s.x,s.y,ell,levels=[0],colors='white',linestyles='--',linewidths=2.5)
        ax.contour(s.x,s.y,field,levels=[0],colors=INK,linewidths=1.8)
        ax.plot([-d/2,d/2],[0,0],lw=5,color=INK,clip_on=False)
        ax.annotate('',(0,.625),(0,.84),arrowprops=dict(color=INK,arrowstyle='-|>',lw=1.6))
        ax.plot(0,.84,'o',ms=7,mec=INK,mfc='white')
        ax.text(.07,.89,'P',color=INK,weight='bold')
        ax.set(xlim=(-1.28,1.28),ylim=(0,1.32),xticks=[-1,-.5,0,.5,1],yticks=[0,.4,.8,1.2],aspect='equal')
        ax.set_title(title,fontsize=12,weight='bold',pad=10)
        if not j:
            ax.set_ylabel('y  (m)')
        fig.text(left+.145,.227,'P     '+format(field[21,32],'+.3f'),color=(INK,GOLD,TEAL)[j],ha='center',fontsize=14,weight='bold')
    cb=fig.colorbar(mesh,cax=fig.add_axes([.048,.10,.29,.035]),orientation='horizontal',extend='both',ticks=[-.3,0,.3,.7])
    cb.ax.tick_params(labelsize=9)
    fig.text(.38,.113,'Color = L × score   /   black = zero level   /   dashed white = physical contact',fontsize=10)
    fig.text(.38,.051,'Only the physical terminal is clearance. HJ tables use different grids and horizons.',fontsize=10,color=MUTED)
    fig.savefig(out/'propagation.png',dpi=150)
    plt.close(fig)

def explorer(s,out):
    data=[]
    for d in (.65,1.05,1.45):
        for iv in (0,5,10):
            for angle in (-np.pi/2,0,np.pi/2):
                a,b=s.query(d,iv,angle)
                assert np.isfinite([a,b]).all()
                data.append([f.ravel().round(6).tolist() for f in (a,b)])
    template=Path(__file__).with_suffix('.html').read_text()
    (out/'explore.html').write_text(template.replace('const bank=DATA;', 'const bank='+json.dumps(data,separators=(',',':'))+';'))


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--q4',required=True,type=Path)
    ap.add_argument('--out',required=True,type=Path)
    args=ap.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    s=Slice(args.q4)
    geometry(s,args.out)
    propagation(s,args.out)
    explorer(s,args.out)
