"""Draw the canonical rectangle and inward placement used in docs/01 (no PDE solve)."""
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Arc, FancyBboxPatch
import numpy as np

OUT = Path(__file__).resolve().parents[2] / 'docs' / 'figures'
ORANGE, PURPLE, GRAY = '#d57828', '#7753a5', '#656b73'
plt.rcParams.update({'font.size': 12, 'axes.titlesize': 15, 'savefig.facecolor': 'white'})
L = 4.
h = L / np.sqrt(20.)
base = np.array([[-L/2,-h/2], [L/2,-h/2], [L/2,h/2], [-L/2,h/2]])

def arrow(ax, a, b, color=GRAY, style='->', lw=1.4):
    ax.annotate('', xy=b, xytext=a, arrowprops=dict(arrowstyle=style,color=color,lw=lw))

def setup(ax, xlim, ylim):
    ax.set_aspect('equal');ax.set_xlim(*xlim);ax.set_ylim(*ylim);ax.axis('off')

def canonical(ax):
    setup(ax,(-3.1,3.2),(-1.8,1.9))
    ax.add_patch(Polygon(base,facecolor=ORANGE,alpha=.17,edgecolor=ORANGE,lw=2))
    arrow(ax,(-2.7,0),(2.9,0));arrow(ax,(0,-1.35),(0,1.6))
    ax.text(3.04,-.26,"$x'$",ha='center');ax.text(.12,1.55,"$y'$")
    ax.plot([-2,2],[h/2,h/2],color=ORANGE,lw=3)
    ax.plot(0,0,'o',color=PURPLE);ax.text(.13,-.24,"$O'=(0,0)$",color=PURPLE)
    ax.text(-2.12,h/2+.12,"$a'$",color=ORANGE);ax.text(2.04,h/2+.12,"$b'$",color=ORANGE)
    arrow(ax,(-2,-1.03),(2,-1.03),ORANGE,'<->')
    ax.text(0,-1.26,'$L$',ha='center',color=ORANGE)
    for x in [-2,2]:ax.plot([x,x],[-h/2,-1.1],color=ORANGE,lw=.7,ls=':')
    arrow(ax,(2.42,-h/2),(2.42,h/2),ORANGE,'<->')
    ax.text(2.6,0,r'$L/\sqrt{\alpha}$',rotation=90,va='center',ha='center',color=ORANGE)
    ax.text(-1.95,1.08,'Free space: +y\u2032',color=GRAY)
    ax.text(0,-1.65,'Origin = rectangle center; facing edge is above the origin.',ha='center',fontsize=10)


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    fig,ax=plt.subplots(figsize=(10,5.8));canonical(ax)
    ax.set_title(r'Canonical rectangle: $\{\ell_L\leq0\}$, illustrated with $\alpha=20$',pad=14)
    fig.savefig(OUT/'primitive_definition.png',dpi=180,bbox_inches='tight');plt.close(fig)
    fig,(left,right)=plt.subplots(1,2,figsize=(14,6.5),gridspec_kw={'width_ratios':[1,1.3]})
    canonical(left);left.set_title('1. Canonical frame',loc='left',pad=12)
    setup(right,(-.8,6.5),(-1,5.4));right.set_title('2. Place the facing edge on the detected boundary',loc='left',pad=12)
    beta=np.deg2rad(28);t=np.array([np.cos(beta),np.sin(beta)]);n=np.array([-t[1],t[0]])
    m=np.array([3.1,3.0]);c=m-h/2*n;a=m-L/2*t;b=m+L/2*t
    R=np.column_stack([t,n]);poly=base@R.T+c
    # A physical surface behind the detected C-space boundary; no assertion of exact detection.
    physical=np.array([a-.25*n,b-.25*n,b-1.6*n,a-1.6*n])
    right.add_patch(Polygon(physical,facecolor='#dedfe2',edgecolor=GRAY,lw=1.5))
    right.add_patch(Polygon(poly,facecolor=ORANGE,alpha=.28,edgecolor=ORANGE,lw=2))
    right.plot(*np.stack([a,b]).T,color=ORANGE,lw=3)
    for point,name,offset in [(a,'a',(-.15,.18)),(b,'b',(.12,.10)),(c,'c',(.13,-.23)),(m,'m',(.12,.08))]:
        right.plot(*point,'o',ms=5,color=ORANGE if name in ['a','b'] else PURPLE)
        right.text(*(point+offset),'$'+name+'$',color=ORANGE if name in ['a','b'] else PURPLE)
    arrow(right,(0,0),(6,0));arrow(right,(0,0),(0,4.9))
    right.text(6,-.22,'$x$');right.text(-.23,4.9,'$y$');right.text(-.25,-.25,'$O$')
    arrow(right,c,c+1.5*t,PURPLE);right.text(*(c+1.6*t),"$x'$",color=PURPLE)
    arrow(right,m,m+1.15*n,PURPLE);right.text(*(m+1.3*n),'$n$',color=PURPLE)
    right.plot([c[0],c[0]+1.2],[c[1],c[1]],ls=':',color=GRAY)
    right.add_patch(Arc(c,1.7,1.7,theta1=0,theta2=28,color=PURPLE,lw=1.5));right.text(*(c+np.array([.94,.14])),r'$\beta$',color=PURPLE)
    arrow(right,a+.62*n,b+.62*n,ORANGE,'<->');right.text(*(m+.92*n+.80*t),'$L=\|b-a\|$',ha='center',color=ORANGE)
    right.annotate(r'$c=m-\frac{L}{2\sqrt{\alpha}}n$',xy=c,xytext=(2.0,-.66),ha='center',color=PURPLE,arrowprops=dict(arrowstyle='->',color=PURPLE,connectionstyle='arc3,rad=.15'))
    right.text(4.05,1.05,'Physical obstacle',color=GRAY,ha='center')
    right.text(.35,4.9,'Free space',color=GRAY)
    fig.text(.5,.02,'Orange: detected C-space face + inward rectangle.  Purple: frame / normal.  Gray: physical obstacle.',ha='center',fontsize=11)
    fig.subplots_adjust(wspace=.20,bottom=.10)
    fig.savefig(OUT/'primitive_placement.png',dpi=180,bbox_inches='tight');plt.close(fig)
    draw_flows()
    print('Saved four method diagrams to', OUT)

def draw_flows():
    def canvas(height):
        fig,ax=plt.subplots(figsize=(11,height));ax.set_xlim(0,10);ax.set_ylim(0,height);ax.axis('off');return fig,ax
    def box(ax,x,y,w,h,text,color=PURPLE):
        ax.add_patch(FancyBboxPatch((x-w/2,y-h/2),w,h,boxstyle='round,pad=.08',edgecolor=color,facecolor='white',lw=1.5))
        ax.text(x,y,text,ha='center',va='center',fontsize=12,linespacing=1.5)
    fig,ax=canvas(9)
    ax.set_title('Online detection: observations to two solver inputs',fontsize=17,pad=16)
    items=[(8.3,'1. LiDAR scan + sensor pose at the scan timestamp'),
           (7.15,'2. Accumulate hits / passes → occupancy map'),
           (5.95,'3. Components + FREE/non-FREE contour'),
           (4.75,'4. Fit lines → enclosing shift + footprint → endpoints')]
    for y,label in items:box(ax,4.6,y,8.1,.7,label)
    for a,b in zip(items,items[1:]):arrow(ax,(4.6,a[0]-.45),(4.6,b[0]+.45))
    box(ax,2.55,3.25,4,.95,'5a. Detected C-space boundaries\n→ inward placement + cached V₀',ORANGE)
    box(ax,7.2,3.25,4,.95,'5b. Occupied cells\n+ robot footprint',ORANGE)
    arrow(ax,(4.6,4.3),(2.55,3.82))
    ax.plot([8.73,9.75,9.75,7.2],[7.15,7.15,4.05,4.05],color=ORANGE,lw=1.4)
    arrow(ax,(7.2,4.05),(7.2,3.82),ORANGE)
    box(ax,2.55,1.95,4,.65,'Union U: initializer',PURPLE)
    box(ax,7.2,1.95,4,.65,'ell: obstacle region',PURPLE)
    arrow(ax,(2.55,2.7),(2.55,2.34));arrow(ax,(7.2,2.7),(7.2,2.34))
    box(ax,4.8,.65,6,.7,'Local-update solver: use U and ell together')
    arrow(ax,(2.55,1.55),(3.7,1.08));arrow(ax,(7.2,1.55),(5.9,1.08))
    fig.text(.5,.035,'6. Next scan: reclassify the accumulated map and check geometry revisions.',ha='center',fontsize=11,color=GRAY)
    fig.savefig(OUT/'detection_flow.png',dpi=170,bbox_inches='tight');plt.close(fig)
    fig,ax=canvas(11)
    ax.set_title('Complete local update: union → valid initializer → joint BRT',fontsize=16,pad=16)
    entries=[(10.3,'Actual cached V₀: length reuse + placement'),
        (9.15,'Union: U_raw = minᵢ Vᵢ'),
        (8.,'Set U_c = min(U_raw, ell) and the common boundary'),
        (6.7,'Max iteration: B ← min(ell, max(B, F_up(B)))'),
        (5.35,'Check EVERY interior node: F_up(B) ≤ B'),
        (4.05,'Accepted initializer: J_h ≤ B ≤ ell; set W = B'),
        (2.7,'Min iteration: W ← min(W, ell, S_h(W))'),
        (1.35,'Full residual / convergence checks → updated field')]
    for y,label in entries:box(ax,4.8,y,7.8,.75,label)
    for a,b in zip(entries,entries[1:]):arrow(ax,(4.8,a[0]-.46),(4.8,b[0]+.46))
    ax.annotate('',xy=(8.79,6.7),xytext=(8.79,5.35),arrowprops=dict(arrowstyle='->',color=ORANGE,connectionstyle='arc3,rad=.9'))
    ax.text(9.25,6,'Fail:\nrepeat',ha='center',va='center',fontsize=10,color=ORANGE,bbox=dict(facecolor='white',edgecolor='none',pad=1.5))
    ax.text(4.98,4.69,'Pass',fontsize=10,color=PURPLE)
    ax.annotate('',xy=(8.79,2.7),xytext=(8.79,1.35),arrowprops=dict(arrowstyle='->',color=ORANGE,connectionstyle='arc3,rad=.9'))
    ax.text(9.25,2,'Continue',ha='center',va='center',fontsize=10,color=ORANGE,bbox=dict(facecolor='white',edgecolor='none',pad=1.5))
    ax.text(4.8,.35,'Fix ell, grid, operator and boundary throughout this solve.\nMax certification has no guaranteed finite online completion time.',ha='center',fontsize=10,color=GRAY)
    fig.savefig(OUT/'local_update_flow.png',dpi=170,bbox_inches='tight');plt.close(fig)

if __name__=='__main__': main()
