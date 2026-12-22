"""Render the four named A1 diagnostic cases from saved audit artifacts."""
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Polygon,Patch
import numpy as np
from benchmarks.a1_audit import CASES
from benchmarks.a1_gallery import vertices


def main():
    dest=Path('../docs/figures/a1_audit');dest.mkdir(parents=True,exist_ok=True)
    for case_id in CASES:
        path=Path('outputs/experiment_a1_sensitivity')/(case_id+'.npz')
        if not path.exists():path=Path('outputs/experiment_a1_audit')/(case_id+'.npz')
        with np.load(path) as a:
            d={k:a[k].copy() for k in a.files if k!='metadata'};meta=json.loads(str(a['metadata']))
        gm=json.loads((Path('outputs/experiment_a1_overlay')/(case_id+'.json')).read_text())
        with np.load(Path('outputs/experiment_a1_audit')/(case_id+'_sdf.npz')) as a:d['fitted_sdf']=a['reference'].copy()
        case=meta['case'];xs,ys=d['xs'],d['ys'];xx,yy=np.meshgrid(xs,ys)
        name=('Burger' if case['robot']=='burger' else 'forward-only QBot')+' '+case_id[-3:]
        fig,axs=plt.subplots(1,3,figsize=(18,7.5));fig.subplots_adjust(left=.045,right=.99,top=.8,bottom=.30,wspace=.25)
        fig.suptitle(name+' | Geometry, local update and numerical reference audit',x=.045,ha='left',fontsize=18,weight='bold',y=.97)
        fig.text(.045,.92,f'Initial state: ({case["start"][0]:.3f}, {case["start"][1]:.3f}) m; heading {np.rad2deg(case["start"][2]):.1f} deg; speed {gm["speed"]:.3f} m/s. Black x: initial position.',fontsize=10)
        fig.text(.045,.88,'Red dots: reference negative, M5 nonnegative; physically free samples on the approach side. Same world coordinates in all panels.',fontsize=10)
        masks=d['physical_free']&d['approach_side'];miss=masks&(d['after']>=0)&(d['reference']<0)
        titles=['A  Physical C-space vs detected rectangles','B  Same M5 field, two reference geometries','C  Reference XY refinement (method fixed)']
        for ax,title in zip(axs,titles):
            ax.set_title(title,loc='left',fontsize=11,weight='bold');ax.set(xlim=(xs[0],xs[-1]),ylim=(ys[0],ys[-1]),aspect='equal',xlabel='world x (m)',ylabel='world y (m)');ax.tick_params(labelsize=8)
            for b in case['boxes']:ax.add_patch(Polygon(vertices(b['center'],*b['half'],b['yaw']),fc='#45515c',ec='none',zorder=6))
            for pts in gm['detected_faces']:ax.plot(*np.array(pts).T,color='#d56b1c',lw=1.1,zorder=7)
            ax.plot(*case['start'][:2],marker='x',ms=5,color='#242b31',zorder=8)
        ax=axs[0]
        ax.contourf(xs,ys,d['true_clearance']<=0,levels=[.5,1.5],colors=['#dcebf5'],zorder=0)
        ax.contour(xs,ys,d['true_clearance'],[0],colors=['#1672a4'],linewidths=1.5)
        for cx,cy,hl,hw,beta in gm['rectangle_approximation']:ax.add_patch(Polygon(vertices([cx,cy],hl,hw,beta),facecolor='#d56b1c',edgecolor='#d56b1c',alpha=.25,zorder=3))
        ax=axs[1]
        for field,color,style in [('after','#8d329e','-'),('reference','#186a86','--'),('fitted_reference','#657c2b',':'),('fitted_sdf','#b87321','-.')]:ax.contour(xs,ys,d[field],[0],colors=[color],linestyles=style,linewidths=1.6,zorder=4)
        ax.scatter(xx[miss],yy[miss],s=4,c='#d63232',zorder=5,linewidths=0)
        ax=axs[2]
        for field,color,style in [('after','#8d329e','-'),('reference','#186a86','--'),('physical_fine','#242b31',':')]:
            if field in d:ax.contour(xs,ys,d[field],[0],colors=[color],linestyles=style,linewidths=1.6,zorder=4)
        if 'physical_fine' in d:
            fine_miss=masks&(d['after']>=0)&(d['physical_fine']<0)
            ax.scatter(xx[fine_miss],yy[fine_miss],s=4,c='#d63232',zorder=5,linewidths=0)
            fine_dx=meta['sensitivity']['reference_fine_spacing_m'];coarse_dx=gm['reference']['spacing_m']
            fig.text(.045,.20,f'Reference XY spacing: {coarse_dx:g} m -> {fine_dx:g} m; headings and speed nodes unchanged. This is a sensitivity check, not a converged ground truth.',fontsize=10)
        handles=[Patch(fc='#45515c',label='Physical obstacles'),Patch(fc='#dcebf5',label='Physical C-space obstacle'),Patch(fc='#d56b1c',alpha=.25,label='Detected rectangle approximation'),Line2D([],[],c='#d56b1c',label='Detected C-space boundary'),Line2D([],[],c='#8d329e',label='M5 zero contour'),Line2D([],[],c='#186a86',ls='--',label='Physical numerical reference'),Line2D([],[],c='#657c2b',ls=':',label='Rectangle reference (weighted linear)'),Line2D([],[],c='#b87321',ls='-.',label='Rectangle reference (signed distance)'),Line2D([],[],c='#242b31',ls=':',label='Physical reference, half XY spacing'),Line2D([],[],marker='.',c='#d63232',ls='',label='Reference negative, M5 nonnegative')]
        fig.legend(handles=handles,loc='lower center',bbox_to_anchor=(.5,.015),ncol=3,frameon=False,fontsize=9)
        fig.savefig(dest/(case_id+'.png'),dpi=180);fig.savefig(dest/(case_id+'.svg'));plt.close(fig)
        print(dest/(case_id+'.png'))
if __name__=='__main__':main()
