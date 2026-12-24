"""Four-stage controls and two-face comparisons, using the A1 visual vocabulary."""
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
import numpy as np
from benchmarks import a1_plot_style as s
from benchmarks.plot_theory_cases import vertices
from benchmarks.primitive_grid_compatibility import OUT,configurations
from benchmarks.a_theory_validation import write_json


def figure(robot,names,filename):
    fig,axs=plt.subplots(2,4,figsize=(16,9.4));fig.subplots_adjust(top=.87,bottom=.16,hspace=.32,wspace=.3)
    label='Burger' if robot=='burger' else 'Forward-only QBot'
    titles={'matched_h01':'Matched grid','nested_h005_to_h01':'Nested nodes: 0.05 -> 0.1','half_translation':'Half-cell XY translation','rotation_37':'Single rectangle: 37 deg','parallel_pair':'Parallel pair','orthogonal_pair':'Orthogonal pair','rotated_pair_37':'L pair rotated by 37 deg','oblique_pair_37':'Pair with 37-deg angle'}
    for col,name in enumerate(names):
        key=robot+'_'+name;d=json.loads((OUT/(key+'.json')).read_text());z=np.load(OUT/(key+'.npz'));x,y=z['x'],z['y'];r=z['reference']
        for row,field in enumerate(['U','updated']):
            ax=axs[row,col];u=z[field]
            cat=(r<0).astype(int)+2*(u<0).astype(int)
            ax.pcolormesh(x,y,cat.T,cmap=ListedColormap(s.FILLS),vmin=0,vmax=3,shading='nearest')
            for v,c,ls in [(u,s.METHOD,'-'),(r,s.REFERENCE,'--')]:
                if v.min()<0<v.max():ax.contour(x,y,v.T,[0],colors=[c],linestyles=ls,linewidths=1.6)
            for f in d['config']['faces']:
                v=vertices(f['center'],f['length']/2,f['length']/(2*np.sqrt(20)),np.deg2rad(f['angle']));ax.plot(*np.vstack([v,v[0]]).T,color=s.DETECTED,lw=1.3)
            ax.set(xlim=(-1.2,1.2),ylim=(-1.2,1.2),aspect='equal',xlabel='World x (model units)',ylabel='World y (model units)')
            ax.set_title(titles[name]+'\n'+('Initial U' if row==0 else 'After complete-grid G update'),fontsize=10)
            maximum=d['reuse']['initial']['max_lower_violation'] if row==0 else max(0.,-d['reuse']['updated']['min_difference'])
            ax.text(.02,.98,f'ROI max(J - W, 0) = {maximum:.3g}\n(all theta / speed nodes)',transform=ax.transAxes,va='top',fontsize=8,bbox=dict(facecolor='white',alpha=.9,edgecolor='none'))
            ax.grid(alpha=.15)
    fig.suptitle(label+' | Primitive / update grid compatibility\nSlice heading=-90 deg; '+('speed=1' if robot=='burger' else 'model speed=0.5625')+'; reference is the same target-grid numerical J',fontsize=14)
    fig.legend(handles=[Line2D([],[],color=s.METHOD,label='Method zero contour'),Line2D([],[],color=s.REFERENCE,ls='--',label='Target-grid reference zero contour'),Line2D([],[],color=s.DETECTED,label='Rectangle boundary'),Patch(facecolor=s.FILLS[1],label='Reference only negative'),Patch(facecolor=s.FILLS[2],label='Method only negative'),Patch(facecolor=s.FILLS[3],label='Both negative')],loc='lower center',ncol=3,frameon=False,fontsize=10)
    fig.savefig(OUT/(robot+'_'+filename+'.png'),dpi=170);plt.close(fig)


def witnesses():
    fig,axs=plt.subplots(2,3,figsize=(13,9.2))
    fig.subplots_adjust(left=.07,right=.88,top=.87,bottom=.1,hspace=.34,wspace=.28)
    for row,robot in enumerate(['burger','qbot_forward']):
        for col,name in enumerate(['nested_h005_to_h01','half_translation','rotation_37']):
            key=robot+'_'+name;d=json.loads((OUT/(key+'.json')).read_text());z=np.load(OUT/(key+'.npz'))
            x=z['x'][abs(z['x'])<=1.2+1e-10];y=z['y'][abs(z['y'])<=1.2+1e-10]
            shape=(len(x),len(y),len(d['grid']['speeds']),len(d['grid']['theta']))
            U=z['roi_initial'].reshape(shape);J=z['roi_reference'].reshape(shape);delta=U-J
            ix,iy,iv,it=np.unravel_index(np.argmin(delta),shape);ax=axs[row,col]
            mesh=ax.pcolormesh(x,y,delta[:,:,iv,it].T,cmap='RdBu_r',vmin=-.2,vmax=.2,shading='nearest')
            r=J[:,:,iv,it]
            if r.min()<0<r.max():ax.contour(x,y,r.T,[0],colors=[s.REFERENCE],linestyles='--',linewidths=1.5)
            for f in d['config']['faces']:
                v=vertices(f['center'],f['length']/2,f['length']/(2*np.sqrt(20)),np.deg2rad(f['angle']));ax.plot(*np.vstack([v,v[0]]).T,color=s.DETECTED,lw=1.4)
            ax.plot(x[ix],y[iy],'*',color='black',ms=10)
            label='Burger' if row==0 else 'Forward-only QBot'
            ax.set_title(label+' | '+{'nested_h005_to_h01':'Exact nested restriction','half_translation':'Half-cell translation','rotation_37':'37-deg rotation'}[name]+'\n'+f'theta={np.rad2deg(d["grid"]["theta"][it]):.1f} deg, v={d["grid"]["speeds"][iv]:.3f}',fontsize=10)
            ax.set(xlabel='World x (model units)',ylabel='World y (model units)',aspect='equal')
            ax.text(.02,.98,f'At star: U={U[ix,iy,iv,it]:.4f}\nJ={J[ix,iy,iv,it]:.4f}',transform=ax.transAxes,va='top',fontsize=9,bbox=dict(facecolor='white',alpha=.9,edgecolor='none'))
    cax=fig.add_axes([.91,.2,.02,.6]);fig.colorbar(mesh,cax=cax,extend='both',label='U - J (display clipped to +/- 0.2)')
    fig.suptitle('Worst lower-ordering witnesses in the ROI\nBlue: U below target-grid J; star: worst node; dashed teal: J=0; orange: rectangle',fontsize=13)
    fig.savefig(OUT/'ordering_witnesses.png',dpi=170);plt.close(fig)


def main():
    cases=[];controls=[]
    for robot in ['burger','qbot_forward']:
        for cfg in configurations():
            key=robot+'_'+cfg['name'];d=json.loads((OUT/(key+'.json')).read_text());cases.append(d)
            larger=OUT/(key+'_larger_target.json')
            if larger.exists():
                big=json.loads(larger.read_text());a=np.load(OUT/(key+'.npz'));b=np.load(OUT/(key+'_larger_target.npz'))
                changes={field:float(np.max(abs(a[field]-b[field]))) for field in ['roi_initial','roi_reference','roi_updated','roi_oracle']}
                controls.append(dict(id=key,changes=changes,lower_main=d['reuse']['initial']['max_lower_violation'],lower_expanded=big['reuse']['initial']['max_lower_violation']))
        figure(robot,['matched_h01','nested_h005_to_h01','half_translation','rotation_37'],'four_stages')
        figure(robot,['parallel_pair','orthogonal_pair','rotated_pair_37','oblique_pair_37'],'two_faces')
    witnesses()
    assert len(cases)==24 and len(controls)==6
    write_json(OUT/'summary.json',dict(cases=cases,target_boundary_controls=controls))
    for c in controls:print(c)
if __name__=='__main__':main()
