"""Burger A15: separate obstacle, frontier and local-update contributions.

Additional scans follow an independently checked straight physical path;
this is a frozen-observation diagnostic, not a closed-loop success test.
"""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from scipy.ndimage import label
from numba import set_num_threads
from benchmarks.a_scenarios import load,load_profile,scene,axis
from benchmarks.a1_gallery import detected,vertices
from benchmarks.run import options,worker_inputs
from nav_core.safety import make_filter,Scene

KEYS=('center','beta','length','half_len','half_wid','collapse','shift')

def intervals(s,mask):
    labs,n=label(mask)
    return [[float(s[labs==i][0]),float(s[labs==i][-1])] for i in range(1,n+1)]


def main():
    set_num_threads(1);D=load();c=next(c for c in D['cases'] if c['id']=='burger_A15');p,_,v=worker_inputs(c['robot'],load_profile(c['robot']).sensor.range)
    det=detected(c,D['study'],p,v);kind,kw=options(D['study'],p.name,'M5');kw.update(corner_mode='sync',corner_delay='measured');gate=make_filter(p,kind,v,**kw)
    t=axis(c['rotation']+np.pi);normal=axis(c['rotation']+np.pi/2)
    s=np.linspace(-.75,.65,1401);r=np.linspace(-.0469,.0469,101);ss,rr=np.meshgrid(s,r);xy=ss[...,None]*t+rr[...,None]*normal
    z=np.column_stack([xy.reshape(-1,2)/p.units.length,np.full(ss.size,c['start'][2])]);world=scene(c)['w']
    clear=(world.distance(xy.reshape(-1,2))-p.footprint_radius).reshape(ss.shape)
    positions=np.array(c['start'][:2])+np.linspace(0,1.6,1601)[:,None]*axis(c['start'][2])
    exact_clear=float((world.distance(positions)-p.footprint_radius).min())
    snapshots=[];saved={};initial_faces=None
    for advance in [0.,.2,.4]:
        state=np.array(c['start']);state[:2]+=advance*axis(state[2])
        if advance:
            pose=p.sensor_pose(state);angles=np.arange(p.sensor.n_rays)*p.sensor.fov/p.sensor.n_rays
            ranges=world.raycast(pose[:2],angles+pose[2],p.sensor.range)
            det['grid'].integrate_scan(pose,angles,ranges,p.sensor.range,p.sensor.range_min)
        m=gate.scene(state,det['grid']);m.primitive_extension=m.window_extension=True;n=gate._n_obstacle_faces
        obs=type(m.faces)(*(getattr(m.faces,k)[:n] for k in KEYS));front=type(m.faces)(*(getattr(m.faces,k)[n:] for k in KEYS))
        if not advance:initial_faces=obs
        fields={}
        for name,faces,windows in [('M4',m.faces,[]),('M5',m.faces,m.corners),('obstacle_M4',obs,[]),('obstacle_M5',obs,m.corners),('frontier',front,[])]:
            model=Scene(v,faces,None,gate.clearance,gate.horizon,corners=windows);model.primitive_extension=model.window_extension=True
            fields[name]=model.hj_margin(z).reshape(ss.shape)*p.units.length
        if advance:
            fresh_gate=make_filter(p,kind,v,**kw);fresh=fresh_gate.scene(state,det['grid']);fresh.primitive_extension=fresh.window_extension=True
            fields['fresh_M5']=fresh.hj_margin(z).reshape(ss.shape)*p.units.length
            fresh_obs=type(fresh.faces)(*(getattr(fresh.faces,k)[:fresh_gate._n_obstacle_faces] for k in KEYS))
            fresh_model=Scene(v,fresh_obs,None,gate.clearance,gate.horizon,corners=fresh.corners);fresh_model.primitive_extension=fresh_model.window_extension=True
            fields['fresh_obstacle_M5']=fresh_model.hj_margin(z).reshape(ss.shape)*p.units.length;fresh_gate.close()
        i,j,inside=det['grid'].world_to_cell(xy[50]);maplabels=np.zeros(len(s),int);maplabels[inside]=det['grid'].state()[i[inside],j[inside]]
        summary={}
        for k,a in fields.items():
            good=(a>0)&(clear>0);labs,_=label(good,structure=np.ones((3,3)));entry=labs[:,np.argmin(abs(s+.6))];exit=labs[:,np.argmin(abs(s-.5))]
            summary[k]=dict(center_nonpositive_s=intervals(s,a[50]<=0),fully_nonpositive_cross_sections=intervals(s,np.max(a,axis=0)<=0),positive_slice_connected=bool(set(entry[entry>0])&set(exit[exit>0])))
        snapshots.append(dict(advance_m=advance,faces=n,windows=len(m.corners),known_center_s=intervals(s,maplabels==1),fields=summary))
        rect_center=np.full(len(s),np.inf)
        for center,hl,hw,beta in obs.rectangles():
            rel=xy[50]/p.units.length-center
            rect_center=np.minimum(rect_center,np.maximum(abs(rel@axis(beta))-hl,np.sqrt(v.alpha)*(abs(rel@axis(beta+np.pi/2))-hw)))
        snapshots[-1]['rectangle_center_occupied_s']=intervals(s,rect_center<=0)
        if advance:snapshots[-1]['max_fresh_cached_margin_difference_m']=float(abs(fields['fresh_M5']-fields['M5']).max())
        if not advance:
            saved.update(fields);saved['initial_map_labels']=maplabels
            rect_terminal=np.full(ss.shape,np.inf)
            for center,hl,hw,beta in obs.rectangles():
                rel=xy/p.units.length-center;u=axis(beta);nn=axis(beta+np.pi/2)
                rect_terminal=np.minimum(rect_terminal,np.maximum(abs(rel@u)-hl,np.sqrt(v.alpha)*(abs(rel@nn)-hw)))
            saved['rectangle_terminal']=rect_terminal
            snapshots[-1]['rectangle_center_occupied_s']=intervals(s,rect_terminal[50]<=0)
        saved[f'frontier_scan_{int(advance*100)}']=fields['frontier'][50]
        print('scan',advance,json.dumps(summary['frontier']),flush=True)
    physical_gap=abs((np.array(c['boxes'][0]['center'])-c['boxes'][1]['center'])@normal)-sum(b['half'][1] for b in c['boxes'])
    record=dict(case=c,physical_inner_gap_m=float(physical_gap),cspace_inner_gap_m=float(physical_gap-2*p.footprint_radius),
                straight_path_length_m=1.6,straight_u0_min_clearance_m=exact_clear,snapshots=snapshots,
                caveat='XY connectivity is a fixed-heading sampled-slice diagnostic, not a dynamic path certificate. Extra scans are collected along the independently checked straight path.')
    out=Path('outputs/experiment_a1_audit');out.mkdir(parents=True,exist_ok=True)
    np.savez_compressed(out/'burger_A15_corridor.npz',s=s,r=r,xy=xy,clear=clear,**saved,metadata=json.dumps(record))
    Path('benchmarks/results/experiment_a/a15_corridor.json').write_text(json.dumps(record,indent=2)+'\n')
    fig,axs=plt.subplots(1,2,figsize=(13,5.8));fig.subplots_adjust(left=.07,right=.98,top=.8,bottom=.23,wspace=.28)
    fig.suptitle('Burger A15 | Corridor narrowing and the initial observation frontier',x=.07,ha='left',fontsize=16,weight='bold',y=.97)
    fig.text(.07,.90,'Physical gap: 0.342 m; C-space gap: 0.094 m. Fixed initial heading. No runtime settings changed.',fontsize=10)
    ax=axs[0];ax.set_title('A  Initial geometry and M5 zero contour',loc='left',fontsize=11)
    with np.load('outputs/experiment_a1_overlay/burger_A15.npz') as a:
        ax.contour(a['xs'],a['ys'],a['true_clearance'],[0],colors=['#1672a4'],linewidths=1.4)
        ax.contour(a['xs'],a['ys'],a['after'],[0],colors=['#8d329e'],linewidths=1.5)
    for b in c['boxes']:
        from matplotlib.patches import Polygon
        ax.add_patch(Polygon(vertices(b['center'],*b['half'],b['yaw']),fc='#45515c'))
    for center,hl,hw,beta in initial_faces.rectangles():
        ax.add_patch(Polygon(vertices(np.asarray(center)*p.units.length,hl*p.units.length,hw*p.units.length,beta),facecolor='#d56b1c',alpha=.2))
    ax.plot(xy[50,:,0],xy[50,:,1],ls='--',c='#333',lw=1);ax.set(xlim=(-.8,.6),ylim=(-.6,.6),aspect='equal',xlabel='world x (m)',ylabel='world y (m)')
    ax=axs[1];ax.set_title('B  Margins along the corridor centerline',loc='left',fontsize=11)
    ax.plot(s,saved['M4'][50],c='#8d329e',ls='--',label='M4 (initial scan)');ax.plot(s,saved['M5'][50],c='#8d329e',label='M5 (initial scan)')
    ax.plot(s,saved['obstacle_M5'][50],c='#16856a',label='M5 without frontier contribution')
    ax.plot(s,saved['frontier_scan_20'],c='#b47b21',ls=':',label='Frontier after +0.20 m observation')
    ax.axhline(0,c='#777',lw=.8);ax.axvspan(-.314,-.243,color='#8d329e',alpha=.12)
    ax.set(xlim=(-.75,.3),ylim=(-.012,.045),xlabel='longitudinal coordinate s (m)',ylabel='HJ margin scaled to m');ax.legend(fontsize=8,loc='upper left')
    handles=[Line2D([],[],color='#1672a4',label='Physical C-space boundary'),Line2D([],[],color='#8d329e',label='M5 zero contour'),Line2D([],[],color='#d56b1c',label='Detected rectangles (orange fill)'),Line2D([],[],color='#333',ls='--',label='Corridor centerline')]
    fig.legend(handles=handles,loc='lower center',bbox_to_anchor=(.5,.08),ncol=2,frameon=False,fontsize=9)
    fig.text(.07,.025,'The INITIAL positive XY slice remains connected; this does not certify a dynamically feasible path in the estimated field. Margins are not distances to BRT contours.',fontsize=8)
    dest=Path('../docs/figures/a1_audit/burger_A15_corridor');fig.savefig(dest.with_suffix('.png'),dpi=180);fig.savefig(dest.with_suffix('.svg'));plt.close(fig);gate.close()
if __name__=='__main__':main()
