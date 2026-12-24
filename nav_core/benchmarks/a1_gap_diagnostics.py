"""Cross-check independent A1 gap certificates and plot concrete counterexamples."""
import json
from pathlib import Path
import numpy as np
from benchmarks.a_scenarios import load_profile,scene
from benchmarks.a1_gap_certificates import BASE,OUT,segment,prefix_clearance
from benchmarks.a1_reference_witnesses import circle_clearance
from benchmarks.a_theory_validation import write_json,sha
from nav_core.sim.world import World,Box


def disk_check(points,heading,speed,amax,wmax,world,radius):
    # |p(t)-[p0+v0*t*e(theta0)]| <= (amax+v0*wmax)*t^2/2.
    # Follows from |v-v0|<=amax*t and |e(theta)-e(theta0)|<=wmax*t.
    times=np.arange(.001,2.001,.001);error=.5*(amax+speed*wmax)*times**2
    offsets=(speed*times)[:,None]*np.array([np.cos(heading),np.sin(heading)])
    best=np.zeros(len(points));when=np.zeros(len(points))
    for start in range(0,len(points),64):
        centers=points[start:start+64,None,:]+offsets[None,:,:]
        upper=(world.distance(centers.reshape(-1,2)).reshape(len(centers),len(times))-radius)+error
        kk=upper.argmin(1);best[start:start+len(centers)]=upper[np.arange(len(centers)),kk];when[start:start+len(centers)]=times[kk]
    return best,when


def main():
    summary=json.loads((OUT/'summary.json').read_text());audit=dict(cases={},source_sha256=sha(Path(__file__)),selected={})
    for meta in summary['cases']:
        name=meta['id']
        if meta['status']!='complete':continue
        saved=json.loads((BASE/(name+'.json')).read_text());r=json.loads((OUT/(name+'.json')).read_text());world=scene(saved['case'])['w'];p=load_profile(r['robot'])
        rows=[q for q in r['states'] if q['label']=='unavoidable_collision']
        # Check each stored interval enclosure using the independent world API.
        for q in rows:
            w=q['unsafe'];lo=np.array(w['reachable_position_lower_local_m']);hi=np.array(w['reachable_position_upper_local_m']);box=world.boxes[w['box_index']]
            corners=np.array([[lo[0],lo[1]],[lo[0],hi[1]],[hi[0],lo[1]],[hi[0],hi[1]]]);c,s=np.cos(box.yaw),np.sin(box.yaw)
            physical=corners@np.array([[c,s],[-s,c]])+box.center
            check=box.distance(physical)-p.footprint_radius
            assert check.max() < -1e-7 and abs(check.max()-w['clearance_upper_m'])<1e-10
        if rows:
            points=np.array([q['xy_m'] for q in rows]);best,when=disk_check(points,r['slice_heading_rad'],r['slice_speed_m_s'],p.phys.get('a_max',0),p.phys['w_max'],world,p.footprint_radius)
        else:best=when=np.array([])
        audit['cases'][name]=dict(interval_corner_checks=len(rows),independent_disk_confirmed=int(np.sum(best<-1e-7)),
            disk_checks=[dict(index=q['index'],time_s=float(t),clearance_upper_m=float(u)) for q,t,u in zip(rows,when,best)])
        if name not in ['burger_A01','burger_A09']:continue
        # Select the strongest corner-ROI disk counterexample for the figure.
        eligible=np.array([q['corner_roi'] for q in rows])&(best<-1e-7);k=int(np.argmin(np.where(eligible,best,np.inf)))
        example=dict(state=rows[k],time_s=float(when[k]),clearance_upper_m=float(best[k]),heading_rad=r['slice_heading_rad'],speed_m_s=r['slice_speed_m_s'])
        example['radius_m']=float(.5*r['slice_speed_m_s']*p.phys['w_max']*when[k]**2)
        example['center_m']=(np.array(rows[k]['xy_m'])+r['slice_speed_m_s']*when[k]*np.array([np.cos(r['slice_heading_rad']),np.sin(r['slice_heading_rad'])])).tolist()
        scale=saved['grid']['physical_length_per_model']
        rects=World([Box(tuple(np.array(q['center'])*scale),(q['half_length']*scale,q['half_width']*scale),q['beta']) for q in saved['rectangles']])
        # A separate safety witness in represented C-space would isolate geometry.
        # Failure of this limited search establishes nothing.
        point=np.array(example['state']['xy_m'])[None,:];found=None
        for duration in np.linspace(.05,4.,80):
            if found:break
            for omega in np.linspace(-1,1,17):
                offsets,th,v,err=segment(r['slice_heading_rad'],.1,omega,0.,duration,dt=.002)
                prefix=prefix_clearance(point,offsets,err,rects,0.)[0]
                if prefix<=1e-7:continue
                for finalomega in [-1.,-.75,-.5,-.25,.25,.5,.75,1.]:
                    d,_,_=circle_clearance(point+offsets[-1],th,finalomega,v,0.,rects)
                    if d[0]>1e-7:
                        found=dict(prefix_duration_s=float(duration),prefix_omega_rad_s=float(omega),final_omega_rad_s=finalomega,clearance_lower_m=float(min(prefix,d[0])));break
                if found:break
        example['represented_geometry_safe_witness']=found
        # Read the same-node independent ODP controls, without interpolation.
        i,j=example['state']['index'];kt=saved['grid']['shape'][-1]  # actual index read below
        with np.load(BASE/(name+'.npz')) as z:kt=int(z['start_indices'][1])*2
        example['odp']={}
        for geom in ['physical','detected_linear']:
            f=Path('outputs/a1_odp_reference/returned/results')/(name+'__'+geom+'__fine_medium__T4.npz')
            with np.load(f) as z:example['odp'][geom]=float(z['value'][i*2,j*2,kt])
        audit['selected'][name]=example
        print(name,'selected',example,flush=True)
    write_json(OUT/'cross_checks.json',audit);plot(audit)


def plot(audit):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Polygon,Circle,Patch
    from matplotlib.lines import Line2D
    from benchmarks.a1_gallery import vertices
    from benchmarks import a1_plot_style as s
    fig,axs=plt.subplots(2,2,figsize=(12,12))
    for col,(name,e) in enumerate(audit['selected'].items()):
        r=json.loads((BASE/(name+'.json')).read_text());q=json.loads((OUT/(name+'.json')).read_text());scale=r['grid']['physical_length_per_model']
        with np.load(BASE/(name+'.npz')) as z:x=z['x']*scale;y=z['y']*scale;W=z['W_start'];ell=z['physical_clearance']
        world=scene(r['case'])['w'];xy=np.array(e['state']['xy_m']);center=np.array(e['center_m']);rad=e['radius_m']
        for row in range(2):
            ax=axs[row,col]
            ax.pcolormesh(x,y,(W<0).T,cmap=ListedColormap(['white',s.FILLS[2]]),vmin=0,vmax=1,shading='nearest',alpha=.65)
            ax.contour(x,y,W.T,levels=[0],colors=[s.METHOD],linestyles='--',linewidths=1.4)
            ax.contour(x,y,ell.T,levels=[0],colors=[s.CSPACE],linestyles=':',linewidths=1.4)
            for b in world.boxes:ax.add_patch(Polygon(vertices(b.center,*b.half,b.yaw),facecolor=s.PHYSICAL,zorder=3))
            for b in r['rectangles']:ax.add_patch(Polygon(vertices(np.array(b['center'])*scale,b['half_length']*scale,b['half_width']*scale,b['beta']),fill=False,edgecolor=s.DETECTED,lw=1,zorder=4))
            if row==0:
                for label,color,marker in [('safe_witness','#368449','o'),('unavoidable_collision',s.ROBOT,'x'),('unresolved','#ba8c25','.')]:
                    pts=np.array([v['xy_m'] for v in q['states'] if v['label']==label])
                    if len(pts):ax.scatter(*pts.T,c=color,marker=marker,s=18,zorder=8)
                ax.set(xlim=(x[0],x[-1]),ylim=(y[0],y[-1]))
                c=q['counts']['all'];ax.set_title(f'{name.replace("burger_","Burger ")} | updated field and gap classifications\nSafe {c["safe"]}; unavoidable {c["unsafe"]}; unresolved {c["unresolved"]}',fontsize=11)
            else:
                ax.add_patch(Circle(center,rad,facecolor='#edb3b6',edgecolor=s.ROBOT,alpha=.65,zorder=6))
                ax.plot(*xy,marker='x',c=s.ROBOT,ms=10,mew=2,zorder=9);ax.plot([xy[0],center[0]],[xy[1],center[1]],c=s.ROBOT,lw=1.3,zorder=7)
                half=max(.12,rad*2.5);mid=(xy+center)/2;ax.set(xlim=(mid[0]-half,mid[0]+half),ylim=(mid[1]-half,mid[1]+half))
                ax.set_title(f'All-control position enclosure at t = {e["time_s"]:.3f} s\nclearance upper bound = {e["clearance_upper_m"]*1000:.2f} mm; W = {e["state"]["method_value"]:.4f}',fontsize=11)
            ax.set(aspect='equal',xlabel='world x (m)',ylabel='world y (m)')
    handles=[Patch(facecolor=s.PHYSICAL,label='Physical obstacle'),Line2D([],[],color=s.CSPACE,ls=':',label='Physical C-space obstacle boundary'),
        Line2D([],[],color=s.DETECTED,label='Detected rectangle approximation'),Patch(facecolor=s.FILLS[2],edgecolor=s.METHOD,label='Updated W < 0; dashed outline W = 0'),
        Line2D([],[],color='#368449',marker='o',ls='',label='Independent safe trajectory found'),Line2D([],[],color=s.ROBOT,marker='x',ls='',label='Collision unavoidable for all controls'),
        Line2D([],[],color='#ba8c25',marker='.',ls='',label='Unresolved by either certificate'),Patch(facecolor='#edb3b6',edgecolor=s.ROBOT,label='Outer bound on all reachable positions')]
    fig.suptitle('A1 gaps: independent safe witnesses AND physical collision counterexamples',fontsize=14)
    fig.legend(handles=handles,loc='lower center',bbox_to_anchor=(.5,.025),ncol=2,frameon=False,fontsize=9)
    fig.text(.5,.009,'Pink disks enclose every admissible control at the stated time and lie wholly inside physical C-space collision.',ha='center',fontsize=9)
    fig.tight_layout(rect=(0,.17,1,.95),h_pad=3.0);fig.savefig(OUT/'burger_counterexamples.png',dpi=175);plt.close(fig)


    fig,axs=plt.subplots(1,2,figsize=(12,6.3))
    for ax,(name,e) in zip(axs,audit['selected'].items()):
        r=json.loads((BASE/(name+'.json')).read_text());scale=r['grid']['physical_length_per_model']
        with np.load(BASE/(name+'.npz')) as z:x=z['x']*scale;y=z['y']*scale;ell=z['physical_clearance']
        ax.pcolormesh(x,y,(ell<0).T,cmap=ListedColormap(['white','#e3e7ea']),vmin=0,vmax=1,shading='nearest')
        ax.contour(x,y,ell.T,levels=[0],colors=[s.CSPACE],linestyles=':',linewidths=1.3)
        for b in scene(r['case'])['w'].boxes:ax.add_patch(Polygon(vertices(b.center,*b.half,b.yaw),facecolor=s.PHYSICAL,zorder=3))
        for b in r['rectangles']:ax.add_patch(Polygon(vertices(np.array(b['center'])*scale,b['half_length']*scale,b['half_width']*scale,b['beta']),facecolor='#f5d9bb',edgecolor=s.DETECTED,alpha=.8,zorder=4))
        w=e['represented_geometry_safe_witness'];point=np.array(e['state']['xy_m'])
        offsets,th,v,_=segment(e['heading_rad'],e['speed_m_s'],w['prefix_omega_rad_s'],0.,w['prefix_duration_s'],dt=.002)
        end=point+offsets[-1];radius=v/w['final_omega_rad_s'];phase=th+np.sign(radius)*np.linspace(0,2*np.pi,1025)
        circle=end+radius*np.column_stack([np.sin(phase)-np.sin(th),-np.cos(phase)+np.cos(th)])
        trajectory=np.vstack([point+offsets,circle]);ax.plot(*trajectory.T,c='#368449',lw=2,zorder=7);ax.plot(*point,'x',c=s.ROBOT,ms=9,mew=2,zorder=8)
        lo=trajectory.min(0)-.05;hi=trajectory.max(0)+.05;middle=(lo+hi)/2;half=max(hi-lo)/2
        ax.set(xlim=(middle[0]-half,middle[0]+half),ylim=(middle[1]-half,middle[1]+half),aspect='equal',xlabel='world x (m)',ylabel='world y (m)')
        ax.set_title(f'{name.replace("burger_","Burger ")} | same state, different geometry\nRectangles-safe clearance >= {w["clearance_lower_m"]*1000:.2f} mm',fontsize=11)
    fig.suptitle('A safe path for represented rectangles is unsafe for the physical scene',fontsize=14)
    fig.legend(handles=[Patch(facecolor=s.PHYSICAL,label='Physical obstacle'),Line2D([],[],color=s.CSPACE,ls=':',label='Physical C-space obstacle boundary'),Patch(facecolor='#e3e7ea',label='Physical C-space collision region'),Patch(facecolor='#f5d9bb',edgecolor=s.DETECTED,label='Represented C-space rectangles'),Line2D([],[],color='#368449',label='Certified safe ONLY for rectangles')],loc='lower center',bbox_to_anchor=(.5,.035),ncol=2,frameon=False,fontsize=9)
    fig.text(.5,.014,'No robot-radius inflation is applied twice: orange rectangles are already C-space targets. Gray includes the physical footprint.',ha='center',fontsize=9)
    fig.tight_layout(rect=(0,.17,1,.94));fig.savefig(OUT/'represented_vs_physical.png',dpi=180);plt.close(fig)


if __name__=='__main__':main()
