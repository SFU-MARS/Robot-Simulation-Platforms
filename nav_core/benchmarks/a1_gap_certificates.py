"""Audit saved A1 gaps using independent safe paths and collision enclosures.

No PDE values enter either certificate. Unsuccessful searches stay unresolved.
"""
import argparse
import json
from pathlib import Path
import numpy as np
from benchmarks.a_scenarios import load_profile, scene
from benchmarks.a_theory_validation import sha, write_json
from benchmarks.a1_reference_witnesses import circle_clearance

BASE=Path('benchmarks/results/experiment_a/a1_detection_free')
OUT=Path('benchmarks/results/experiment_a/a1_gap_certificates')


def trig_range(center, half):
    lo,hi=center-half,center+half
    low=min(np.cos(lo),np.cos(hi));high=max(np.cos(lo),np.cos(hi))
    if np.ceil(lo/(2*np.pi))<=np.floor(hi/(2*np.pi)):high=1.
    if np.ceil((lo-np.pi)/(2*np.pi))<=np.floor((hi-np.pi)/(2*np.pi)):low=-1.
    return low,high


def unavoidable(points,heading,speed,profile,world,dt=.01,horizon=2.):
    """Outer-bound all admissible positions, in each obstacle's local frame.

    At time s, theta lies in theta0 +/- wmax*s and v in the clipped acceleration
    envelope. Interval-integrate each velocity component over each time slab.
    If the four corners of that outer rectangle are strictly inside one convex
    disk-inflated box, EVERY control is in collision at that time.
    """
    n=len(points);times=np.full(n,np.nan);witness=[None]*n
    wmax=profile.phys['w_max'];amax=profile.phys.get('a_max',0.)
    vmin=profile.phys.get('v_min',speed);vmax=profile.phys.get('v_max',speed)
    for bi,box in enumerate(world.boxes):
        local=box.to_local(points);lower=np.zeros(2);upper=np.zeros(2)
        for step in range(1,int(round(horizon/dt))+1):
            t=step*dt;vl=max(vmin,speed-amax*t);vh=min(vmax,speed+amax*t)
            for axis,shift in enumerate([0.,np.pi/2]):
                cmin,cmax=trig_range(heading-box.yaw-shift,wmax*t)
                products=[vl*cmin,vl*cmax,vh*cmin,vh*cmax]
                lower[axis]+=dt*min(products);upper[axis]+=dt*max(products)
            idx=np.flatnonzero(np.isnan(times))
            if not len(idx):break
            offsets=np.array([[lower[0],lower[1]],[lower[0],upper[1]],[upper[0],lower[1]],[upper[0],upper[1]]])
            corners=local[idx,None,:]+offsets[None,:,:]
            q=abs(corners)-np.asarray(box.half)
            sdf=np.linalg.norm(np.maximum(q,0),axis=2)+np.minimum(q.max(2),0)-profile.footprint_radius
            upper_clearance=sdf.max(1);bad=upper_clearance < -1e-7
            for k,uc in zip(idx[bad],upper_clearance[bad]):
                times[k]=t;witness[k]=dict(time_s=t,box_index=bi,clearance_upper_m=float(uc),
                    reachable_position_lower_local_m=(local[k]+lower).tolist(),reachable_position_upper_local_m=(local[k]+upper).tolist())
    return times,witness


def segment(heading,speed,omega,accel,duration,dt=.01):
    n=max(1,int(np.ceil(duration/dt)));t=np.linspace(0,duration,n+1)
    phase=heading+omega*t
    if abs(omega)<1e-12:
        offsets=(speed*t+.5*accel*t*t)[:,None]*np.array([np.cos(heading),np.sin(heading)])
    else:
        xx=((speed+accel*t)*np.sin(phase)-speed*np.sin(heading))/omega+accel*(np.cos(phase)-np.cos(heading))/omega**2
        yy=(-(speed+accel*t)*np.cos(phase)+speed*np.cos(heading))/omega+accel*(np.sin(phase)-np.sin(heading))/omega**2
        offsets=np.column_stack([xx,yy])
    error=max(speed,speed+accel*duration)*(duration/n)/2
    return offsets,float(phase[-1]),speed+accel*duration,error


def prefix_clearance(points,offsets,error,world,radius):
    result=np.empty(len(points))
    for start in range(0,len(points),128):
        pp=points[start:start+128,None,:]+offsets[None,:,:]
        d=world.distance(pp.reshape(-1,2)).reshape(len(pp),len(offsets))-radius
        result[start:start+len(pp)]=d.min(1)-error
    return result


def run_case(path,out,prefix=True):
    r=json.loads(path.read_text());name=path.stem;profile=load_profile(r['robot']);world=scene(r['case'])['w']
    with np.load(path.with_suffix('.npz')) as a:z={k:a[k] for k in a.files}
    result=dict(id=name,robot=r['robot'],physical_reference_accepted=bool(r.get('physical_reference',{}).get('passed')),
        sources={str(p):sha(p) for p in [path,path.with_suffix('.npz'),Path(__file__),Path('benchmarks/a1_reference_witnesses.py'),Path('nav_core/sim/world.py'),Path('../robots')/(r['robot']+'.yaml')]},
        scope='Physical-free interior XY nodes at archived nearest initial heading/speed; unknown=free snapshot; certificate uses full physical scene, no PDE',states=[])
    if 'physical_start' not in z:
        result.update(status='missing_physical_field',counts={});write_json(out/(name+'.json'),result);return result
    unit=r['grid']['physical_length_per_model'];kv,kt=z['start_indices'];heading=float(z['theta'][kt]);speed=float(z['speeds'][kv])*profile.units.length/profile.units.time
    mask=(z['W_start']>=0)&(z['physical_start']<0)&(z['physical_clearance']>=0);mask[[0,-1]]=False;mask[:,[0,-1]]=False
    ii,jj=np.where(mask);points=np.column_stack([z['x'][ii],z['y'][jj]])*unit
    result.update(status='complete',slice_heading_rad=heading,slice_speed_m_s=speed,control_search=dict(circle_omega_fractions='+-[0.10,0.11,...,1.00]',prefix=prefix,enclosure_dt_s=.01,enclosure_horizon_s=2.))
    n=len(points);labels=np.zeros(n,int);safe=[None]*n;circle_margins=np.full(n,-np.inf)
    domainlo=np.array([z['x'][0],z['y'][0]])*unit;domainhi=np.array([z['x'][-1],z['y'][-1]])*unit
    wmax=profile.phys['w_max'];robotradius=profile.footprint_radius
    for omega in wmax*np.r_[-np.linspace(.1,1,91),np.linspace(.1,1,91)]:
        d,centers,radius=circle_clearance(points,heading,omega,speed,robotradius,world)
        for k in np.flatnonzero((d>1e-7)&(d>circle_margins)):
            circle_margins[k]=d[k];labels[k]=1
            safe[k]=dict(type='circle',omega_rad_s=float(omega),accel_m_s2=0.,clearance_lower_m=float(d[k]),
                inside_old_domain=bool(np.all(centers[k]-radius>=domainlo)&np.all(centers[k]+radius<=domainhi)))
    times,unsafe=unavoidable(points,heading,speed,profile,world)
    assert not np.any((labels==1)&np.isfinite(times)), 'Conflicting independent certificates'
    labels[np.isfinite(times)]=2
    print(name,'stage1',n,'safe',int((labels==1).sum()),'unsafe',int((labels==2).sum()),'pending',int((labels==0).sum()),flush=True)
    # A certified finite arc (or braking arc) followed by an exact safe circle.
    specs=[]
    if 'a_max' in profile.phys and speed>profile.phys['v_min']+1e-10:
        brake=(speed-profile.phys['v_min'])/profile.phys['a_max']
        specs += [(float(w),-profile.phys['a_max'],brake) for w in wmax*np.linspace(-1,1,9)]
    specs += [(float(w),0.,float(t)) for t in np.linspace(.125/wmax,4/wmax,24) for w in wmax*np.linspace(-1,1,9)]
    if prefix:
        for omega,accel,duration in specs:
            idx=np.flatnonzero(labels==0)
            if not len(idx):break
            offsets,th,vend,err=segment(heading,speed,omega,accel,duration)
            low=prefix_clearance(points[idx],offsets,err,world,robotradius)
            idx=idx[low>1e-7];low=low[low>1e-7]
            if not len(idx):continue
            ends=points[idx]+offsets[-1]
            for finalomega in wmax*np.r_[-np.linspace(.2,1,9),np.linspace(.2,1,9)]:
                circle,centers,radius=circle_clearance(ends,th,finalomega,vend,robotradius,world)
                for q in np.flatnonzero((circle>1e-7)&(labels[idx]==0)):
                    k=idx[q];labels[k]=1
                    inprefix=np.all(points[k]+offsets.min(0)-err>=domainlo)&np.all(points[k]+offsets.max(0)+err<=domainhi)
                    incircle=np.all(centers[q]-radius>=domainlo)&np.all(centers[q]+radius<=domainhi)
                    safe[k]=dict(type='prefix_circle',prefix_omega_rad_s=omega,prefix_accel_m_s2=accel,prefix_duration_s=duration,
                        final_omega_rad_s=float(finalomega),final_speed_m_s=float(vend),clearance_lower_m=float(min(low[q],circle[q])),inside_old_domain=bool(inprefix&incircle))
    focus=np.array(r['case']['focus']);yaw=r['case']['rotation'];width=r['grid']['roi_half_model']*unit
    rel=points-focus;roi=(abs(rel[:,0]*np.cos(yaw)+rel[:,1]*np.sin(yaw))<=width)&(abs(-rel[:,0]*np.sin(yaw)+rel[:,1]*np.cos(yaw))<=width)
    observed=z['observed_center'][ii,jj]
    for k,(i,j) in enumerate(zip(ii,jj)):
        result['states'].append(dict(index=[int(i),int(j)],xy_m=points[k].tolist(),method_value=float(z['W_start'][i,j]),
            physical_reference_value=float(z['physical_start'][i,j]),observed_center=bool(observed[k]),corner_roi=bool(roi[k]),
            label=['unresolved','safe_witness','unavoidable_collision'][labels[k]],safe=safe[k],unsafe=unsafe[k]))
    result['counts']={key:dict(samples=int(sub.sum()),safe=int(np.sum(sub&(labels==1))),unsafe=int(np.sum(sub&(labels==2))),unresolved=int(np.sum(sub&(labels==0))))
        for key,sub in [('all',np.ones(n,bool)),('observed_center',observed),('corner_roi',roi),('observed_corner_roi',observed&roi)]}
    result['counts']['safe_in_old_domain']=sum(q is not None and q['inside_old_domain'] for q in safe)
    write_json(out/(name+'.json'),result)
    print('DONE',name,result['counts'],flush=True)
    return result


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--cases',nargs='*');ap.add_argument('--out',type=Path,default=OUT);ap.add_argument('--no-prefix',action='store_true');args=ap.parse_args()
    args.out.mkdir(parents=True,exist_ok=True);paths=[BASE/(n+'.json') for n in args.cases] if args.cases else sorted(BASE.glob('*_A??.json'))
    reports=[run_case(p,args.out,not args.no_prefix) for p in paths]
    write_json(args.out/'summary.json',dict(scope='Independent sufficient certificates only, not a global method guarantee; QBot physical iterates unaccepted',cases=[{k:v for k,v in r.items() if k!='states'} for r in reports]))


if __name__=='__main__':main()
