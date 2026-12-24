"""A continuous-time straight-control witness against the archived A16 overlay.

Uses exact constant a=omega=0 dynamics and a 1-Lipschitz signed-distance bound
between samples. Does not certify infinite-horizon safety or other start states.
"""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Circle
from scipy.interpolate import RegularGridInterpolator
from benchmarks.a_scenarios import load, load_profile, scene
from benchmarks.a1_gallery import vertices
from benchmarks.a1_plot_style import PHYSICAL, CSPACE, REFERENCE, FILLS, ROBOT
from benchmarks.a_theory_validation import write_json, sha

OUT=Path('benchmarks/results/experiment_a/a1_reference_witness')


def main():
    case=next(c for c in load()['cases'] if c['id']=='qbot_forward_A16')
    profile=load_profile(case['robot']);world=scene(case)['w'];start=np.array(case['start'])
    archive=Path('outputs/experiment_a1_overlay/qbot_forward_A16.npz')
    with np.load(archive) as data:
        xs,ys,reference,clearance=(data[k].copy() for k in ['xs','ys','reference','true_clearance'])
        meta=json.loads(str(data['metadata']))
    heading,speed=start[2:];forward=np.array([np.cos(heading),np.sin(heading)])
    requested=-.5*forward
    ix=int(np.argmin(abs(xs-requested[0])));iy=int(np.argmin(abs(ys-requested[1])))
    point=np.array([xs[ix],ys[iy]])  # An actual stored plot sample, no new value interpolation.
    horizon=meta['reference']['horizon_s']
    t=np.linspace(0,horizon,int(np.ceil(horizon/.0005))+1)
    path=point+t[:,None]*speed*forward
    d=world.distance(path)-profile.footprint_radius
    between_sample_bound=speed*np.max(np.diff(t))/2
    lower=float(d.min()-between_sample_bound)
    assert reference[iy,ix]<0 and lower>0
    actual_start_path=start[:2]+t[:,None]*speed*forward
    actual_start_clear=world.distance(actual_start_path)-profile.footprint_radius
    # Exact gap for these two collinear, equal-thickness boxes.
    b0,b1=case['boxes'];gap=float(np.linalg.norm(np.subtract(b1['center'],b0['center']))-b0['half'][0]-b1['half'][0])
    origin_value=float(RegularGridInterpolator((ys,xs),reference)([[0.,0.]])[0])
    result=dict(case=case['id'],source_archive=str(archive),archive_sha256=sha(archive),
        source_sha256=sha(Path(__file__)),physical_gap_m=gap,robot_diameter_m=2*profile.footprint_radius,
        center_gap_width_m=gap-2*profile.footprint_radius,physical_horizon_s=horizon,
        state_xy_theta_v=[*map(float,point),float(heading),float(speed)],
        control_a_omega=[0.,0.],stored_plot_indices_yx=[iy,ix],
        archived_reference_value=float(reference[iy,ix]),sample_dt_s=float(np.diff(t).max()),
        sampled_min_clearance_m=float(d.min()),between_sample_bound_m=float(between_sample_bound),
        continuous_clearance_lower_bound_m=lower,
        continuous_value_lower_bound_model=lower/profile.units.length,
        archive_origin_value_bilinear=origin_value,
        actual_start_straight_min_clearance_m=float(actual_start_clear.min()),
        scope='Finite archived physical horizon only. Known physical geometry including room walls, circular footprint, admissible constant controls. This witness begins before the gap at the recorded point, not at the original scenario start. It disproves the archived numerical unsafe classification there, not convergence to a specified discrete J_h. No claim about infinite-horizon viability or sole numerical error source.')
    OUT.mkdir(parents=True,exist_ok=True);write_json(OUT/'qbot_forward_A16.json',result)
    fig,axs=plt.subplots(1,2,figsize=(12.6,5.7));fig.subplots_adjust(left=.07,right=.97,bottom=.22,top=.80,wspace=.30)
    fig.suptitle('forward-only QBot A16 | A safe straight passage inside the blue numerical region',fontsize=14,weight='bold',y=.97)
    fig.text(.07,.90,f'Witness state: ({point[0]:.3f}, {point[1]:.3f}) m; heading {np.rad2deg(heading):.1f} deg; speed {speed:.3f} m/s; a = 0, omega = 0',fontsize=10)
    ax=axs[0];ax.set_title('Archived physical numerical reference, T = 3.224 s',fontsize=11)
    ax.contourf(xs,ys,(reference<0).astype(int),levels=[-.5,.5,1.5],colors=['white',FILLS[1]])
    ax.contour(xs,ys,reference,levels=[0],colors=[REFERENCE],linestyles='--',linewidths=1.4)
    ax.contour(xs,ys,clearance,levels=[0],colors=[CSPACE],linewidths=1.2)
    for b in world.boxes:ax.add_patch(Polygon(vertices(b.center,*b.half,b.yaw),facecolor=PHYSICAL,edgecolor=PHYSICAL,zorder=3))
    ax.plot(*path.T,color='#158054',lw=2.2,label='Admissible straight trajectory',zorder=5)
    ax.plot(*point,'o',color=ROBOT,ms=5,zorder=6)
    ax.add_patch(Circle(point,profile.footprint_radius,fill=False,edgecolor=ROBOT,lw=1.4,zorder=6))
    ax.annotate(f'Stored reference\n{reference[iy,ix]:.4f} < 0',xy=point,xytext=(.60,-.88),fontsize=9,arrowprops=dict(arrowstyle='->',color=ROBOT),color=ROBOT)
    ax.set(xlim=(-1.5,1.25),ylim=(-1.3,1.8),aspect='equal',xlabel='world x (m)',ylabel='world y (m)');ax.legend(loc='upper left',fontsize=8)
    ax=axs[1];ax.set_title('Footprint clearance along that exact trajectory',fontsize=11)
    ax.plot(t,d*100,color='#158054',lw=2,label='Distance to physical obstacles minus radius')
    ax.axhline(0,color=ROBOT,lw=1.2);ax.axhline(lower*100,color='#555',ls='--',label=f'Continuous-time lower bound: {lower*100:.2f} cm')
    ax.set(xlabel='physical time (s)',ylabel='clearance (cm)',xlim=(0,horizon));ax.grid(alpha=.2);ax.legend(fontsize=8)
    fig.text(.07,.12,f'Physical gap: {gap:.3f} m; robot diameter: {2*profile.footprint_radius:.3f} m. A forward-only robot can traverse this opening.',fontsize=10)
    fig.text(.07,.075,'Bound: min sampled clearance - speed * max(sample dt) / 2 > 0, using 1-Lipschitz signed distance. Includes room walls.',fontsize=9)
    fig.text(.07,.035,'Finite-horizon counterexample to the archived numerical classification; not an infinite-horizon or original-start trajectory certificate.',fontsize=9)
    fig.savefig(OUT/'qbot_forward_A16.png',dpi=170);plt.close(fig)
    print(json.dumps(result,indent=2))

if __name__=='__main__':main()
