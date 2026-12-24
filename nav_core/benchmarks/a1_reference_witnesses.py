"""Independent geometric safety witnesses to audit two numerical references.

This diagnostic does not solve a PDE or alter any archived numerical field.
"""
import argparse
import json
from pathlib import Path
import numpy as np

from benchmarks.a_theory_validation import sha, write_json
from nav_core.sim.world import Box, World

BASE = Path('benchmarks/results/experiment_a/a1_detection_free')
DEFAULT_OUT = Path('benchmarks/results/experiment_a/a1_odp_reference')


def circle_clearance(points, heading, omega, speed, footprint, world):
    """Exact circle-to-filled-box distance minus disk footprint (meters).

    The radii attained by a connected filled rectangle form [r_min, r_max].
    Distance from the circle to that rectangle is the gap from its radius to
    this interval. Only positive values certify safety; no converse is used.
    """
    signed_radius = speed / omega
    radius = abs(signed_radius)
    centers = points + signed_radius*np.array([-np.sin(heading), np.cos(heading)])
    gap = np.full(len(points), np.inf)
    for box in world.boxes:
        local = abs(box.to_local(centers))
        rmin = np.linalg.norm(np.maximum(local-np.asarray(box.half), 0), axis=1)
        rmax = np.linalg.norm(local+np.asarray(box.half), axis=1)
        gap = np.minimum(gap, np.maximum.reduce([rmin-radius, radius-rmax, np.zeros(len(points))]))
    return gap-footprint, centers, radius


def run(manifest_path, results, out):
    manifest = json.loads(manifest_path.read_text())
    out.mkdir(parents=True, exist_ok=True)
    report = dict(scope='Independent exact circle geometry; same coarse-grid states, no interpolation; fixed initial-heading slice only',
                  certificate='Positive whole-circle clearance; all selected trajectories remain in original PDE XY domain; no disturbances',
                  thresholds_m=[1e-9, .001, .005, .01],
                  sources={str(manifest_path):sha(manifest_path), str(Path(__file__)):sha(Path(__file__))}, cases={})
    for case in manifest['cases']:
        name=case['id'];path=BASE/(name+'.npz')
        with np.load(path) as f:z={k:f[k] for k in f.files}
        unit=case['length_unit_m'];x=z['x']*unit;y=z['y']*unit
        X,Y=np.meshgrid(x,y,indexing='ij');points=np.column_stack([X.ravel(),Y.ravel()])
        heading=float(z['theta'][case['initial_theta_index']]);speed=case['dynamics_model']['v']*unit/case['time_unit_s']
        footprint=case['robot_radius_m'];wmax=case['dynamics_model']['wMax']/case['time_unit_s']
        world=World([Box(tuple(b['center']),tuple(b['half']),b['yaw']) for b in case['physical_boxes_m']])
        terminal=world.distance(points)-footprint
        np.testing.assert_allclose(terminal.reshape(X.shape)/unit,z['physical_clearance'],atol=2e-6,rtol=1e-7)
        margins=np.full(len(points),-np.inf);omegas=np.zeros(len(points));outside_best=np.full(len(points),-np.inf)
        # The search depends only on geometry/dynamics, never on either solver.
        controls=wmax*np.r_[-np.linspace(.1,1,91),np.linspace(.1,1,91)]
        for omega in controls:
            clearance,centers,radius=circle_clearance(points,heading,omega,speed,footprint,world)
            contained=((centers[:,0]-radius>=x[0]+1e-10)&(centers[:,0]+radius<=x[-1]-1e-10)&
                       (centers[:,1]-radius>=y[0]+1e-10)&(centers[:,1]+radius<=y[-1]-1e-10))
            outside_best=np.maximum(outside_best,clearance)
            improve=contained&(clearance>margins)
            margins[improve]=clearance[improve];omegas[improve]=omega
        margins=margins.reshape(X.shape);omegas=omegas.reshape(X.shape)
        interior=np.ones(X.shape,bool);interior[[0,-1]]=False;interior[:,[0,-1]]=False
        known_safe=interior&(margins>1e-9)
        assert np.all(terminal.reshape(X.shape)[known_safe]>0)
        fields={'old_stationary_physical':z['physical_start']}
        sources={str(path):sha(path), 'nav_core/sim/world.py':sha(Path('nav_core/sim/world.py'))}
        for job in manifest['jobs']:
            if job['geometry']!='physical':continue
            npz=results/(name+'__'+job['id']+'.npz');meta_path=npz.with_suffix('.json');meta=json.loads(meta_path.read_text())
            assert meta['npz_sha256']==sha(npz) and meta['contract']['manifest_sha256']==sha(manifest_path)
            assert meta['contract']['job']==job
            with np.load(npz) as a:
                stride=job['xy_factor'];kt=case['initial_theta_index']*job['theta_factor']
                np.testing.assert_allclose(a['x_model'][::stride],z['x'],atol=1e-12,rtol=0)
                np.testing.assert_allclose(a['y_model'][::stride],z['y'],atol=1e-12,rtol=0)
                np.testing.assert_allclose(a['theta'][kt],heading,atol=1e-12,rtol=0)
                fields[job['id']]=a['value'][::stride,::stride,kt].copy()
            sources[str(npz)]=meta['npz_sha256']
        tests={}
        known_collision=interior&(terminal.reshape(X.shape)<-1e-9)
        for key,values in fields.items():
            deficits=margins/unit-values
            tests[key]=dict(false_unsafe_by_clearance={str(t):int(np.sum(interior&(margins>t)&(values<0))) for t in report['thresholds_m']},
                max_clearance_of_false_unsafe_m=float(np.max(margins[known_safe&(values<0)])) if np.any(known_safe&(values<0)) else None,
                witness_value_bound_violations_gt_1e_3=int(np.sum(known_safe&(deficits>1e-3))),
                max_witness_value_bound_deficit=float(np.max(deficits[known_safe])),
                initial_collision_false_safe=int(np.sum(known_collision&(values>=0))),
                terminal_cap_violation_max=float(np.maximum(values-terminal.reshape(X.shape)/unit,0)[interior].max()))
        # Illustrative old-reference error corrected by fine ODP, maximize margin.
        odp=fields['physical__fine_medium__T4'];old=fields['old_stationary_physical']
        corrected=known_safe&(old<0)&(odp>=0)
        i,j=np.unravel_index(np.argmax(np.where(corrected,margins,-np.inf)),X.shape)
        assert corrected[i,j]
        w=dict(index=[int(i),int(j)],xy_m=[float(x[i]),float(y[j])],theta_rad=heading,
               omega_rad_s=float(omegas[i,j]),clearance_m=float(margins[i,j]),
               values={key:float(v[i,j]) for key,v in fields.items()})
        # Cross-check the independent radial-interval formula by dense sampling
        # and a Lipschitz error bound on representative + deterministic random states.
        rng=np.random.default_rng(20261224);indices=np.argwhere(known_safe)
        picked=indices[rng.choice(len(indices),min(32,len(indices)),replace=False)]
        picked=np.vstack([[i,j],picked]);checks=[];N=8192
        for ii,jj in picked:
            omega=omegas[ii,jj];radius=speed/omega;phase=heading+np.sign(omega)*np.arange(N)*2*np.pi/N
            trajectory=np.array([x[ii],y[jj]])+radius*np.column_stack([np.sin(phase)-np.sin(heading),-np.cos(phase)+np.cos(heading)])
            sampled=float(np.min(world.distance(trajectory)-footprint));lower=sampled-abs(radius)*np.pi/N
            exact=float(margins[ii,jj]);assert lower<=exact+1e-12 and exact<=sampled+1e-12
            checks.append(dict(index=[int(ii),int(jj)],analytic_clearance_m=exact,sampled_lower_m=lower,sampled_upper_m=sampled))
        both=known_safe&(old<0)&(odp<0)
        c=dict(heading_rad=heading,grid_shape=list(X.shape),controls_tested=len(controls),sources=sources,
               known_safe_by_clearance={str(t):int(np.sum(interior&(margins>t))) for t in report['thresholds_m']},
               full_scene_safe_without_domain_restriction=int(np.sum(interior&(outside_best.reshape(X.shape)>1e-9))),
               initial_collision_states=int(known_collision.sum()),tests=tests,
               both_false_unsafe=int(both.sum()),old_only_false_unsafe=int(corrected.sum()),
               odp_only_false_unsafe=int(np.sum(known_safe&(old>=0)&(odp<0))),
               representative=w,independent_sampling_checks=checks)
        c['counterexamples'] = [dict(index=[int(ii),int(jj)], xy_m=[float(x[ii]),float(y[jj])],
            theta_rad=heading, omega_rad_s=float(omegas[ii,jj]), clearance_m=float(margins[ii,jj]),
            old_value=float(old[ii,jj]), odp_T4=float(odp[ii,jj]),
            odp_T8=float(fields['physical__fine_medium__T8'][ii,jj]))
            for ii,jj in np.argwhere(known_safe & ((old<0)|(odp<0)))]
        report['cases'][name]=c
        # Plotting arrays are diagnostic only; raw fields remain untouched.
        np.savez_compressed(out/(name+'_witness_audit.npz'),x=x,y=y,clearance=margins,omega=omegas,known_safe=known_safe,**fields)
        plot(case,c,fields,x,y,margins,known_safe,out)
        print(name, 'known safe',c['known_safe_by_clearance'],'errors', {k:t['false_unsafe_by_clearance'] for k,t in tests.items()},'representative',w,flush=True)
    write_json(out/'independent_witness_audit.json',report)
    return report


def plot(case,report,fields,x,y,clearance,safe,out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Polygon,Patch
    from matplotlib.lines import Line2D
    from benchmarks.a1_gallery import vertices
    from benchmarks import a1_plot_style as s
    green='#e0f1df';red='#edb3b6';ink='#368449'
    fig,axs=plt.subplots(2,2,figsize=(11.5,12.5))
    keys=['old_stationary_physical','physical__fine_medium__T4','physical__fine_medium__T8']
    labels=['Original physical-reference | stationary','ODP medium / 5 mm / 6 deg | T = 4 s','ODP medium / 5 mm / 6 deg | T = 8 s']
    def geometry(ax):
        for b in case['physical_boxes_m']:ax.add_patch(Polygon(vertices(b['center'],*b['half'],b['yaw']),facecolor=s.PHYSICAL,zorder=4))
        ax.set(xlim=(x[0],x[-1]),ylim=(y[0],y[-1]),aspect='equal',xlabel='world x (m)',ylabel='world y (m)')
    for ax,key,label in zip(axs.flat,keys,labels):
        v=fields[key];category=(v<0).astype(int)+2*safe.astype(int)
        ax.pcolormesh(x,y,category.T,cmap=ListedColormap(['white',s.FILLS[1],green,red]),vmin=0,vmax=3,shading='nearest')
        ax.contour(x,y,v.T,levels=[0],colors=[s.REFERENCE],linewidths=1.2)
        geometry(ax);n=report['tests'][key]['false_unsafe_by_clearance']['1e-09']
        ax.set_title(f'{label}\nFalse-unsafe on independent safe set: {n}/{safe.sum()}',fontsize=11)
    ax=axs[1,1];w=report['representative'];x0,y0=w['xy_m'];theta=w['theta_rad'];radius=(case['dynamics_model']['v']*case['length_unit_m']/case['time_unit_s'])/w['omega_rad_s']
    phase=theta+np.sign(radius)*np.linspace(0,2*np.pi,2049)
    px=x0+radius*(np.sin(phase)-np.sin(theta));py=y0-radius*(np.cos(phase)-np.cos(theta))
    for key,color,ls in [('old_stationary_physical',s.FRONTIER,'--'),('physical__fine_medium__T4',s.REFERENCE,'-')]:
        ax.contour(x,y,fields[key].T,levels=[0],colors=[color],linestyles=ls,linewidths=1.5)
    geometry(ax);ax.plot(px,py,color=ink,lw=2,zorder=7);ax.plot(x0,y0,'x',color=s.ROBOT,ms=9,mew=2,zorder=8)
    ax.annotate('',xy=(x0+.05*np.cos(theta),y0+.05*np.sin(theta)),xytext=(x0,y0),arrowprops=dict(arrowstyle='->',color=s.ROBOT))
    ax.set_title(f'Independent safe circle: clearance {w["clearance_m"]*1000:.2f} mm\nOld V = {w["values"]["old_stationary_physical"]:.4f}; ODP V = {w["values"]["physical__fine_medium__T4"]:.4f}',fontsize=11)
    # A translated circle stays safe for position offsets smaller than clearance.
    from matplotlib.patches import Circle
    ax.add_patch(Circle((x0,y0),w['clearance_m'],facecolor=green,edgecolor=ink,alpha=.5,zorder=5))
    legend=[Patch(facecolor=s.PHYSICAL,label='Physical obstacle'),Patch(facecolor=green,label='Known-safe + numerical nonnegative'),
            Patch(facecolor=s.FILLS[1],label='Numerical negative; no safe certificate found'),Patch(facecolor=red,label='Known-safe + numerical negative (error)'),
            Line2D([],[],color=s.FRONTIER,ls='--',label='Old physical-reference V = 0'),Line2D([],[],color=s.REFERENCE,label='ODP V = 0 (last panel)'),
            Line2D([],[],color=ink,label='Safe periodic robot-center trajectory'),Patch(facecolor=green,edgecolor=ink,label='Certified translated-start neighborhood')]
    fig.suptitle(case['id'].replace('burger_','Burger ')+' | Independent safety knowledge audits both references',fontsize=14)
    fig.legend(handles=legend,loc='lower center',bbox_to_anchor=(.5,.045),ncol=2,frameon=False,fontsize=9)
    fig.text(.5,.012,f'All {safe.sum()} safe states: complete circle stays inside original PDE domain; full physical obstacles including walls.\n'
             f'Fixed heading = {np.degrees(report["heading_rad"]):.0f} deg; shared 10 mm evaluation nodes. Colored cells denote node samples, not whole-cell certificates.\n'
             'Circle heading varies; white/blue without a witness is inconclusive.',ha='center',fontsize=9)
    fig.tight_layout(rect=(0,.17,1,.96),h_pad=3.4)
    fig.savefig(out/(case['id']+'_independent_witnesses.png'),dpi=165);plt.close(fig)


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--manifest',type=Path,default=Path('outputs/a1_odp_reference/manifest.json'))
    ap.add_argument('--results',type=Path,default=Path('outputs/a1_odp_reference/returned/results'))
    ap.add_argument('--out',type=Path,default=DEFAULT_OUT)
    args=ap.parse_args();run(args.manifest,args.results,args.out)
