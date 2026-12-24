"""Plot validated ODP exports in world coordinates; never rerun the PDE here."""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.lines import Line2D
from matplotlib.patches import Patch, Polygon

from benchmarks import a1_plot_style as s
from benchmarks.a1_gallery import vertices
from fast_brt.odp_reference import terminal

SAFE = '#368449'


def plot_results(manifest, loaded, out):
    out = Path(out)
    plt.rcParams.update({'font.size': 10, 'axes.titlesize': 11, 'figure.facecolor': 'white'})
    for case in manifest['cases']:
        fields = loaded[case['id']]
        if 'physical__fine_medium__T4' not in fields:
            continue
        unit = case['length_unit_m']
        points = np.array([w['xy_m'] for w in case['safe_witnesses']])
        label = case['id'].replace('burger_', 'Burger ')

        def data(key):
            job, meta, a = fields[key]
            return job, meta, a, a['x_model']*unit, a['y_model']*unit, a['value'][:, :, case['initial_theta_index']*job['theta_factor']]

        def scene(ax, key, fill=True, witnesses=True, detected=False):
            job, meta, a, x, y, v = data(key)
            if fill:
                ax.pcolormesh(x, y, (v < 0).T, cmap=ListedColormap(['white', s.FILLS[1]]), vmin=0, vmax=1, shading='nearest', rasterized=True)
            if v.min() < 0 < v.max():
                ax.contour(x, y, v.T, levels=[0], colors=[s.REFERENCE], linewidths=1.6)
            ell = terminal(case, [a['x_model'], a['y_model'], a['theta'][:1]], 'physical')[:, :, 0]
            ax.contour(x, y, ell.T, levels=[0], colors=[s.CSPACE], linestyles=':', linewidths=1.2)
            for b in case['physical_boxes_m']:
                ax.add_patch(Polygon(vertices(b['center'], *b['half'], b['yaw']), facecolor=s.PHYSICAL, zorder=4))
            if detected:
                for r in case['detected_rectangles_model']:
                    ax.add_patch(Polygon(vertices(np.array(r['center'])*unit, r['half_length']*unit, r['half_width']*unit, r['beta']),
                                         fill=False, edgecolor=s.DETECTED, lw=1, zorder=5))
            if witnesses:
                bad = a['witness_values'] < 0
                for mask, color, marker in [(~bad, SAFE, 'o'), (bad, s.ROBOT, 'x')]:
                    if mask.any():
                        ax.scatter(*points[mask].T, c=color, marker=marker, s=22, linewidths=1.2, zorder=8)
            x0, y0, heading = case['initial_state_physical']
            ax.plot(x0, y0, marker='*', ms=10, color=s.INK, zorder=10)
            ax.annotate('', xy=(x0+.065*np.cos(heading), y0+.065*np.sin(heading)), xytext=(x0,y0),
                        arrowprops=dict(arrowstyle='->', color=s.INK, lw=1.5), zorder=10)
            ax.set(xlim=(x[0],x[-1]), ylim=(y[0],y[-1]), aspect='equal', xlabel='world x (m)', ylabel='world y (m)')
            ax.grid(alpha=.13)
            return v

        legend = [Patch(facecolor=s.PHYSICAL, label='Physical obstacle'),
                  Patch(facecolor=s.FILLS[1], edgecolor=s.REFERENCE, label='ODP BRT: V < 0; outline V = 0'),
                  Line2D([],[],color=s.CSPACE,ls=':',label='Physical C-space obstacle boundary'),
                  Line2D([],[],color=s.INK,marker='*',ls='',label='Initial position + heading arrow'),
                  Line2D([],[],color=SAFE,marker='o',ls='',label='Known-safe state: V >= 0'),
                  Line2D([],[],color=s.ROBOT,marker='x',ls='',label='Known-safe state: V < 0 (false-unsafe)')]
        _,_,a,_,_,_ = data('physical__fine_medium__T4')
        theta = np.degrees(a['theta'][case['initial_theta_index']*2])
        footer = (f'World-coordinate detail view | slice theta = {theta:.0f} deg; initial heading = '
                  f'{np.degrees(case["initial_state_physical"][2]):.1f} deg | v = 0.10 m/s, robot radius = {case["robot_radius_m"]:.3f} m\n'
                  'Finite-horizon numerical BRT; no primitive initializer. Known-safe witnesses are a selected subset, not all state samples.')
        pilot = [j for j in manifest['jobs'] if j['stage']=='pilot' and j['id'] in fields]
        fig, axs = plt.subplots(2,2,figsize=(11,12))
        for ax,job in zip(axs.flat,pilot):
            scene(ax,job['id'])
            meta=fields[job['id']][1]
            ax.set_title(f'{job["accuracy"]} | dx = {10/job["xy_factor"]:.0f} mm, dtheta = {12/job["theta_factor"]:.0f} deg\n'
                         f'False-unsafe witnesses: {meta["physical_false_unsafe_count"]}/{len(points)}')
        fig.suptitle(f'{label} | ODP scheme / grid comparison, T = 4 s',fontsize=15)
        fig.legend(handles=legend,loc='lower center',bbox_to_anchor=(.5,.044),ncol=2,frameon=False)
        fig.text(.5,.012,footer,ha='center',fontsize=9)
        fig.tight_layout(rect=(0,.15,1,.965), h_pad=3.8)
        fig.savefig(out/(case['id']+'.png'),dpi=160);plt.close(fig)

        controls = ['physical__fine_medium__T2', 'physical__fine_medium__T8', 'detected_linear__fine_medium__T4']
        if any(key not in fields for key in controls):
            continue
        # All panels use identical fine-grid nodes and world-coordinate limits.
        fig,axs=plt.subplots(2,2,figsize=(11,12))
        for ax,T in zip(axs.flat[:3],[2,4,8]):
            key=f'physical__fine_medium__T{T}'
            scene(ax,key)
            ax.set_title(f'Physical obstacles | T = {T} s\nFalse-unsafe witnesses: {fields[key][1]["physical_false_unsafe_count"]}/{len(points)}')
        ax=axs[1,1];key='physical__fine_medium__T4'
        physical=scene(ax,key,witnesses=False,fill=False,detected=True)
        _,_,_,x,y,detected=data('detected_linear__fine_medium__T4')
        category=(physical<0).astype(int)+2*(detected<0).astype(int)
        ax.pcolormesh(x,y,category.T,cmap=ListedColormap(s.FILLS),vmin=0,vmax=3,shading='nearest',zorder=-1)
        ax.contour(x,y,detected.T,levels=[0],colors=[s.METHOD],linestyles='--',linewidths=1.5)
        ax.set_title('T = 4 s | Target geometry / encoding\nPhysical (blue) vs detected rectangles (purple)')
        extra=[Line2D([],[],color=s.METHOD,ls='--',label='ODP detected-rectangle BRT, V = 0'),
               Line2D([],[],color=s.DETECTED,label='Detected rectangle approximation outline')]
        fig.suptitle(f'{label} | ODP horizon and target controls, medium / 5 mm / 6 deg',fontsize=14)
        fig.legend(handles=legend+extra,loc='lower center',bbox_to_anchor=(.5,.04),ncol=2,frameon=False)
        fig.text(.5,.009,'Blue-only / purple-only / overlap fills compare two ODP targets; purple is NOT our cached-primitive update.\n'+footer.split('\n')[0],ha='center',fontsize=9)
        fig.tight_layout(rect=(0,.19,1,.965), h_pad=3.8)
        fig.savefig(out/(case['id']+'_controls.png'),dpi=160);plt.close(fig)

        # A diagnostic trajectory for each residual false-unsafe fine-grid state.
        job,meta,a,x,y,v=data('physical__fine_medium__T4')
        for wi in np.flatnonzero(a['witness_values']<0):
            w=case['safe_witnesses'][wi];omega=w['omega_rad_s'];heading=w['theta_rad']
            x0,y0=w['xy_m'];t=np.linspace(0,2*np.pi/abs(omega),2049)
            speed=case['dynamics_model']['v']*unit/case['time_unit_s']
            pathx=x0+speed/omega*(np.sin(heading+omega*t)-np.sin(heading))
            pathy=y0-speed/omega*(np.cos(heading+omega*t)-np.cos(heading))
            fig,axs=plt.subplots(1,2,figsize=(12,6.4))
            for ax in axs:
                scene(ax,'physical__fine_medium__T4',witnesses=False)
                ax.plot(pathx,pathy,color=SAFE,lw=2,zorder=9)
                ax.scatter([x0],[y0],marker='x',s=70,color=s.ROBOT,zorder=10)
                ax.annotate('',xy=(x0+.04*np.cos(heading),y0+.04*np.sin(heading)),xytext=(x0,y0),arrowprops=dict(arrowstyle='->',color=s.ROBOT),zorder=10)
            axs[0].set_title('Safe periodic trajectory from the red state\nBRT background is fixed at the initial heading')
            axs[1].set(xlim=(x0-.025,x0+.025),ylim=(y0-.025,y0+.025))
            axs[1].set_title(f'Zoom: remaining false-unsafe state #{wi}\nODP V = {a["witness_values"][wi]:.6f} (model value)')
            fig.suptitle(f'{label} | A safe circle remains despite a slightly negative ODP value',fontsize=14)
            fig.text(.5,.065,f'x = {x0:.6f} m, y = {y0:.6f} m, theta = {np.degrees(heading):.0f} deg, omega = {omega:+.1f} rad/s\n'
                     f'Exact circle-to-box clearance after footprint: {w["independent_circle_to_boxes_clearance_m"]*1000:.3f} mm; '
                     f'sampled Lipschitz clearance lower bound: {w["clearance_lower_m"]*1000:.3f} mm\n'
                     'Green = robot-center path; the heading changes along it. Crossing the fixed-heading blue slice does not imply collision.',ha='center',fontsize=9)
            fig.tight_layout(rect=(0,.16,1,.94));fig.savefig(out/(case['id']+f'_witness_{wi}.png'),dpi=180);plt.close(fig)
