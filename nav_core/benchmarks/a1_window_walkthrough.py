"""Explain archived A1 windows using reconstructed geometry and exact seed masks.

Replays detection and window construction, loads the saved PDE solutions, and
executes only three diagnostic Jacobi sweeps. Does not rerun the benchmark or
change runtime settings. Run from nav_core with PYTHONPATH=.:../fast-brt.
"""
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Patch, Polygon, Rectangle
import numpy as np

from benchmarks.a1_gallery import detected, vertices
from benchmarks.a1_plot_style import PHYSICAL, DETECTED, METHOD, FRONTIER, ROBOT, INK, SPINE, CANDIDATE, SEED, FROZEN
from benchmarks.a_scenarios import load, load_profile
from benchmarks.run import options, worker_inputs
from fast_brt import corner
from nav_core.safety import make_filter

DEST = Path('../docs/figures/a1_windows')
ARCHIVE = Path('outputs/experiment_a1_audit')


def read_case(case_id):
    manifest = load()
    case = next(c for c in manifest['cases'] if c['id'] == case_id)
    p, _, v = worker_inputs(case['robot'], load_profile(case['robot']).sensor.range)
    det = detected(case, manifest['study'], p, v)
    archived = json.loads((ARCHIVE / (case_id+'.json')).read_text())
    kind, kw = options(manifest['study'], p.name, 'M5')
    kw.update(corner_mode='sync', corner_delay='measured')
    gate = make_filter(p, kind, v, **kw)
    captures = []

    def archived_window(faces, spec, previous):
        j = len(captures)
        meta = archived['windows'][j]
        with np.load(ARCHIVE / f'{case_id}_window{j}.npz') as data:
            saved = {k: data[k].copy() for k in data.files}
        assert list(spec.grid.shape) == meta['grid']
        np.testing.assert_allclose(np.array(spec.grid.center)*p.units.length, meta['center_m'])
        assert list(spec.faces) == meta['faces']
        np.testing.assert_allclose(
            [list(np.array(pt)*p.units.length)+[i,j] for pt,i,j in spec.pairs], meta['pairs'])
        terminal = corner.rectangles_terminal(spec.grid, [faces.rectangles()[i] for i in spec.faces], v.alpha)
        np.testing.assert_array_equal(terminal, saved['terminal'])
        captures.append((spec, saved, meta))
        return corner.CornerWindow(spec.grid, saved['baseline'], corner.window_defaults(v)['edge'],
                                   spec.faces, len(spec.pairs), corner.UpdateStats(**meta['baseline']))

    gate._solve_window = archived_window
    model = gate.scene(np.array(case['start']), det['grid'])
    assert len(captures) == 1
    spec, saved, meta = captures[0]
    return case, p, v, gate, model, spec, saved, meta


def masks(v, gate, model, spec, saved):
    g = spec.grid
    X, Y = np.meshgrid(*g.axes()[:2], indexing='ij')
    rects = model.faces.rectangles()
    reach = v.reach if gate.corner_reach is not None else corner.window_defaults(v)['reach']
    band = 1.5*np.sqrt(v.alpha)*g.dx[0]
    parts = []
    start_xy = np.zeros(X.shape, bool)
    for point, i, j in spec.pairs:
        li = corner.rectangles_plane(g, [rects[i]], v.alpha).astype(np.float32)
        lj = corner.rectangles_plane(g, [rects[j]], v.alpha).astype(np.float32)
        near = np.hypot(X-point[0], Y-point[1]) <= reach
        front = np.zeros_like(near)
        for k in (i,j):
            c, hl, hw, beta = rects[k]
            front |= (X-c[0])*-np.sin(beta)+(Y-c[1])*np.cos(beta) >= hw
        switching = np.abs(li-lj) < band
        raw = near & front & switching
        start_xy |= raw
        parts.append(dict(point=np.asarray(point), i=i, j=j, li=li, lj=lj,
                          near=near, front=front, switching=switching, raw=raw))
    region = corner.dilate(np.broadcast_to(start_xy.reshape(start_xy.shape+(1,)*(len(g.shape)-2)),g.shape).copy())
    region &= saved['terminal'] > 0
    frozen = saved['terminal'] <= 0
    frozen[:2] = frozen[-2:] = True
    frozen[:,:2] = frozen[:,-2:] = True
    initial_count = int(region.sum())
    queue_mask = region & ~frozen
    return X, Y, parts, start_xy, queue_mask, frozen, initial_count, reach, band


def style(ax, title, limits):
    ax.set_title(title, loc='left', fontsize=12, weight='bold', pad=10, color=INK)
    ax.set(xlim=limits[0], ylim=limits[1], aspect='equal', xlabel='world x (m)', ylabel='world y (m)')
    ax.tick_params(labelsize=9)
    ax.grid(alpha=.12)
    for spine in ax.spines.values():
        spine.set_color(SPINE)


def geometry(ax, case, p, model, n, labels=False):
    h=case['room_half']
    for sign in (-1,1):
        ax.add_patch(Rectangle((sign*(h+.05)-.05,-h-.1),.1,2*h+.2,fc=PHYSICAL,ec='none',zorder=2))
        ax.add_patch(Rectangle((-h-.1,sign*(h+.05)-.05),2*h+.2,.1,fc=PHYSICAL,ec='none',zorder=2))
    for b in case['boxes']:
        ax.add_patch(Polygon(vertices(b['center'],*b['half'],b['yaw']),fc=PHYSICAL,ec='none',zorder=2))
    segments = corner.face_segments(model.faces)*p.units.length
    for k,(c,hl,hw,beta) in enumerate(model.faces.rectangles()[:n]):
        ax.add_patch(Polygon(vertices(np.array(c)*p.units.length,hl*p.units.length,hw*p.units.length,beta),
                             fc=DETECTED, ec=DETECTED,alpha=.18,lw=.6,zorder=2))
        a,b = segments[k]
        ax.plot(*segments[k].T,c=DETECTED,lw=2,zorder=4)
        if labels:
            mid=(a+b)/2
            normal=np.array([-np.sin(beta),np.cos(beta)])
            pos=mid+normal*.06*p.units.length
            ax.annotate(f'F{k}',pos,fontsize=10,weight='bold',color=DETECTED,
                        bbox=dict(fc='white',ec='none',alpha=.85,pad=1),zorder=8)
    return segments


def mark_pairs(ax, spec, length, labels=True):
    for k,(point,i,j) in enumerate(spec.pairs):
        pt=np.asarray(point)*length
        ax.scatter(*pt,c=CANDIDATE,marker='x',s=65,lw=2,zorder=7)
        if labels:
            offset=(12,18) if k==3 else (7,-15 if k%2 else 9)
            ax.annotate(f'C{k}: F{i}/F{j}',pt,xytext=offset,textcoords='offset points',
                        fontsize=9,color=CANDIDATE,bbox=dict(fc='white',ec='none',alpha=.8,pad=1),zorder=8)


def paint(ax, X, Y, mask, color, alpha=.45):
    ax.pcolormesh(X, Y, np.ma.masked_where(~mask, np.ones(mask.shape)), shading='nearest',
                  cmap=matplotlib.colors.ListedColormap([color]),vmin=0,vmax=1,alpha=alpha,zorder=1,rasterized=True)


def run(case_id):
    case,p,v,gate,model,spec,saved,meta=read_case(case_id)
    X,Y,parts,start_xy,queue,frozen,initial_count,reach,band=masks(v,gate,model,spec,saved)
    assert initial_count == meta['baseline']['initial_region']
    length=p.units.length; g=spec.grid; n=gate._n_obstacle_faces
    xw,yw=X*length,Y*length
    label=('Burger' if case['robot']=='burger' else 'forward-only QBot')+' '+case_id[-3:]
    center=np.asarray(g.center)*length;half=g.half*length;edge=corner.window_defaults(v)['edge']*length
    seg=corner.face_segments(model.faces)*length
    # Detail view includes represented obstacle faces and the initial robot.
    allpts=np.vstack([seg[:n].reshape(-1,2), np.array(case['start'][:2])[None]])
    lo,hi=allpts.min(0),allpts.max(0)
    radius=max((hi-lo).max()/2,.15)+.20*length
    mid=(lo+hi)/2
    detail=((mid[0]-radius,mid[0]+radius),(mid[1]-radius,mid[1]+radius))
    wide=((center[0]-half*1.1,center[0]+half*1.1),(center[1]-half*1.1,center[1]+half*1.1))
    start=np.asarray(case['start'])
    head=start[:2]+p.footprint_radius*1.7*np.array([np.cos(start[2]),np.sin(start[2])])
    wide=tuple((min(bounds[0],start[d]-1.1*p.footprint_radius,head[d]),
                max(bounds[1],start[d]+1.1*p.footprint_radius,head[d])) for d,bounds in enumerate(wide))
    fig,axs=plt.subplots(1,2,figsize=(13,7.5))
    fig.subplots_adjust(left=.07,right=.97,top=.86,bottom=.27,wspace=.27)
    fig.suptitle(label+' | Faces → candidate corners → local window',fontsize=17,weight='bold',y=.97,color=INK)
    style(axs[0],'A  Detected geometry and retained pairs',detail)
    style(axs[1],'B  Actual PDE window and query inset',wide)
    for ax in axs:
        geometry(ax,case,p,model,n,labels=ax is axs[0]);mark_pairs(ax,spec,length,labels=ax is axs[0])
        start=np.asarray(case['start'])
        ax.add_patch(Circle(start[:2],p.footprint_radius,fill=False,ec=ROBOT,lw=1.6,zorder=8))
        ax.plot(*start[:2],marker='o',color=ROBOT,ms=3.5,zorder=9)
        ax.annotate('',xy=start[:2]+p.footprint_radius*1.7*np.array([np.cos(start[2]),np.sin(start[2])]),
                    xytext=start[:2],arrowprops=dict(arrowstyle='-|>',color=ROBOT,lw=1.8),zorder=8)
    ax=axs[1]
    for s in seg[n:]:ax.plot(*s.T,c=FRONTIER,lw=.8,ls=':',zorder=0)
    for r,color,ls in [(half,INK,'-'),(half-edge,INK,'--')]:
        ax.add_patch(Rectangle(center-r,2*r,2*r,fill=False,ec=color,lw=2,ls=ls,zorder=5))
    ax.add_patch(Rectangle(center-half,2*half,2*half,fill=False,ec=FROZEN,lw=7,alpha=.45,zorder=3))
    fig.text(.07,.15,f'Full half-width {half:.2f} m; usable half-width {half-edge:.2f} m; XY spacing {g.dx[0]*length:.2f} m.\n'
             'Gray frame indicates frozen outer layers (schematic width); gray dotted segments are frontiers, excluded from this PDE.',fontsize=10)
    fig.legend(handles=[Patch(fc=PHYSICAL,label='Physical obstacles'),Patch(fc=DETECTED,alpha=.18,label='Rectangle approximation'),
        Line2D([],[],c=DETECTED,label='Detected C-space obstacle boundary'),Line2D([],[],c=CANDIDATE,marker='x',ls='',label='Retained candidate pairs'),
        Line2D([],[],c=INK,label='PDE boundary'),Line2D([],[],c=INK,ls='--',label='Usable inset'),
        Line2D([],[],c=ROBOT,marker='o',mfc='none',label='Initial robot footprint / heading')],
        loc='lower center',ncol=4,fontsize=9,frameon=False,bbox_to_anchor=(.5,.015))
    DEST.mkdir(parents=True,exist_ok=True)
    for ext in ('png','svg'):fig.savefig(DEST/f'{case_id}_windows.{ext}',dpi=170)
    plt.close(fig)

    # Choose the retained pair nearest the original corner focus; final panel
    # includes the union over ALL retained pairs, not just the illustrated one.
    chosen=min(range(len(parts)),key=lambda k:np.linalg.norm(parts[k]['point']*length-case['focus']))
    part=parts[chosen]
    fig,axs=plt.subplots(2,2,figsize=(12,12))
    fig.subplots_adjust(left=.08,right=.97,top=.89,bottom=.16,hspace=.30,wspace=.25)
    fig.suptitle(label+f' | Seed construction (example C{chosen}: F{part["i"]}/F{part["j"]})',
                 fontsize=17,weight='bold',y=.97,color=INK)
    fig.text(.08,.925,'Masks live on XY nodes, then broadcast to every heading / speed. Colored masks are NOT BRTs.',fontsize=11)
    # Match the window view across every seed panel.
    limits=((center[0]-half,center[0]+half),(center[1]-half,center[1]+half))
    final_xy=queue.any(axis=tuple(range(2,queue.ndim)))
    for ax,title,mask,col in zip(axs.flat,
        ['1  Near candidate: distance ≤ seed reach','2  Free side of either face (OR)',
         '3  Terminal switching band |ell_i − ell_j| < band','4  All pairs → union → dilation → exclude frozen'],
        [part['near'],part['front'],part['switching'],final_xy],[SEED]*4):
        style(ax,title,limits);paint(ax,xw,yw,mask,col)
        geometry(ax,case,p,model,n);mark_pairs(ax,spec,length,labels=False)
    for ax in axs.flat:
        ax.add_patch(Circle(part['point']*length,reach*length,fill=False,ec=CANDIDATE,lw=1,ls=':',zorder=5))
    axs[1,0].contour(xw,yw,(part['raw'] & (saved['terminal'][(slice(None),slice(None))+(0,)*(saved['terminal'].ndim-2)]>0)).astype(float),
                     [.5],colors=[CANDIDATE],linewidths=1.5)
    changed_xy=(saved['initial']-saved['baseline']>1e-4).any(axis=tuple(range(2,queue.ndim)))
    axs[1,1].contour(xw,yw,changed_xy.astype(float),[.5],colors=[METHOD],linestyles='--',linewidths=1.5)
    frozen_xy=frozen.all(axis=tuple(range(2,queue.ndim)))
    paint(axs[1,1],xw,yw,frozen_xy,FROZEN,alpha=.65)
    fig.text(.08,.045,'Panel 3 gold outline: this pair passes all three tests and ell > 0 (before dilation).\n'
             'Panel 4 blue-gray: initial active XY; gray: frozen. Purple dashed: final changes at ANY heading/speed (U − V > tol).\n'
             'Purple dashed is a correction footprint, not a BRT zero contour and not a record of every visited node.',fontsize=10)
    for ext in ('png','svg'):fig.savefig(DEST/f'{case_id}_seeds.{ext}',dpi=170)
    plt.close(fig)

    par=v.dynamics_params
    if len(g.shape)==4:
        step=corner.Stepper4D(g,corner.cfl_dt_4d(g,par['aMax'],par['wMax']),par['aMax'],par['wMax'],
                              par['uMode'],v_limits=(par['vMin'],par['vMax']))
        step.fixed_bounds=step.deriv_bounds_v(saved['initial'])
    else:
        step=corner.Stepper(g,corner.cfl_dt(g,par['v'],par['wMax']),par['v'],par['wMax'],par['uMode'])
    V=saved['initial'].copy(); q=np.flatnonzero(queue);history=[]
    for sweep in range(1,4):
        old=V.ravel()[q].copy()
        new=np.minimum(old,np.minimum(saved['terminal'].ravel()[q],(old+step.change_at(V,q)).astype(np.float32)))
        changed=np.abs(new-old)>1e-4
        V.ravel()[q]=new
        active=np.zeros(V.size,bool);active[q[changed]]=True
        next_mask=corner.dilate(active.reshape(V.shape)) & ~frozen
        history.append(dict(sweep=sweep,queue=int(len(q)),changed=int(changed.sum()),next_queue=int(next_mask.sum())))
        q=np.flatnonzero(next_mask)
    sample_mask=part['raw'] & (saved['terminal'][(slice(None),slice(None))+(0,)*(saved['terminal'].ndim-2)]>0)
    choices=np.argwhere(sample_mask)
    selected=choices[np.argmin(np.linalg.norm(np.column_stack([X[sample_mask],Y[sample_mask]])-part['point'],axis=1))]
    a,b=map(int,selected); pt=np.array([X[a,b],Y[a,b]])
    allpairs=corner.find_corners(model.faces)
    keys=('center','beta','length','half_len','half_wid','collapse','shift')
    obstacle_faces=type(model.faces)(*(getattr(model.faces,k)[:n] for k in keys))
    obstacle_specs=corner.corner_windows(v,obstacle_faces,dx=gate.corner_dx,n_theta=gate.corner_theta,
        grouping=gate.corner_grouping,convex=gate.corner_convex!='skip',max_half=gate._max_half(),reach=gate.corner_reach)
    candidate_records=[]
    for k,pr in enumerate(parts):
        i,j=pr['i'],pr['j']
        dist,_=corner._segment_distance(*(seg[i]/length),*(seg[j]/length))
        candidate_records.append(dict(index=k,faces=[i,j],point_m=(pr['point']*length).tolist(),
                                      distance_m=dist*length,raw_xy=int(pr['raw'].sum())))
    report=dict(case=case_id,start=case['start'],focus=case['focus'],length_unit_m=length,
        time_unit_s=p.units.time,n_obstacle_faces=n,n_frontier_faces=len(model.faces)-n,
        candidate_count_before_frontier_filter=len(allpairs),pairs=candidate_records,
        obstacle_only_grouping=[dict(center_m=(np.array(s.grid.center)*length).tolist(),half_m=s.grid.half*length,
                                    grid=list(s.grid.shape),pairs=len(s.pairs)) for s in obstacle_specs],
        rectangle_frames_m=[[*(np.asarray(c)*length),hl*length,hw*length,beta] for c,hl,hw,beta in model.faces.rectangles()[:n]],
        face_segments_m=seg[:n].tolist(),window=meta,
        selected_pair=chosen,seed_reach_m=reach*length,band_raw=float(band),
        raw_seed_xy=int(start_xy.sum()),initial_region_before_frozen=initial_count,
        active_xy=int(final_xy.sum()),active_states=int(queue.sum()),
        final_changed_xy=int(changed_xy.sum()),final_changed_states=int((saved['initial']-saved['baseline']>1e-4).sum()),
        dt_model=float(step.dt),dt_seconds=float(step.dt)*p.units.time,first_sweeps=history,
        sample=dict(xy_m=(pt*length).tolist(),grid_ij=[a,b],ell_i=float(part['li'][a,b]),
                    ell_j=float(part['lj'][a,b]),difference=float(abs(part['li'][a,b]-part['lj'][a,b])),
                    distance_m=float(np.linalg.norm(pt-part['point'])*length),front=bool(part['front'][a,b]),
                    near=bool(part['near'][a,b]),switching=bool(part['switching'][a,b])),
        note='Geometry/terminal/initial-region checked against archive; only first three Jacobi sweeps replayed; final field is archived.')
    # Check an initialization assumption directly, without another PDE solve.
    U,ell=saved['initial'],saved['terminal']
    suspect=(ell<=0)&(U>0)
    idx=np.argwhere(suspect)
    q=g.lo+idx*g.dx
    states=q[:,[0,1,3,2]] if len(g.shape)==4 else q
    model.primitive_extension=True
    model.window_extension=True
    margins=model.hj_margin(states)
    inside=model.corners[0].covers(q)
    np.testing.assert_array_equal(saved['baseline'][suspect],U[suspect])
    report['initialization_check']=dict(
        max_U_minus_ell=float((U-ell).max()),nodes_U_gt_ell_tol=int((U-ell>1e-4).sum()),
        frozen_terminal_nonpositive_U_positive=int(suspect.sum()),
        max_U_on_suspect=float(U[suspect].max()) if suspect.any() else None,
        terminal_range_on_suspect=[float(ell[suspect].min()),float(ell[suspect].max())] if suspect.any() else None,
        final_margin_positive_on_suspect=int((margins>0).sum()),
        suspect_inside_usable=int(inside.sum()),
        final_positive_inside_usable=int(((margins>0)&inside).sum()),
        max_final_margin_m=float(margins.max()*length) if len(margins) else None,
        scope='Native state nodes on modeled obstacle rectangles, not physical collision or gallery miss counts.')
    gate.close()
    return report


def main():
    reports=[run(case) for case in ['burger_A09','qbot_forward_A04']]
    target=Path('benchmarks/results/experiment_a/a1_window_walkthrough.json')
    target.write_text(json.dumps(reports,indent=2)+'\n')
    for r in reports:
        print(r['case'],{k:r[k] for k in ['n_obstacle_faces','n_frontier_faces','candidate_count_before_frontier_filter',
              'raw_seed_xy','active_xy','active_states','final_changed_xy','dt_model','sample','first_sweeps']},flush=True)


if __name__=='__main__':
    main()
