"""Geometry-only A1.1 audit of frozen faces and rectangle endpoint coverage.

No PDE solve, parameter change, or rewrite of historical experiment records.
Boundary samples can falsify containment, but cannot prove full containment.
Run from nav_core: python -m benchmarks.a1_boundary_coverage
"""
import json
from pathlib import Path

import numpy as np
from scipy.optimize import brentq

from benchmarks.a_scenarios import scene
from benchmarks.a_theory_validation import sha, write_json, digest_array
from nav_core.mapping import OccupancyGrid, extract_obstacles
from nav_core.sim.world import Box, World

BASE = Path('benchmarks/results/experiment_a/a1_detection_free')
GAPS = Path('benchmarks/results/experiment_a/a1_gap_certificates')
OUT = Path('benchmarks/results/experiment_a/a1_boundary_coverage')


def rectangle_world(record):
    scale = record['grid']['physical_length_per_model']
    return World([Box(tuple(np.array(q['center']) * scale),
                      (q['half_length'] * scale, q['half_width'] * scale), q['beta'])
                  for q in record['rectangles']])


def face_coordinates(point, face):
    a, b, n = (np.asarray(face[k]) for k in ('a', 'b', 'normal'))
    length = np.linalg.norm(b - a)
    tangent = (b - a) / length
    along = float((point - a) @ tangent)
    normal = float((point - a) @ n)
    endpoint = max(-along, along - length, 0.)
    nearest = a + np.clip(along, 0., length) * tangent
    return dict(length_m=float(length), along_m=along, outward_normal_m=normal,
                endpoint_overshoot_m=endpoint, segment_distance_m=float(np.linalg.norm(point-nearest)))


def rounded_boundary(box, radius, spacing=.001):
    """Exact points on the disk-offset box: straight sides and circular corners."""
    hx, hy = box.half
    x = np.linspace(-hx, hx, max(2, int(np.ceil(2*hx/spacing))+1))
    y = np.linspace(-hy, hy, max(2, int(np.ceil(2*hy/spacing))+1))
    pieces = [np.column_stack((x, np.full_like(x, sign*(hy+radius)))) for sign in (-1, 1)]
    pieces += [np.column_stack((np.full_like(y, sign*(hx+radius)), y)) for sign in (-1, 1)]
    for sx, sy, start in [(1, 1, 0), (-1, 1, np.pi/2), (-1, -1, np.pi), (1, -1, 3*np.pi/2)]:
        angle = np.linspace(start, start+np.pi/2, max(2, int(np.ceil(np.pi*radius/2/spacing))+1))
        pieces.append(np.array([sx*hx, sy*hy])+radius*np.column_stack((np.cos(angle), np.sin(angle))))
    local = np.unique(np.vstack(pieces), axis=0)
    c, s = np.cos(box.yaw), np.sin(box.yaw)
    return local @ np.array([[c, s], [-s, c]]) + box.center


def boundary_samples(record):
    world = scene(record['case'])['w']
    radius = record['snapshot']['footprint_radius_m']
    pts = np.vstack([rounded_boundary(b, radius) for b in world.boxes])
    # Remove boundaries internal to the union of inflated physical obstacles.
    pts = pts[np.abs(world.distance(pts)-radius) < 1e-9]
    d = pts - np.array(record['case']['focus'])
    yaw = record['case']['rotation']; c, s = np.cos(yaw), np.sin(yaw)
    local = d @ np.array([[c, -s], [s, c]])
    width = record['grid']['roi_half_model']*record['grid']['physical_length_per_model']
    return pts[np.max(np.abs(local), axis=1) <= width]


def detector_trace(record):
    """Rebuild the recorded detector input; verify exact frozen face parity."""
    s = record['snapshot']
    grid = OccupancyGrid(s['map_origin'], np.array(s['map_shape'][::-1])*s['map_resolution_m'], s['map_resolution_m'])
    path = BASE/(record['id']+'_scan.npz')
    with np.load(path) as z:
        grid.hits = z['hits']; grid.passes = z['passes']
        np.testing.assert_array_equal(grid.state(), z['state'])
    assert digest_array(grid.state()) == s['map_state_sha256']
    kw = dict(offset=s['footprint_radius_m'], tol=s['face_tol_cells']*grid.res, short_face_support=s['short_face_support'])
    obstacles = extract_obstacles(grid, **kw)
    assert len(obstacles.faces) == len(s['detected_faces'])
    for f, saved in zip(obstacles.faces, s['detected_faces']):
        np.testing.assert_allclose(np.r_[f.a, f.b, f.normal], np.r_[saved['a'], saved['b'], saved['normal']], atol=1e-12, rtol=0)
    unfiltered = extract_obstacles(grid, min_len=0, **kw)
    focus = np.array(record['case']['focus'])
    nearest = sorted([(face_coordinates(focus, f)['segment_distance_m'], i) for i, f in enumerate(s['detected_faces'])])[:2]
    pair = [i for _, i in nearest]
    join_gap = None
    if len(pair) == 2:
        fi, fj = [s['detected_faces'][i] for i in pair]
        join_gap = min(float(np.linalg.norm(np.array(fi[a])-fj[b])) for a in ('a', 'b') for b in ('a', 'b'))
    return dict(scan_sha256=sha(path), map_and_face_parity=True, components=obstacles.n,
                face_component_ids=[f.obstacle for f in obstacles.faces],
                faces_without_min_length_filter=len(unfiltered.faces),
                face_count=len(obstacles.faces), nearest_focus_faces=pair,
                nearest_focus_face_distances_m=[float(d) for d, _ in nearest],
                nearest_focus_pair_endpoint_gap_m=join_gap,
                nearest_focus_pair_same_component=(obstacles.faces[pair[0]].obstacle == obstacles.faces[pair[1]].obstacle) if len(pair)==2 else None)


def sensing_scope(record):
    """Separate exact full-obstacle range coverage from sampled visibility.

    The maximum distance on a box occurs at a vertex. Room walls are context,
    not the scenario obstacles for this gate. Front-facing visibility sampling
    does not certify unseen backsides or complete observation by finite beams.
    """
    snapshot = record['snapshot']
    sensor = np.array(snapshot['sensor_pose'][:2]); radius = snapshot['sensor_range_m']
    world = scene(record['case'])['w']
    maximum = 0.; edges = []
    beam_angles = snapshot['sensor_pose'][2] + np.arange(snapshot['beam_count'])*2*np.pi/snapshot['beam_count']
    # Archived A1 profiles use full-circle scans. Retain this assumption explicitly.
    from benchmarks.a_scenarios import load_profile
    assert np.isclose(load_profile(record['robot']).sensor.fov, 2*np.pi)
    beam_ranges = world.raycast(sensor, beam_angles, radius)
    finite = np.isfinite(beam_ranges)
    hits = sensor + beam_ranges[finite, None]*np.column_stack((np.cos(beam_angles[finite]), np.sin(beam_angles[finite])))
    for index, raw in enumerate(record['case']['boxes']):
        box = Box(**raw); c, s = np.cos(box.yaw), np.sin(box.yaw)
        rot = np.array([[c, s], [-s, c]])
        corners = np.array([[-1,-1], [-1,1], [1,-1], [1,1]])*box.half
        maximum = max(maximum, float(np.linalg.norm(corners@rot+box.center-sensor, axis=1).max()))
        for dim in range(2):
            for sign in (-1, 1):
                normal = np.zeros(2); normal[dim] = sign; normal = normal@rot
                middle = np.zeros(2); middle[dim] = sign*box.half[dim]; middle = middle@rot+box.center
                if normal@(sensor-middle) <= 1e-9:
                    continue
                local = np.zeros((501, 2)); local[:, dim] = sign*box.half[dim]
                local[:, 1-dim] = np.linspace(-box.half[1-dim], box.half[1-dim], 501)
                pts = local@rot+box.center; delta = pts-sensor
                distance = np.linalg.norm(delta, axis=1)
                first = world.raycast(sensor, np.arctan2(delta[:, 1], delta[:, 0]), max(1., maximum+1.))
                visible = np.abs(first-distance) <= 1e-7
                local_hits = box.to_local(hits)
                hit_mask = (np.abs(local_hits[:, dim]-sign*box.half[dim]) <= 1e-7) & (np.abs(local_hits[:, 1-dim]) <= box.half[1-dim]+1e-7)
                edges.append(dict(box_index=index, local_axis=dim, side=sign,
                    samples=501, unoccluded_samples=int(visible.sum()),
                    in_range_unoccluded_samples=int(np.sum(visible & (distance < radius))),
                    actual_beam_hits=int(hit_mask.sum())))
    return dict(sensor_range_m=radius, max_physical_vertex_distance_m=maximum,
                range_margin_m=radius-maximum, full_physical_obstacle_in_range=bool(maximum < radius),
                front_facing_edge_samples=edges,
                scope='All case.boxes, excluding enclosing room walls. Exact range gate; 501 samples per individually front-facing physical edge for visibility. Not a full closed-boundary or finite-beam coverage certificate.')


def selected_entry(record, example):
    world, represented = scene(record['case'])['w'], rectangle_world(record)
    radius = record['snapshot']['footprint_radius_m']
    point = np.array(example['state']['xy_m'])
    heading, speed = example['heading_rad'], example['speed_m_s']
    witness = example['represented_geometry_safe_witness']
    omega = witness['prefix_omega_rad_s']

    def position(t):
        return point + speed/omega*np.array([np.sin(heading+omega*t)-np.sin(heading),
                                            -np.cos(heading+omega*t)+np.cos(heading)])

    clearance = float(world.distance(point)[0]-radius)
    if clearance <= 1e-12:
        time = 0.
    else:
        times = np.linspace(0, witness['prefix_duration_s'], 1001)
        k = next(i for i in range(1, len(times)) if world.distance(position(times[i]))[0]-radius < 0)
        time = brentq(lambda t: world.distance(position(t))[0]-radius, times[k-1], times[k], xtol=1e-14)
    entry = position(time)
    faces = [dict(index=i, **face_coordinates(entry, f)) for i, f in enumerate(record['snapshot']['detected_faces'])]
    nearest = sorted(faces, key=lambda f: f['segment_distance_m'])[:2]
    i, j = [f['index'] for f in nearest]
    fi, fj = [record['snapshot']['detected_faces'][k] for k in (i, j)]
    endpoint_distances = [(np.linalg.norm(np.array(fi[a])-fj[b]), fi[a]) for a in ('a', 'b') for b in ('a', 'b')]
    join_distance, join = min(endpoint_distances, key=lambda q: q[0])
    # Wider inward rectangles retain exactly the original front edge and endcaps.
    wider = []
    for f, rect in zip(record['snapshot']['detected_faces'], represented.boxes):
        extra = 1.
        wider.append(Box(tuple(np.array(rect.center)-extra*np.array(f['normal'])),
                         (rect.half[0], rect.half[1]+extra), rect.yaw))
    return dict(query_state_xy_m=point.tolist(), initial_physical_clearance_m=clearance,
                boundary_entry_time_s=float(time), boundary_entry_xy_m=entry.tolist(),
                physical_boundary_residual_m=float(world.distance(entry)[0]-radius),
                rectangle_clearance_m=float(represented.distance(entry)[0]),
                wider_rectangles_clearance_m=float(World(wider).distance(entry)[0]),
                nearest_faces=nearest, nearest_join_m=list(join), join_endpoint_gap_m=float(join_distance),
                represented_safe_witness=witness,
                scope='Saved gap query state, not the scenario initial robot state; geometry only.')


def focus_joint_audit(record):
    """Compare both dynamics at their physical C-space corner, without PDEs."""
    point = np.asarray(record['case']['focus'])
    rows = sorted([dict(index=i, **face_coordinates(point, f))
                   for i, f in enumerate(record['snapshot']['detected_faces'])],
                  key=lambda f: f['segment_distance_m'])[:2]
    a, b = [record['snapshot']['detected_faces'][f['index']] for f in rows]
    gap, join = min([(float(np.linalg.norm(np.array(a[i])-b[j])), a[i])
                     for i in ('a', 'b') for j in ('a', 'b')], key=lambda t: t[0])
    return dict(physical_corner_xy_m=point.tolist(), nearest_join_m=join,
                join_endpoint_gap_m=gap, nearest_faces=rows,
                physical_boundary_residual_m=float(scene(record['case'])['w'].distance(point)[0]-record['snapshot']['footprint_radius_m']),
                rectangle_clearance_m=float(rectangle_world(record).distance(point)[0]),
                scope='Physical C-space corner point; geometry discrepancy, not BRT error or a navigation collision.')


def plot(records, selected, filename='endpoint_gaps.png', point_key='boundary_entry_xy_m',
         title='A1.1: connected detected faces can leave a gap behind their inward endcaps',
         caption='Geometry detail only: blue is a physical collision set, not a BRT. Crosses are audited query states / entry points.'):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Patch
    from matplotlib.lines import Line2D
    from benchmarks.a1_gallery import vertices
    from benchmarks import a1_plot_style as style

    fig, axs = plt.subplots(1, 2, figsize=(12, 6.6))
    for ax, name in zip(axs, selected):
        r, e = records[name], selected[name]
        q, join = np.array(e[point_key]), np.array(e['nearest_join_m'])
        world = scene(r['case'])['w']; rad = r['snapshot']['footprint_radius_m']
        mid = (q+join)/2; half = max(.085, .6*rad)
        xx, yy = np.meshgrid(np.linspace(mid[0]-half, mid[0]+half, 501), np.linspace(mid[1]-half, mid[1]+half, 501))
        clearance = (world.distance(np.column_stack((xx.ravel(), yy.ravel())))-rad).reshape(xx.shape)
        ax.contourf(xx, yy, clearance, levels=[-10, 0], colors=['#e1eff7'])
        ax.contour(xx, yy, clearance, levels=[0], colors=[style.CSPACE], linewidths=2)
        for b in world.boxes:
            ax.add_patch(Polygon(vertices(b.center, *b.half, b.yaw), color=style.PHYSICAL))
        for b in rectangle_world(r).boxes:
            ax.add_patch(Polygon(vertices(b.center, *b.half, b.yaw), facecolor='#f5d9bb', edgecolor=style.DETECTED, alpha=.65))
        for f in r['snapshot']['detected_faces']:
            a, b = np.array(f['a']), np.array(f['b'])
            ax.plot(*np.array([a, b]).T, c=style.DETECTED, lw=2.8)
        ax.plot(*join, 'o', c=style.DETECTED, ms=7)
        ax.plot(*q, 'x', c=style.ROBOT, ms=10, mew=2.5)
        ax.annotate('Physical boundary point\noutside rectangle union', xy=q, xytext=(.03,.93),
                    textcoords='axes fraction', fontsize=9, va='top', arrowprops=dict(arrowstyle='->', color=style.ROBOT))
        ax.set(xlim=(mid[0]-half, mid[0]+half), ylim=(mid[1]-half, mid[1]+half), aspect='equal', xlabel='world x (m)', ylabel='world y (m)')
        label = name.replace('burger_', 'Burger ').replace('qbot_forward_', 'forward-only QBot ')
        ax.set_title(f'{label} | shared detected endpoint\nRectangle clearance at cross: {1000*e["rectangle_clearance_m"]:.2f} mm', fontsize=11)
    fig.suptitle(title, fontsize=13)
    fig.legend(handles=[Patch(facecolor=style.PHYSICAL, label='Physical obstacle'),
                        Patch(facecolor='#e1eff7', edgecolor=style.CSPACE, label='Physical C-space: fill and boundary'),
                        Line2D([], [], color=style.DETECTED, lw=3, label='Detected C-space obstacle boundary'),
                        Patch(facecolor='#f5d9bb', edgecolor=style.DETECTED, label='Represented inward rectangles'),
                        Line2D([], [], color=style.ROBOT, marker='x', ls='', label='Uncovered physical boundary point')],
               loc='lower center', bbox_to_anchor=(.5,.035), ncol=2, fontsize=9, frameon=False)
    fig.text(.5,.015,caption, ha='center', fontsize=9)
    fig.tight_layout(rect=(0,.18,1,.92)); fig.savefig(OUT/filename, dpi=180); plt.close(fig)


def plot_components(records, results):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Patch
    from matplotlib.lines import Line2D
    from benchmarks.a1_gallery import vertices
    from benchmarks import a1_plot_style as style
    fig, axs = plt.subplots(2, 2, figsize=(11, 11))
    for ax, name in zip(axs.ravel(), ['burger_A04', 'burger_A08', 'burger_A11', 'qbot_forward_A03']):
        r = records[name]; trace = results[name]['detector_trace']
        focus = np.array(r['case']['focus']); half = .32 if r['robot']=='burger' else .7
        x = np.linspace(focus[0]-half, focus[0]+half, 501); y = np.linspace(focus[1]-half, focus[1]+half, 501)
        xx, yy = np.meshgrid(x, y); world = scene(r['case'])['w']
        d = (world.distance(np.column_stack((xx.ravel(), yy.ravel())))-r['snapshot']['footprint_radius_m']).reshape(xx.shape)
        ax.contourf(xx, yy, d, levels=[-10, 0], colors=['#e1eff7'])
        ax.contour(xx, yy, d, levels=[0], colors=[style.CSPACE], linewidths=1.5)
        for b in world.boxes: ax.add_patch(Polygon(vertices(b.center, *b.half, b.yaw), color=style.PHYSICAL))
        for b in rectangle_world(r).boxes: ax.add_patch(Polygon(vertices(b.center, *b.half, b.yaw), facecolor='#f5d9bb', edgecolor=style.DETECTED, alpha=.65))
        for i, (f, component) in enumerate(zip(r['snapshot']['detected_faces'], trace['face_component_ids'])):
            a, b = np.array(f['a']), np.array(f['b']); mid=(a+b)/2
            ax.plot(*np.array([a,b]).T, c=style.DETECTED, lw=2.5)
            if np.max(np.abs(mid-focus)) < half:
                label_at = np.clip(mid, focus-.82*half, focus+.72*half)
                ax.text(*label_at, f'f{i}/c{component}', fontsize=8, bbox=dict(facecolor='white', alpha=.8, edgecolor='none'))
        ax.plot(*focus, '+', color=style.ROBOT, ms=10, mew=2)
        ax.set(xlim=(x[0],x[-1]), ylim=(y[0],y[-1]), aspect='equal', xlabel='world x (m)', ylabel='world y (m)')
        label=name.replace('burger_', 'Burger ').replace('qbot_forward_', 'forward-only QBot ')
        ax.set_title(f'{label} | {trace["face_count"]} detected faces\nFace labels: f = face index; c = occupancy component', fontsize=10)
    fig.suptitle('A1.1 geometry: endpoint gaps, split components and missing local faces', fontsize=13)
    fig.legend(handles=[Patch(facecolor=style.PHYSICAL,label='Physical obstacle'),Patch(facecolor='#e1eff7',edgecolor=style.CSPACE,label='Physical C-space'),
                        Line2D([],[],color=style.DETECTED,lw=2.5,label='Detected C-space obstacle boundary'),Patch(facecolor='#f5d9bb',edgecolor=style.DETECTED,label='Represented rectangles'),
                        Line2D([],[],color=style.ROBOT,marker='+',ls='',label='Scenario corner focus')],loc='lower center',bbox_to_anchor=(.5,.015),ncol=2,fontsize=9,frameon=False)
    fig.tight_layout(rect=(0,.11,1,.95)); fig.savefig(OUT/'detection_components.png',dpi=180); plt.close(fig)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    examples = json.loads((GAPS/'cross_checks.json').read_text())['selected']
    result = dict(source_sha256=sha(Path(__file__)),
                  dependencies_sha256={str(p): sha(p) for p in [Path('nav_core/mapping/obstacles.py'),
                      Path('nav_core/mapping/occupancy.py'), Path('nav_core/sim/world.py'), GAPS/'cross_checks.json']},
                  cases={}, selected={})
    records = {}
    for path in sorted(BASE.glob('*_A??.json')):
        r = json.loads(path.read_text()); name = r['id']; records[name] = r
        rects = rectangle_world(r); points = boundary_samples(r)
        distances = rects.distance(points) if len(points) else np.array([])
        # Check that the conversion has not deleted samples on the supplied faces.
        front = np.vstack([np.linspace(f['a'], f['b'], 257) for f in r['snapshot']['detected_faces']])
        gap = json.loads((GAPS/(name+'.json')).read_text())
        result['cases'][name] = dict(input_sha256=sha(path), physical_boundary_samples_in_corner_roi=len(points),
            uncovered_boundary_samples=int(np.sum(distances > 1e-9)),
            max_uncovered_distance_m=float(max(0, distances.max())) if len(points) else None,
            max_detected_face_outside_rectangle_m=float(max(0, rects.distance(front).max())),
            detector_trace=detector_trace(r),
            sensing_scope=sensing_scope(r),
            gap_reference_status=gap['status'], observed_corner_gap_counts=gap.get('counts', {}).get('observed_corner_roi'))
        if name in examples:
            result['selected'][name] = selected_entry(r, examples[name])
    result['scope'] = '1 mm boundary sampling in the archived corner ROI. Not a complete-boundary containment proof; no visibility claim. Gap counts retain the old initial-heading/speed slice and observed-center mask.'
    result['joint_comparison'] = {name: focus_joint_audit(records[name]) for name in ['burger_A09', 'qbot_forward_A04']}
    write_json(OUT/'summary.json', result); plot(records, result['selected']); plot_components(records, result['cases'])
    plot(records, result['joint_comparison'], filename='burger_a09_qbot_a04_joint.png', point_key='physical_corner_xy_m',
         title='A1.1: Burger A09 and forward-only QBot A04 have the same joint-coverage issue',
         caption='Crosses mark physical C-space corners, not navigation starts. Geometry only; axis scales differ between robots.')
    print(json.dumps(result['selected'], indent=2))


if __name__ == '__main__':
    main()
