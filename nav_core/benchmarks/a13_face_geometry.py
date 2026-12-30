"""Audit one-face placement against the continuous occupied-cell footprint.

The candidate is a geometric support rectangle only. No HJ field is assigned
to it, and no navigation settings or original artifacts are modified.
"""
import argparse
from collections import Counter
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, FancyBboxPatch
import numpy as np

from benchmarks.a12_native import obs, read
from benchmarks.a_theory_validation import digest_array, sha, write_json
from nav_core.mapping.obstacles import extract_obstacles
from nav_core.safety.scene import place_faces

DATA = Path(__file__).parent / 'results/experiment_a'
FROZEN = DATA / 'a11_observed_cells_full'


def support(centers, resolution, radius, axes):
    """Tight bounds in the given orthonormal frame for squares plus a disk."""
    projected = centers @ axes.T
    extent = resolution * np.abs(axes).sum(axis=1) / 2 + radius
    return projected.min(axis=0) - extent, projected.max(axis=0) + extent


def plot(out, centers, res, radius, axes, half, lo, hi):
    fig, ax = plt.subplots(figsize=(12, 4.2), layout='constrained')
    # Draw in world axes first, then transform to the original placement frame.
    from matplotlib.transforms import Affine2D
    transform = Affine2D.from_values(*axes.T.ravel(), 0, 0) + ax.transData
    for i, center in enumerate(centers):
        xy = center - res/2
        ax.add_patch(FancyBboxPatch(xy, res, res, boxstyle=f'round,pad={radius},rounding_size={radius}',
                                    transform=transform, fc='#f6d4bd', ec='none', zorder=1,
                                    label='Occupied cells + disk' if i == 0 else None))
        ax.add_patch(Rectangle(xy, res, res, transform=transform, fc='#24384e', ec='none', zorder=2,
                               label='Occupied cells' if i == 0 else None))
    ax.add_patch(Rectangle(-half, *(2*half), fill=False, ec='#ad3127', lw=2, zorder=3,
                           label='Current primitive'))
    ax.add_patch(Rectangle(lo, *(hi-lo), fill=False, ec='#007568', lw=2, ls='--', zorder=4,
                           label='Support rectangle'))
    ax.set(xlabel='Along the detected face (m)', ylabel='Outward normal (m)')
    ax.set_xlim(min(-half[0], lo[0])-.04, max(half[0], hi[0])+.04)
    ax.set_ylim(min(-half[1], lo[1])-.035, max(half[1], hi[1])+.035)
    ax.set_aspect('equal')
    ax.set_title('Burger A12    /    One detected face, frozen observation', loc='left', weight='bold')
    ax.legend(loc='upper center', bbox_to_anchor=(.5, -.39), ncol=4, frameon=False)
    ax.spines[['top', 'right']].set_visible(False)
    fig.savefig(out/'coverage.png', dpi=150)
    plt.close(fig)


def audit(out, name, snapshot):
    case = read(FROZEN / (name+'.json'))['case']
    p = obs.load_profile(case['robot'])
    spec = obs.scene(case)
    grid = obs.OccupancyGrid(*spec['grid'], p.map.resolution)
    pose = p.sensor_pose(np.array(case['start']))
    angles = np.arange(p.sensor.n_rays)*p.sensor.fov/p.sensor.n_rays
    ranges = spec['w'].raycast(pose[:2], angles+pose[2], p.sensor.range)
    grid.integrate_scan(pose, angles, ranges, p.sensor.range, p.sensor.range_min)
    state = grid.state()
    if digest_array(state) != snapshot['map_state_sha256']:
        raise ValueError('Frozen occupancy mismatch')
    r = p.footprint_radius
    assert grid.res == snapshot['map_resolution_m'] and r == snapshot['footprint_radius_m']
    args = dict(tol=grid.res*snapshot['face_tol_cells'], short_face_support=snapshot['short_face_support'])
    face, = extract_obstacles(grid, offset=r, **args).faces
    raw, = extract_obstacles(grid, offset=0, **args).faces
    for attr in ['a','b','normal']:
        np.testing.assert_array_equal(getattr(face, attr), snapshot['detected_faces'][0][attr])
    _, _, v0 = obs.worker_inputs(p.name, p.sensor.range)
    scale = p.units.length
    original = place_faces(v0, [(face.a/scale, face.b/scale, face.normal)], snapshot["placement"])
    (center, hl, hw, beta), = original.rectangles()
    prior, = snapshot['rectangles']
    np.testing.assert_array_equal(np.r_[center,hl,hw,beta],
                                  np.r_[prior['center'],prior['half_length'],prior['half_width'],prior['beta']])
    half = np.array([hl, hw])*scale
    axes = np.array([[np.cos(beta),np.sin(beta)],[-np.sin(beta),np.cos(beta)]])
    cells = np.argwhere(state == obs.OCCUPIED)[:, ::-1]
    centers = grid.origin + (cells+.5)*grid.res - center*scale
    assert len(centers) == snapshot['terminal_geometry']['occupied_cells']
    lo, hi = support(centers, grid.res, r, axes)
    # Cross-check the projection formula against all square corners.
    corners = centers[:,None,:] + grid.res/2*np.array([[-1,-1],[-1,1],[1,-1],[1,1]])
    projected = corners.reshape(-1,2) @ axes.T
    np.testing.assert_allclose(lo, projected.min(axis=0)-r, rtol=0, atol=1e-15)
    np.testing.assert_allclose(hi, projected.max(axis=0)+r, rtol=0, atol=1e-15)
    plot(out, centers, grid.res, r, axes, half, lo, hi)
    return dict(case=name, snapshot_sha256=sha(FROZEN/(name+'_snapshot.json')),
                map_sha256=digest_array(state), cells=len(cells), radius_m=r,
                unshifted_span_m=float(raw.length), detected_span_m=float(face.length),
                current_span_depth_m=(2*half).tolist(), support_span_depth_m=(hi-lo).tolist(),
                center_shift_world_m=(((hi+lo)/2) @ axes).tolist(),
                missing_m=dict(start=max(0.,float(-half[0]-lo[0])), end=max(0.,float(hi[0]-half[0])),
                               rear=max(0.,float(-half[1]-lo[1])), front=max(0.,float(hi[1]-half[1]))),
                depth_cap_m=float(v0.l_ref*scale/np.sqrt(v0.alpha)))


def main(out):
    if not __debug__:
        raise ValueError('Run with assertions enabled')
    selected = read(FROZEN/'protocol.json')['selected']
    records = {name:read(FROZEN/(name+'_snapshot.json')) for name in selected}
    paired = read(DATA/'a12_m69/paired.json')['rows']
    counts = Counter(row['obstacle_faces'] for row in records.values())
    inputs = Counter(row['faces'] for row in paired.values() if row['kind'] != 'deletion')
    name, = [key for key,v in records.items() if v['obstacle_faces'] == 1]
    out.mkdir(exist_ok=False, parents=True)
    report = dict(a11_counts=dict(sorted(counts.items())), a12_unique_counts=dict(sorted(inputs.items())),
                  scope='Known occupied cells plus disk only. Geometry diagnostic without an HJ solve.',
                  single=audit(out, name, records[name]))
    write_json(out/'summary.json', report)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', required=True, type=Path)
    main(parser.parse_args().out)
