"""Bundle the detected M6 experiment and plot recorded geometry at contact."""
from argparse import ArgumentParser
from collections import Counter
from pathlib import Path
from zipfile import ZipFile, ZipInfo, ZIP_DEFLATED

import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Polygon, FancyBboxPatch
import numpy as np

from benchmarks.a12_native import read
from benchmarks.a_theory_validation import sha, write_json


def plot(records, out):
    fig = plt.figure(figsize=(11, 7.8))
    grid = fig.add_gridspec(2, 2, height_ratios=[1,1.1])
    axes = [fig.add_subplot(grid[0,i]) for i in [0,1]] + [fig.add_subplot(grid[1,:])]
    for i,(key, ax) in enumerate(zip(['cover29', 'cover5', 'cover13'], axes)):
        record = records[key]
        w = record['replay'][0] if i < 2 else record['contact']
        assert record['case']['yaw'] == 0 and record['case']['length'] == 1
        r = w['radius']
        step = w['resolution']
        for j,center in enumerate(w['centers']):
            xy = np.array(center)-step/2
            ax.add_patch(FancyBboxPatch(xy, step, step, boxstyle=f'round,pad={r},rounding_size={r}',
                                        fc='#ffe0be', ec='none', label='Map + footprint' if j==0 else None))
            ax.add_patch(Rectangle(xy, step, step, ec='none', fc='#a55f16', zorder=2,
                                   label='Occupied cells' if j==0 else None))
        # The stress controls all use the same 1.60 m segment here.
        x = np.linspace(-.8-r, .8+r, 2001)
        y = np.sqrt(np.maximum(0,r*r - np.maximum(abs(x)-.8,0)**2))
        ax.plot(np.r_[x,x[::-1]], np.r_[y-r,-y[::-1]-r], '--', color='#364b6a',
                lw=1.4, label='Physical capsule')
        ax.plot([-.8,.8],[-r,-r],color='#1f3042',lw=2,label='Physical segment')
        for j,(cx,cy,a,b,beta) in enumerate(w['frames']):
            c,s = np.cos(beta),np.sin(beta)
            poly = np.array([[-a,-b],[a,-b],[a,b],[-a,b]]) @ [[c,s],[-s,c]] + [cx,cy]
            ax.add_patch(Polygon(poly, closed=True, fill=False, ec='#007467', lw=2.1,
                                 label='Detected rectangles' if j==0 else None, zorder=4))
        ax.scatter(*w['point'], s=84, color='#b12636', edgecolor='white', zorder=5,
                   label='Robot center at contact')
        if i < 2:
            ax.set(xlim=(-.99,-.74), ylim=(-.095,.05))
            label = 'Frozen path'
        else:
            ax.set(xlim=(-1.22,.18), ylim=(-.75,.095))
            label = 'Feedback'
        ax.set_aspect('equal')
        ax.set_title(f"{label}   /   {key}   /   {w['rect_gap']*1000:+.1f} mm",loc='left',weight='bold')
        ax.spines[['top','right']].set_visible(False)
        ax.set_ylabel('y (m)')
    axes[-1].set_xlabel('x (m)')
    fig.subplots_adjust(top=.93,bottom=.17,hspace=.32,wspace=.24,left=.08,right=.98)
    fig.legend(*axes[-1].get_legend_handles_labels(), loc='lower center', ncol=3,frameon=False)
    fig.savefig(out/'contacts.png', dpi=150, bbox_inches='tight')
    plt.close(fig)


def bundle(root, out):
    summary = read(root/'summary.json')
    records = {}
    for name, digest in summary['logs'].items():
        if sha(root/name) != digest:
            raise ValueError(name)
        row = read(root/name)
        assert all(len(scan['frames'])==len(scan['faces']) for scan in row['scans'])
        assert all(s['ms']==100*i for i,s in enumerate(row['scans']))
        assert all(r['ms']==50*i and r['n']==len(row['scans'][i//2]['frames'])
                   for i,r in enumerate(row['rows']))
        records[Path(name).stem] = row
    assert len(records)==40
    scans = [s for row in records.values() for s in row['scans']]
    single = [s['deficits'] for s in scans if len(s['frames'])==1]
    summary.update(scans=len(scans), single=len(single),
                   histogram=dict(sorted(Counter(len(s['frames']) for s in scans).items())),
                   deficits_gt_1mm={k:sum(s[k]>.001 for s in single) for k in ('end','front','rear')},
                   replay_count=sum(len(v['replay']) for v in records.values()))
    out.mkdir(exist_ok=False, parents=True)
    plot(records, out)
    # Preserve the original per-trial JSON bytes for SHA-256 checks.
    with ZipFile(out/'logs.zip', 'x') as archive:
        for name in summary['logs']:
            archive.writestr(ZipInfo(name), (root/name).read_bytes(), compress_type=ZIP_DEFLATED)
    write_json(out/'summary.json', summary)


if __name__ == '__main__':
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    bundle(args.root, args.out)
