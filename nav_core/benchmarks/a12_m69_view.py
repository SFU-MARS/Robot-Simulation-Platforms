"""Render both versions of report 04.3 from the frozen M6–M9 summaries, without a GPU."""
import argparse
import base64
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess

import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
DATA = Path(__file__).parent / 'results/experiment_a/a12_m69'
FIGURES = DATA.with_name('a12_m69_report')
STEM = '04.3_experiment_a1.3'
INK, TEAL, RED, GOLD = '#233952', '#007568', '#ab3535', '#b76810'


def load(name):
    return json.loads((DATA / (name + '.json')).read_text())


def verify():
    for key, digest in load('hashes').items():
        file = DATA / (key.split('/')[0] + '.json')
        if hashlib.sha256(file.read_bytes()).hexdigest() != digest:
            raise ValueError(f'Unexpected summary digest for {file}')


def geometry(dest):
    """All panels show the same physical wall in the unrotated stress trial."""
    examples = load('examples')
    unit, r, ref = 1.6, .285, 3.2
    fig, axes = plt.subplots(3, 1, figsize=(9.6, 8.5))
    for ax, key, name in zip(axes, ['cover9', 'cover10', 'cover11'], ['M6', 'Extended', 'Cover']):
        trial = examples[key]['trial']
        assert trial['length'] == 1 and trial['yaw'] == 0
        half = trial['length'] * unit / 2
        width = trial['span'] * unit
        depth = min(trial['span'], ref) * unit / np.sqrt(20)
        x = np.linspace(-half-r, half+r, 1601)
        dy = np.sqrt(np.maximum(0, r*r - np.maximum(abs(x)-half, 0)**2))
        ax.fill_between(x, -r-dy, -r+dy, color='#f7c9b3', edgecolor=GOLD, lw=1.2,
                        label='Collision region for robot center')
        ax.add_patch(Rectangle((-width/2, -depth), width, depth, facecolor='#15897d40',
                               edgecolor=TEAL, lw=2, label='Primitive rectangle'))
        ax.plot([-half, half], [-r, -r], 'o-', color=INK, lw=3, markersize=6,
                label='Physical segment = given face')
        ax.plot([-half,half], [0,0], '--', color='#7140a5', lw=2.8, label='Offset by radius')
        ax.annotate('', (1.36, 0), (1.36, -depth),
                    arrowprops={'arrowstyle':'<->', 'color':TEAL, 'lw':1.6})
        ax.text(1.40, -depth/2, f'{depth:.3f} m', color=TEAL, va='center', weight='bold')
        ax.text(-1.27, .07, f'{name}    /    width {width:.3f} m', color=INK, weight='bold', fontsize=12)
        if key == 'cover9':
            ax.annotate('Exposed end', (-1., -.25), (-1.49, -.64), color=RED, weight='bold',
                        arrowprops={'arrowstyle':'->','color':RED})
        elif key == 'cover10':
            ax.annotate('Exposed rear', (.35, -.525), (.55, -.72), color=RED, weight='bold',
                        arrowprops={'arrowstyle':'->','color':RED})
        else:
            ax.text(0, -.735, 'Full capsule covered', ha='center', color=TEAL, weight='bold')
        ax.set_aspect('equal')
        ax.set(xlim=(-1.65,1.86), ylim=(-.80,.18))
        ax.axis('off')
    fig.suptitle('QBot    /    Same 1.60 m face, same 0.285 m radius', color=INK, weight='bold', fontsize=15)
    fig.legend(*axes[0].get_legend_handles_labels(), loc='lower center', ncol=2, frameon=False)
    fig.subplots_adjust(hspace=.10, bottom=.085, top=.94, left=.02, right=.98)
    fig.savefig(dest / 'geometry.png', dpi=155, bbox_inches='tight')
    plt.close(fig)


def contacts(dest):
    examples = load('examples')
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.6))
    cases = [
        ('complete1', 'complete2', .124, .1, 4., (-.088, -.038), (-.012, .007), 'Burger   /   left endpoint'),
        ('cover10', 'cover11', .285, 1.6, 3.2, (.48, 1.20), (-.68, -.37), 'QBot   /   rear edge'),
    ]
    for ax, (hit, other, radius, unit, ref, xlim, ylim, title) in zip(axes, cases):
        sample = examples[hit]['trial']
        assert sample['yaw'] == 0 and sample['status'] == 'collision'
        half = sample['length'] * unit / 2
        x = np.linspace(*xlim, 1200)
        d = np.maximum(np.abs(x) - half, 0)
        y = np.sqrt(np.maximum(radius ** 2 - d ** 2, 0))
        ax.fill_between(x, -radius-y, -radius+y, where=d <= radius, color='#f7dbcd',
                        edgecolor=GOLD, lw=1.3, label='Disk collision region')
        width = sample['span'] * unit
        depth = min(sample['span'], ref) * unit / np.sqrt(20)
        ax.add_patch(Rectangle((-width / 2, -depth), width, depth, fill=False,
                               ls='--', lw=1.8, edgecolor=INK, label='Tested rectangle'))
        for tag, color in [(hit, RED), (other, TEAL)]:
            trial = examples[tag]['trial']
            path = [row['state'][:2] for row in trial['rows']]
            if tag == hit:
                path.append(trial['closest']['xy'])
            ax.plot(*np.array(path).T, color=color, lw=2.2, label=trial['law'].capitalize()
                    if trial['law'] != 'M6' else 'M6')
        x0, y0 = sample['closest']['xy']
        ax.scatter(x0, y0, color=RED, edgecolor='white', s=85, zorder=5)
        ax.annotate(f"{sample['clearance'] * 1000:.3f} mm", (x0, y0), xytext=(-18, -40),
                    textcoords='offset points', ha='right', color=RED, weight='bold',
                    arrowprops={'arrowstyle': '->', 'color': RED})
        ax.set(xlim=xlim, ylim=ylim, xlabel='Local x (m)', ylabel='Local y (m)')
        ax.set_aspect('equal')
        ax.set_title(title, loc='left', color=INK, weight='bold', pad=12)
        ax.legend(loc='upper center', bbox_to_anchor=(.5, -.27), ncol=2, frameon=False, fontsize=9)
    fig.subplots_adjust(wspace=.27, bottom=.28, left=.085, right=.98)
    fig.savefig(dest / 'contacts.png', dpi=160, bbox_inches='tight')
    plt.close(fig)


def work(dest):
    rows = [r['arms'] for r in load('paired')['rows'].values() if r['kind'] == 'addition']
    methods = ['M4', 'M7', 'M8', 'Previous', 'M9', 'Delta']
    assert len(rows) == 11
    n = sum(r['M4']['check']['n'] for r in rows)
    first = [100 * sum(r[m]['first'] for r in rows) / n for m in methods]
    total = [sum(r[m]['eval'] for r in rows) / 1e9 for m in methods]
    fig, axes = plt.subplots(1, 2, figsize=(11, 3.7), layout='constrained')
    for ax, numbers, title, unit in zip(axes, [first, total],
            ['First sweep   /   share of grid', 'All sweeps   /   billions of evaluations'], ['%', '']):
        bars = ax.barh(methods, numbers, color=[INK]*3+[TEAL]*3, height=.6)
        ax.bar_label(bars, labels=[f'{v:.2f}%' if unit else f'{v:.4f}' for v in numbers], padding=5)
        ax.set_xlim(0, max(numbers)*1.25)
        ax.invert_yaxis()
        ax.set_title(title, loc='left', weight='bold', color=INK)
        ax.spines[:].set_visible(False)
        ax.tick_params(length=0)
        ax.set_xticks([])
    fig.savefig(dest / 'work.png', dpi=160)
    plt.close(fig)


# Distances below are physical meters for the two length-one trials.
WIDGET = """
<section id="placement" hidden>
  <strong id="explore"></strong>
  <p><select id="robot" aria-label="Robot"><option>QBot</option><option>Burger</option></select>
  <button id="raw">M6</button> <button id="ext">Extended</button>
  <button id="cover">Cover</button></p>
  <label><span id="spanLabel"></span> <input id="span" type="range" min="0" max="1000" value="0"></label>
  <svg viewBox="0 0 720 235" role="img" aria-labelledby="explore">
    <rect id="disk" fill="#f7c9b3" stroke="#b76810"/>
    <rect id="box" fill="#15897d" fill-opacity=".25" stroke="#007568" stroke-width="2"/>
    <line id="wall" stroke="#233952" stroke-width="5" stroke-linecap="round"/>
    <line id="front" stroke="#7140a5" stroke-width="3" stroke-dasharray="8 6"/>
  </svg>
  <output id="status" aria-live="polite"></output>
</section>
<script>
(() => {
  const el = id => document.getElementById(id);
  const zh = document.documentElement.lang === 'zh';
  el('explore').textContent = zh ? '拖动宽度，观察端帽和背面。这里只改变几何。'
      : 'Vary the width to inspect both ends and the rear. Geometry only.';
  el('spanLabel').textContent = zh ? '矩形宽度' : 'Rectangle width';
  const mm = v => Math.round(1000 * Math.max(v,0));
  function draw(mode) {
    const [length,r,cap] = el('robot').value === 'Burger' ? [.1,.124,.40] : [1.6,.285,5.12];
    const ext = length + 2*r, cover = Math.max(ext,2*r*Math.sqrt(20));
    const limit = cap < cover ? .56 : 3.1;
    const canCover = 2*r*Math.sqrt(20) <= cap;
    el('cover').disabled = !canCover;
    const target = {raw:length,ext,cover}[mode];
    if (target) el('span').value = 1000*(target-length)/(limit-length);
    const width = target || length + (limit-length)*Number(el('span').value)/1000;
    const depth = Math.min(width,cap)/Math.sqrt(20);
    const scale = Math.min(670/limit,205/Math.max(2*r,Math.min(cap,limit)/Math.sqrt(20)));
    function attrs(id, values) {
      for (const [key,value] of Object.entries(values)) el(id).setAttribute(key,value);
    }
    function rect(id,w,h,rad) {
      attrs(id,{x:360-scale*w/2,y:15,width:w*scale,height:h*scale,rx:rad*scale});
    }
    rect('disk',ext,2*r,r);
    rect('box',width,depth,0);
    for (const id of ['wall','front']) {
      const y = 15 + (id === 'wall' ? r*scale : 0);
      attrs(id,{x1:360-length*scale/2,x2:360+length*scale/2,y1:y,y2:y});
    }
    const labels = zh ? ['宽度','厚度','每端缺口','背面缺口'] : ['Width','Depth','Gap per end','Rear gap'];
    const values = [width,depth,(ext-width)/2,2*r-depth];
    el('status').textContent = labels.map((s,i)=>s+' '+mm(values[i])+' mm').join('  ·  ')
      + (canCover ? '' : (zh ? '。厚度上限不足，无法 Cover。' : '. Depth cap prevents Cover.'));
  }
  el('robot').onchange = () => draw('raw');
  el('span').oninput = () => draw('slider');
  for (const mode of ['raw','ext','cover']) el(mode).onclick = () => draw(mode);
  draw('raw');
  el('placement').hidden = false;
})();
</script>
"""


STYLE = """
body{font:17px/1.7 system-ui,sans-serif;margin:auto;padding:2rem 5%;max-width:1030px;color:#22344b}
a,h2{color:#006d60}h2{margin-top:2em;border-top:2px solid #beded8;padding-top:.8em}
img{max-width:100%;height:auto}figcaption{font-size:.92em}figure{margin:2em 0}
table,pre,math[display=block]{display:block;overflow-x:auto;padding:.6em 0}
table{border-collapse:collapse;font-size:.92em}th,td{padding:.45em .75em;border-bottom:1px solid #d9e6e8}
th{background:#def1ec}pre{background:#f1f5fa;padding:1em}code{font-size:.9em}
math[display=block]{text-align:center}summary{cursor:pointer}
#placement{background:#f3f8f8;padding:1em;margin:1em 0;border-radius:12px}
button,select{padding:.4em .8em;font:inherit}input{width:65%;accent-color:#007568}
svg{width:100%;max-width:720px;display:block;margin:auto}output{font-weight:bold}
@media print{#placement{display:none}body{font-size:11pt}pre{white-space:pre-wrap;overflow-wrap:anywhere}figure,tr{break-inside:avoid}}
"""


def export(folder, lang, out):
    src = ROOT / folder / (STEM + '.md')

    def embed(match):
        path = (src.parent / match[2]).resolve()
        if path.parent == FIGURES.resolve():
            path = out / path.name
        data = base64.b64encode(path.read_bytes()).decode()
        return f'![{match[1]}](data:image/png;base64,{data})'

    md = re.sub(r'!\[([^]]*)\]\(([^)]+\.png)\)', embed, src.read_text())
    proc = subprocess.run(['pandoc', '-f', 'markdown+tex_math_dollars', '--mathml', '--no-highlight',
                           '-t', 'html5'], input=md, text=True, capture_output=True, check=True)
    if proc.stderr:
        raise ValueError(proc.stderr)
    rel = os.path.relpath(src.parent, out)
    body = re.sub(r'href="(?!https?:|#)', f'href="{rel}/', proc.stdout)
    if body.count('</figure>') != md.count('!['):
        raise ValueError('Missing figure in report 04.3')
    body = body.replace('</figure>', '</figure>' + WIDGET, 1)
    title = md.splitlines()[0].lstrip('# ')
    with (out / f'04.3.{lang}.html').open('x') as f:
        f.write(f'<!doctype html><html lang="{lang}"><meta charset="utf-8">'
                f'<meta name="viewport" content="width=device-width, initial-scale=1">'
                f'<title>{title}</title><style>{STYLE}</style><body>{body}</body></html>')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True, help='A new output directory')
    out = parser.parse_args().out.resolve()
    verify()
    out.mkdir(parents=True, exist_ok=False)
    plt.rcParams.update({'axes.spines.top': False, 'axes.spines.right': False})
    geometry(out)
    contacts(out)
    work(out)
    for folder, lang in [('docs_zh', 'zh'), ('docs', 'en')]:
        export(folder, lang, out)
