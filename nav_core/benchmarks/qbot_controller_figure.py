"""Plot the fitted M5 timeout split and the first strict rate decision in 058."""
import argparse
import base64
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


def draw(q, dest):
    case = json.loads((q/'switch_full.json').read_text())
    if case['id'] != 'qbot_test_058' or (case['tick'],case['substep']) != (46,0):
        raise ValueError('unexpected decision')
    ids = ['022','037','065','095','101','107','100','104','112']
    tails = [json.loads((q/'onecell/trajectories'/f'qbot_test_{i}_M5.json').read_text())['decisions'][-100:]
             for i in ids]
    nominal = [np.median([d['nominal'][0] for d in tail]) for tail in tails]
    applied = [np.median([np.mean(np.array(d['commands'])[:,0]) for d in tail]) for tail in tails]
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(11,4.6), layout='constrained')
    colors = ['#15567a','#cb512f']
    x = np.arange(len(ids))
    ax.bar(x, nominal, color=colors[0], width=.65, label='MPPI proposal')
    ax.scatter(x, applied, marker='D', s=24, color=colors[1], label='Applied', zorder=4)
    ax.set(xticks=x, xticklabels=ids, ylim=(-.065,.65), ylabel='Median acceleration (m/s²)',
           xlabel='Case ID · last 10 seconds')
    ax.set_title('M5   /   Nine timeouts at 4 cm', loc='left', weight='bold')
    ax.axvline(5.5, ls=':', c='#627889')
    ax.text(2.5,.564,'600 / 600 modified', ha='center')
    ax.text(7,.564,'0 / 300',ha='center')
    ax.legend(frameon=False, loc='center right', fontsize=9)
    for j,(key,label) in enumerate([('original','6 cm fit'),('tight','4 cm fit')]):
        slack = case[key]['slack_mm']
        bars = bx.bar(np.arange(3)+(j-.5)*.38, slack, width=.36, color=colors[j], label=label)
        bx.bar_label(bars, fmt='%+.3f', fontsize=9, padding=4)
    bx.set(xticks=range(3),xticklabels=['MPPI','a = 0','a = −0.25'], ylim=(-1.25,1.32),
           ylabel='CBF slack (mm)', xlabel='Candidate acceleration (m/s²) · same turn rate')
    bx.set_title('058   /   First different action at 4.60 s', loc='left', weight='bold')
    bx.legend(frameon=False, loc='upper left')
    for a in (ax,bx):
        a.axhline(0, lw=1, color='#475867')
        a.spines[['right','top']].set_visible(False)
        a.spines[['left','bottom']].set_color('#99aaba')
        a.set_axisbelow(True)
        a.grid(axis='y',alpha=.16)
    fig.savefig(dest/'qbot_controller.png', dpi=165)
    plt.close(fig)


def gallery(dest, path):
    panels = [
        ('01　Local update window', 'padding_decisions', '左图的外框是求解域，内框是可查询区域。两框间的 padding 不会给障碍物增加物理半径。'),
        ('02　Primitive V₀ 查询边界', 'primitive_seam', '同一张冻结地图，左图是查表与解析下界之间的切换，右图是局部修正进入查询范围。横轴是相对位置，纵轴是 HJ margin。'),
        ('03　normal-QBot 的窄通道', 'qbot_gap_fit', '同一批 LiDAR 观测下，拟合方向会改变膨胀后的墙端。080 的物理可用宽度为 130 mm。'),
        ('04　normal-QBot controller', 'qbot_controller', '左图的六组几乎每次都要求向前加速，filter 持续修改命令。右图中 slack ≥ 0 才满足 strict CBF。058 的 a = 0 在两种拟合下跨过了阈值。')]
    html = ['''<!doctype html><html lang="zh"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>HJ 查询边界与 normal-QBot</title>
<style>body{max-width:1120px;margin:36px auto;padding:0 4%;font:17px/1.6 system-ui;color:#183044}
h2{margin-top:42px;border-top:1px solid #bacbd4;padding-top:22px}img{width:100%}p{max-width:52em}</style>
<h1>HJ 查询边界与 normal-QBot</h1><p>2026-12-15 · 前两图来自 Burger，后两图来自 normal-QBot。所有图片都嵌在此文件中，可离线放大查看。</p>''']
    for title, name, note in panels:
        data = base64.b64encode((dest/(name+'.png')).read_bytes()).decode()
        html.append(f'<section><h2>{title}</h2><p>{note}</p><img alt="{title}" src="data:image/png;base64,{data}"></section>')
    path.write_text(''.join(html)+'</html>')


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('q', type=Path)
    ap.add_argument('dest', type=Path)
    args = ap.parse_args()
    draw(args.q, args.dest)
    gallery(args.dest, args.q/'figures.html')
