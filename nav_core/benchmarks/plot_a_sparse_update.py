"""Publish sparse-A1 scheduling results without touching original A1 evidence."""
import argparse
import json
import os
from pathlib import Path
import re
import time

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from benchmarks.a_theory_validation import write_json
from benchmarks import a1_plot_style as style


def publish(source, dest):
    rows = [json.loads(p.read_text()) for p in sorted(source.glob('*_A??.json'))]
    dest.mkdir(parents=True, exist_ok=True)
    for row in rows:
        write_json(dest/(row['id']+'.json'), row)
    all_names = [f'{r}_A{i:02}' for r in ('burger', 'qbot_forward') for i in range(1, 17)]
    present = {r['id'] for r in rows}
    summary = dict(completed=len(rows), requested=32,
        passed=sum(r['passed'] for r in rows), pending=[n for n in all_names if n not in present],
        failed=[r['id'] for r in rows if not r['passed']],
        source_directory=str(source),
        settings=rows[0]['settings'] if rows else None,
        scope='Execution equivalence at the original stopping tolerance/budget; not additional fixed-point/physical-safety evidence.',
        timing_scope='Paired wall times under the recorded worker concurrency; JIT excluded. Exploratory timing, not an isolated-core latency guarantee.',
        groups={})
    for robot in ('burger','qbot_forward'):
        subset = [r for r in rows if r['id'].startswith(robot+'_')]
        if not subset: continue
        batches = subset[0]['settings']['batches']
        summary['groups'][robot] = dict(completed=len(subset), batches={})
        for batch in batches:
            variants = [r['variants'][str(batch)] for r in subset]
            baseline = sum(r['full']['max']['seconds']+r['full']['min']['seconds'] for r in subset)
            sparse = sum(v['max']['seconds']+v['min']['seconds'] for v in variants)
            summary['groups'][robot]['batches'][str(batch)] = dict(
                all_exact=all(v['max_comparison']['bitwise_equal'] and v['min_comparison']['bitwise_equal'] for v in variants),
                median_max_speedup=float(np.median([v['max_speedup'] for v in variants])),
                median_min_speedup=float(np.median([v['min_speedup'] for v in variants])),
                median_total_speedup=float(np.median([v['sparse_max_sparse_min_speedup'] for v in variants])),
                sum_time_ratio=baseline/sparse,
                total_baseline_seconds=baseline, total_sparse_seconds=sparse,
                median_max_work_ratio=float(np.median([v['max_work_ratio'] for v in variants])),
                median_min_work_ratio=float(np.median([v['min_work_ratio'] for v in variants])))
    write_json(dest/'summary.json', summary)
    if not rows:
        print('No completed cases yet; wrote explicit pending summary.', flush=True)
        return summary
    fig, axes = plt.subplots(2, 2, figsize=(15, 8), constrained_layout=True)
    colors = [style.DETECTED, style.METHOD]
    for row, (robot, label) in enumerate([('burger','Burger'), ('qbot_forward','forward-only QBot')]):
        cases = {r['id']:r for r in rows if r['id'].startswith(robot+'_')}
        ax, timing = axes[row]
        ax.axhline(1, color='.35', ls='--', lw=1)
        for i in range(1, 17):
            r = cases.get(f'{robot}_A{i:02}')
            if r is None:
                ax.axvspan(i-.4, i+.4, color='.94')
                timing.axvspan(i-.4, i+.4, color='.94')
                continue
            batch = str(r['settings']['batches'][0]); v = r['variants'][batch]
            for j, key in enumerate(['full_max_sparse_min_speedup','sparse_max_sparse_min_speedup']):
                ax.bar(i+(-.18 if j==0 else .18), v[key], width=.34, color=colors[j],
                       label=['Full max + sparse min','Sparse max + sparse min'][j] if i==min(int(k[-2:]) for k in cases) else None)
            timing.scatter(i-.12,r['full']['max']['seconds']+r['full']['min']['seconds'],color=style.REFERENCE,marker='s',
                           label='Full max + full min' if i==min(int(k[-2:]) for k in cases) else None)
            timing.scatter(i+.12,v['max']['seconds']+v['min']['seconds'],color=colors[1],marker='o',
                           label='Sparse max + sparse min' if i==min(int(k[-2:]) for k in cases) else None)
        ax.set(title=label+' | speedup (higher is faster)', ylabel='Full baseline / method time')
        timing.set(title=label+' | solver wall time', ylabel='Seconds (log scale)', yscale='log')
        for panel in (ax,timing):
            panel.set_xticks(range(1,17), [f'{i:02}' for i in range(1,17)])
            panel.set_xlabel('A1 case'); panel.set_xlim(.4,16.6)
            panel.grid(axis='y', alpha=.2); panel.set_axisbelow(True)
            if cases: panel.legend(fontsize=8)
    fig.suptitle(f'Sparse execution of the detection follow-up | {len(rows)}/32 complete\n'
                 'Same geometry / operator / CFL / budget; grey columns pending; no online windows', fontsize=14)
    fig.savefig(dest/'scheduling.png', dpi=160); plt.close(fig)
    print('Published',len(rows),'/32 scheduling cases;',summary['passed'],'exact matches',flush=True)
    return summary


def update_docs(summary, dest):
    root = Path(__file__).resolve().parents[2]
    for folder, zh in [('docs',False),('docs_zh',True)]:
        url = Path(os.path.relpath(dest.resolve(), root/folder)).as_posix()
        n, passed = summary['completed'], summary['passed']
        status = (f'**Sparse scheduling：{n}/32 完成，{passed}/{n} 通过 execution-equivalence 对照。**' if zh else
                  f'**Sparse scheduling: {n}/32 complete; {passed}/{n} pass the execution-equivalence comparison.**')
        status += (' Pending 不计入通过数；这一项不改变detection baseline 的 fixed-point convergence flags。\n\n' if zh else
                   ' Pending cases are not passes; this does not change the detection baseline fixed-point convergence flags.\n\n')
        status += '| Dynamics | Completed / 16 | Median max speedup | Median min speedup | Median total speedup | Median max / min work ratio |\n|---|---:|---:|---:|---:|---:|\n'
        for robot,label in [('burger','Burger'),('qbot_forward','forward-only QBot')]:
            g = summary['groups'].get(robot)
            if not g:
                status += f'| {label} | 0 | — | — | — | — |\n';continue
            batch = '1' if '1' in g['batches'] else next(iter(g['batches']))
            b = g['batches'][batch]
            status += (f'| {label} | {g["completed"]} | {b["median_max_speedup"]:.2f}× | '
                       f'{b["median_min_speedup"]:.2f}× | {b["median_total_speedup"]:.2f}× | '
                       f'{b["median_max_work_ratio"]:.3f} / {b["median_min_work_ratio"]:.3f} |\n')
        status += ('\nSpeedup > 1 表示更快；work ratio < 1 表示更少 stencil evaluations。计时排除 JIT，包含 setup/queue/final audit；是记录的 concurrency 下的探索性结果，不是 isolated-core latency guarantee。\n\n' if zh else
                   '\nSpeedup > 1 is faster; work ratio < 1 means fewer stencil evaluations. Timings exclude JIT and include setup/queue/final audit, under the recorded concurrency; they are not isolated-core latency guarantees.\n\n')
        status += f'[Execution summary]({url}/summary.json)\n'
        if n:status += f'\n![Sparse execution comparison]({url}/scheduling.png)\n'
        p=root/folder/'04.1_experiment_a1.1.md'
        text=p.read_text();pattern=r'<!-- SPARSE_EXECUTION_STATUS_START -->.*?<!-- SPARSE_EXECUTION_STATUS_END -->'
        if not re.search(pattern,text,re.S):raise ValueError('sparse status marker missing: '+str(p))
        text=re.sub(pattern,lambda _: '<!-- SPARSE_EXECUTION_STATUS_START -->\n'+status+'<!-- SPARSE_EXECUTION_STATUS_END -->',text,flags=re.S)
        p.write_text(text)
        if n==32 and passed==32:
            p=root/folder/'08_roadmap.md';text=p.read_text()
            text=text.replace('the full 32-case paired run is underway','all 32 full-budget paired cases match the full baseline; online-window integration is still pending')
            text=text.replace('完整 32-case paired run 正在运行','完整 32-case full-budget paired run 全部匹配 full baseline；尚未接回 online windows')
            p.write_text(text)


def watch(source, dest, log, max_hours):
    deadline = time.monotonic()+max_hours*3600
    previous = None
    while True:
        names=tuple(sorted(p.name for p in source.glob('*_A??.json')))
        if names!=previous:
            summary=publish(source,dest);update_docs(summary,dest);previous=names
            if summary['completed']==32:
                if summary['passed']!=32:raise RuntimeError('completed with scheduling failures')
                print('COMPLETE: 32 exact comparisons published; EN/ZH A1 and roadmap updated.',flush=True)
                return
        full=len(list(source.glob('*_A??_full.json')))
        print('WATCH completed',len(names),'/32; full baselines saved',full,'/32',flush=True)
        if log and log.exists() and 'Traceback (most recent call last)' in log.read_text():
            raise RuntimeError('benchmark failed; inspect '+str(log))
        if time.monotonic()>=deadline:
            raise TimeoutError('watch timeout; pending cases remain pending')
        time.sleep(45)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source',type=Path,default=Path('outputs/a1_sparse_full32'))
    parser.add_argument('--dest',type=Path,default=Path('benchmarks/results/experiment_a/a1_sparse_update'))
    parser.add_argument('--watch',action='store_true',help='Publish completed cases and update existing EN/ZH A1 status markers')
    parser.add_argument('--log',type=Path,help='Benchmark log to monitor for a traceback')
    parser.add_argument('--max-hours',type=float,default=3.)
    args=parser.parse_args()
    if not np.isfinite(args.max_hours) or args.max_hours<=0:
        parser.error('--max-hours must be positive and finite')
    if args.watch:watch(args.source,args.dest,args.log,args.max_hours)
    else:publish(args.source,args.dest)
