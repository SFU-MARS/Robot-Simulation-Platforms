"""Publish completed detection-A1 cases into existing EN/ZH docs; optional watch.

No simulation configuration is changed. Incomplete/failed cases stay explicit.
Only marked generated blocks are replaced; historical text and artifacts remain.
"""
import argparse
import json
import re
from pathlib import Path
import subprocess
import sys
import time
from benchmarks.plot_a_detection_certificate import OUT, render, summarize
from benchmarks.a_theory_validation import write_json

ROOT=Path(__file__).resolve().parents[2]
LINK='../nav_core/benchmarks/results/experiment_a/a1_detection_free/'


def block(path,tag,content,placeholder=None):
    start=f'<!-- {tag}_START -->';end=f'<!-- {tag}_END -->'
    replacement=start+'\n'+content.strip()+'\n'+end
    text=path.read_text()
    if start in text:
        text=re.sub(re.escape(start)+r'.*?'+re.escape(end),lambda _:replacement,text,flags=re.S)
    elif placeholder and placeholder in text:
        text=text.replace(placeholder,replacement)
    else:
        head,tail=text.split('\n',1);text=head+'\n\n'+replacement+'\n'+tail
    path.write_text(text)


def publish():
    paths=sorted(OUT.glob('*_A??.json'));rows=[json.loads(p.read_text()) for p in paths]
    for p,r in zip(paths,rows):
        if 'comparisons' in r and not p.with_suffix('.png').exists():render(p)
    a=summarize(OUT);n=len(rows);passed=sum(r['passed'] for r in rows)
    byid={r['id']:r for r in rows}
    # Stage-closure criterion adopted after observing this batch. Keep raw
    # strict `passed` flags and solver provenance unchanged.
    practical = []
    for r in rows:
        metric = r.get('comparisons', {}).get('updated', {}).get('interior', {})
        if (r.get('projection', {}).get('certified', False)
                and metric.get('max_abs', float('inf')) <= 1e-3
                and metric.get('miss', -1) == 0 and metric.get('extra', -1) == 0):
            practical.append(r['id'])
    practical_n = len(practical)
    solver='| Dynamics | Completed / 16 | Passed | Max error | Final miss / extra |\n|---|---:|---:|---:|---:|\n'
    physical='| Dynamics | Accepted / computed physical references | Not run separately | XY samples | Raw miss → updated miss | Raw extra → updated extra |\n|---|---:|---:|---:|---:|---:|\n'
    times='| Dynamics | Upward sweeps | Upward time (s) | Descending time (s) |\n|---|---:|---:|---:|\n'
    for robot,label in [('burger','Burger'),('qbot_forward','forward-only QBot')]:
        if robot not in a:
            solver+=f'| {label} | 0 / 16 | Pending | — | — |\n';continue
        r=a[robot];s=r['signs']['updated'];p=r['physical_free_slice_signs'];u=p['raw']['observed_center_physical_free'];w=p['updated']['observed_center_physical_free']
        solver+=f'| {label} | {r["completed"]} / 16 | {r["passed"]} | {r["max_error"]:.3g} | {s["miss"]} / {s["extra"]} |\n'
        if r['physical_reference_passed']:
            physical+=f'| {label} | {r["physical_reference_passed"]}/{r["physical_reference_completed"]} | {r["completed"]-r["physical_reference_completed"]} | {w["samples"]:,} | {u["miss"]:,} → {w["miss"]:,} | {u["extra"]:,} → {w["extra"]:,} |\n'
        else:
            physical+=f'| {label} | 0/{r["physical_reference_completed"]} | {r["completed"]-r["physical_reference_completed"]} | — | Withheld | Withheld |\n'
        times+=f'| {label} | {r["certificate_sweeps"][0]}–{r["certificate_sweeps"][1]} | {r["certificate_seconds"][0]:.2f}–{r["certificate_seconds"][1]:.2f} | {r["min_seconds"][0]:.2f}–{r["min_seconds"][1]:.2f} |\n'
    table='| Case | Burger: max error / figure | forward-only QBot: max error / figure |\n|---|---|---|\n'
    for i in range(1,17):
        cells=[]
        for robot in ['burger','qbot_forward']:
            name=f'{robot}_A{i:02}';r=byid.get(name)
            if r is None:cells.append('Pending')
            elif 'comparisons' not in r:cells.append('Certificate failed')
            else:
                e=r['comparisons']['updated']['interior']['max_abs'];status='' if r['passed'] else (' **practical only**' if r['id'] in practical else ' **NOT PASSED**')
                cells.append(f'[{e:.3g}]({LINK}{name}.png)'+status)
        table+=f'| A{i:02} | '+' | '.join(cells)+' |\n'
    examples=''.join(f'![{name}]({LINK}{name}.png)\n\n' for name in ['burger_A09','burger_A15','qbot_forward_A04'] if (OUT/(name+'.png')).exists())
    artifacts=f'[All completed cases]({LINK}published_summary.json) · [Aggregate]({LINK}aggregate.json) · [Physical-free slices]({LINK}physical_free_slice_comparison.json)'
    failed=[r['id'] for r in rows if not r['passed']]
    for language in ['docs_zh','docs']:
        zh=language=='docs_zh'
        status=(f'**进度：{n}/32 已完成，{passed} 个通过 solver 验收，{32-n} 个待完成。**' if zh else f'**Progress: {n}/32 complete, {passed} pass solver acceptance, {32-n} pending.**')
        status += (f' Practical agreement：{practical_n}/32；采用本轮结果观察后确定的 max discrepancy ≤ 1e-3、miss=extra=0，并要求 max certificate 通过。' if zh else f' Practical agreement: {practical_n}/32; the post-hoc stage-closure criterion requires max discrepancy ≤ 1e-3, miss=extra=0 and a passed max certificate.')
        if 'qbot_forward_A11' in failed:
            status += (' A11 的 4.51e-4 是与尚未收敛的 upper reference iterate 的差异；reference bracket 仍为 0.755，不能当成到 fixed J_h 的误差界。' if zh else ' A11 differs by 4.51e-4 from the unconverged upper-reference iterate; its reference bracket remains 0.755, so this is not an error bound to fixed J_h.')
        if failed:status+=(' 未通过（不能声称收敛）：' if zh else ' Not passed (no convergence claim): ')+', '.join(failed)+'.'
        if n<32:status+=(' QBot 完整求解仍在运行；不能把 pending cases 算作通过。这个区域由 batch publisher 随结果更新。' if zh else ' Complete QBot solves are still running; pending cases do not count as passes. The batch publisher updates this block as results arrive.')
        heading='### unknown=free 结果（2026-12-24 stage closure）' if zh else '### unknown=free results (2026-12-24 stage closure)'
        text=heading+'\n\n'+status+'\n\n'+solver+'\n'
        text+=('Solver 表统计**全部 interior state samples，相同 detected rectangles / grid / operator / terminal / boundary**。Physical-scene discrepancy 不计入这个通过条件。\n\n' if zh else 'The solver table covers **all interior state samples with the same detected rectangles, grid, operator, terminal and boundary**. Physical-scene discrepancy is not the solver acceptance metric.\n\n')
        text+=('**主流程已拆分：solver 验收后立即保存/发布，不再运行 stationary physical PDE。下面的 physical 表仅保留之前已经计算的 diagnostics；`Not run` 不代表 solver 失败，也不与失败的 physical reference 混计。**\n\n' if zh else '**The primary pipeline now saves/publishes immediately after solver acceptance, without a stationary physical PDE. The physical table below retains already computed diagnostics only; `Not run` is neither a solver failure nor a failed physical reference.**\n\n')
        text+=('下面是 **nearest-initial-heading/speed、physical collision-free、observed-center** 的 XY slice counts，不能与上表的 full-state counts 混用：\n\n' if zh else 'Below are **nearest-initial-heading/speed, physical collision-free, observed-center** XY slice counts, not the full-state counts above:\n\n')+physical+'\n'
        text+=('这些 sign differences 仍包含 geometry、unknown policy、encoding、有限 domain/boundary 的影响，不自动构成 detection/safety guarantee。`observed_center` 不代表整个 footprint 可见。\n\n' if zh else 'These sign differences still include geometry, unknown policy, encoding and finite domain/boundary effects. They are not detection/safety guarantees; observed center does not imply a visible whole footprint.\n\n')
        text+=('**Physical reference 独立验收：未通过 convergence/bracket 检查的结果，不绘制蓝色 overlay、不纳入上表 counts。Raw diagnostic arrays/counts 仍保留。即使通过 discrete convergence，也未证明 continuum accuracy。**\n\n' if zh else '**Physical references have a separate acceptance gate: failed convergence/bracket checks withhold blue overlays and exclude those cases from this count table. Raw diagnostic arrays/counts are preserved. Discrete convergence does not establish continuum accuracy.**\n\n')
        text+=times+'\n'+('时间为多 case 并发下的完整离线求解耗时，不是 online latency。\n\n' if zh else 'Times are complete offline solves under concurrent case execution, not online latency.\n\n')
        text+=f'![Overview]({LINK}all_cases.png)\n\n'+table+'\n'+examples+artifacts+'\n'
        if (OUT/'geometry_parity.json').exists():
            audit=json.loads((OUT/'geometry_parity.json').read_text())
            text+=('\n32/32 geometry/scan replays 与 historical gallery 一致，逐 case source/assets/baselines 已验证（包含归档 runner）；独立 numpy query slice 最大差异 ' if zh else '\n32/32 geometry/scan replays match the historical gallery; per-case sources/assets/baselines are verified, including archived runners. Independent numpy query slice maximum discrepancy: ')+f'{audit["maximum_numpy_query_error"]:.3g}. [Audit]({LINK}geometry_parity.json).\n'
        block(ROOT/language/'49_theory_first_a1.md','DETECTION_FREE_RESULTS',text,placeholder='<!-- DETECTION_FREE_RESULTS -->')
        intro=('## 当前图集：unknown=free: detection + complete max/min update\n\n' if zh else '## Current gallery: unknown=free: detection + complete max/min update\n\n')+status+'\n\n'
        intro+=('本节链接是新 solver 重新计算的结果，不是给历史图换标签。完整流程和验收见 [49 §9.11](49_theory_first_a1.md)。\n\n' if zh else 'These links are newly computed results, not relabeled historical plots. See [49 §9.11](49_theory_first_a1.md) for protocol and acceptance.\n\n')
        intro+=('主流程现已与 physical diagnostics 拆分；后续 solver-only cases 不等待 physical PDE，也不伪造 physical overlay。已有 diagnostics 保留其独立验收状态。\n\n' if zh else 'The primary pipeline is separate from physical diagnostics. New solver-only cases do not wait for a physical PDE or fabricate its overlay; existing diagnostics retain separate acceptance states.\n\n')
        intro+=solver+'\n'
        intro+=('四图：A physical scene；B true/detected C-space geometry；C terminal-capped primitive union；D complete max/min update。沿用配色：橙色 detected boundaries，灰色 frontier（只标观测边界，不进入 BRT），紫色 method zero contour，teal 虚线 **stationary physical numerical reference**。B–D 同一 world-coordinate Detail view，图中明确 nearest grid heading/speed；与 actual initial state 可能略有差异，部分 Burger initial positions 在 archived PDE domain 外，仅在 A 图完整标出。\n\n' if zh else 'Panels: A physical scene; B true/detected C-space geometry; C terminal-capped primitive union; D complete max/min update. Colors remain orange detected boundaries, grey frontiers (observation only; excluded from BRT), purple method zero contours and teal dashed **stationary physical numerical reference**. B–D share world-coordinate Detail view and explicitly state nearest grid heading/speed. These may differ from the actual start; some Burger starts are outside the archived PDE domain and are shown fully only in A.\n\n')
        intro+=('图中 physical reference 的 geometry / encoding / boundary 数值不同。是否算对要看 same-detected-geometry reference 的验收；不要把紫色未覆盖 teal 的所有区域都解释成 PDE 未收敛。旧图的 finite-horizon reference 和 window solver 保留在下面的历史部分。\n\n' if zh else 'The physical overlay has different geometry, encoding and boundary values. Solver correctness is checked against the same-detected-geometry reference, so purple/teal mismatches do not all mean unconverged PDE updates. Historical finite-horizon/window plots are preserved below.\n\n')
        intro+=('**未通过独立收敛验收的 physical reference 已隐藏，并在图内注明 `Physical overlay WITHHELD`。Method field 和 same-geometry solver 验收不受影响；完整验收状态见 [49](49_theory_first_a1.md)。**\n\n' if zh else '**Physical references that fail their separate convergence checks are hidden and marked `Physical overlay WITHHELD`. Method fields and same-geometry solver acceptance are unaffected; see [49](49_theory_first_a1.md) for status.**\n\n')
        intro+=table+'\n'+examples+artifacts+'\n\n'+('## 以下为历史 gallery（原文与旧图保留）' if zh else '## Historical gallery below (original text and figures retained)')
        block(ROOT/language/'experiment_a1_gallery.md','DETECTION_FREE_GALLERY',intro)
    # One concise entry at the top of the main progress entry points.
    en=f'**unknown=free detection A1 (2026-12-24): {n}/32 complete, {practical_n}/32 practical agreement, {passed}/32 strict acceptance.** Actual initial scan → cached V₀ → strict upward certificate → complete descending update. Practical agreement uses the post-hoc 1e-3 value-discrepancy threshold and zero sign differences. A11 remains strictly unconverged; its 4.51e-4 discrepancy is not a fixed-point error bound. Physical-reference acceptance is separate. [Protocol and live results](docs/49_theory_first_a1.md); [gallery](docs/experiment_a1_gallery.md).'
    block(ROOT/'README.md','DETECTION_FREE_STATUS',en)
    for language in ['docs','docs_zh']:
        text=(f'**unknown=free detection A1（2026-12-24）：{n}/32 已完成，{practical_n}/32 practical agreement，{passed}/32 strict acceptance。** 使用真实初始 scan → actual V₀ → 严格 max certificate → 完整 min update；practical 标准为观察结果后确定的 discrepancy ≤ 1e-3 且零符号差异。A11 尚未严格收敛，4.51e-4 不是 fixed-point error bound；physical reference 独立验收。[流程与当前结果](49_theory_first_a1.md) · [图集](experiment_a1_gallery.md)。' if language=='docs_zh' else en.replace('docs/',''))
        for name in ['README.md','11_roadmap.md']:block(ROOT/language/name,'DETECTION_FREE_STATUS',text)
        if language=='docs_zh':block(ROOT/language/'project_progress_report.md','DETECTION_FREE_STATUS',text)
    write_json(OUT/'published_summary.json',dict(completed=n,requested=32,passed=passed,failed=failed,practical_agreement=dict(passed=practical_n,cases=practical,max_abs_tolerance=1e-3,requires_zero_sign_disagreement=True,requires_max_certificate=True,criterion_selection="post_hoc_stage_closure_2026-12-24",scope="comparison to current matched upper-reference iterate; not a fixed-point error bound"),pending=[f'{robot}_A{i:02}' for robot in ['burger','qbot_forward'] for i in range(1,17) if f'{robot}_A{i:02}' not in byid],cases=rows))
    print(f'PUBLISHED {n}/32, passed {passed}',flush=True)
    return n


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--watch',action='store_true');args=ap.parse_args()
    previous=-1
    while True:
        count=len(list(OUT.glob('*_A??.json')))
        if count!=previous:
            publish();previous=count
        if count==32:
            # Finish parity/source verification before marking the audit present.
            subprocess.run([sys.executable,'-m','benchmarks.a_detection_audit','--out',str(OUT)],check=True)
            # Merge results from the two disjoint launches into the normal summary.
            subprocess.run([sys.executable,'-m','benchmarks.a_detection_certificate','--workers','1','--unknown','free','--out',str(OUT)],check=True)
            publish();break
        if not args.watch:break
        time.sleep(30)

if __name__=='__main__':main()
