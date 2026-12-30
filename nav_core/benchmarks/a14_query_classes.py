"""Stratify A1.4 fixed-K decisions by the full-grid controller's branch.

No new solves. Run from nav_core. For other bounds use --decisions and --column.
The paired.csv slack is for the WINDOW choice on the FULL field, so it cannot
alone determine the branch when the actions differ.
"""
import argparse
import csv
from pathlib import Path
from statistics import median

ROOT = Path('benchmarks/results/experiment_a')


def key(row):
    return row['group'], row['case'], row['row']


def classify(ref):
    full = int(ref['full'])
    assert full >= 0  # no infeasible references in this archive
    if full == int(ref['window']):
        # Avoid interpreting a cancellation-level score as a strict sign.
        slack = float(ref['choice_full_slack'])
        assert abs(slack) > 1.e-12
        passes = slack > 0
    else:
        # The audit marks a failure only if the full grid has an eligible
        # margin action. Without that flag a mismatch needs a fresh full query.
        assert ref['fails_rule'] == '1'
        passes = True
    if not passes:
        return 'fallback'
    return 'nominal' if full == 0 else 'margin'


def summarize(decisions, column, out, step_column):
    with (ROOT/'a14_query_audit/paired.csv').open() as stream:
        refs = [r for r in csv.DictReader(stream) if (r['K'],r['m'],r['mt'])==('256','2','1')]
    ref = {key(r):r for r in refs}
    assert len(ref)==len(refs)==859
    groups = {}
    with decisions.open() as stream:
        for r in csv.DictReader(stream):
            source = ref[key(r)]
            if 'full' in r:
                assert int(r['full']) == int(source['full'])
            tag = r[step_column] if step_column else '256'
            group = groups.setdefault(tag,{})
            assert key(r) not in group
            action = r[column]
            group[key(r)] = (None if action=='' else int(action))
    result = []
    for step, choices in groups.items():
        assert choices.keys()==ref.keys()
        for cohort in ('sudden','path','all'):
            for mode in ('nominal','margin','fallback'):
                ids = [k for k,t in ref.items() if cohort in ('all',k[0]) and classify(t)==mode]
                answered = [k for k in ids if choices[k] is not None]
                wrong = sum(choices[k]!=int(ref[k]['full']) for k in answered)
                different = [k for k in ids if ref[k]['changed']=='1']
                # Only matched actions have the selected full score in the archive.
                same = [ref[k] for k in ids if k not in different]
                result.append(dict(steps=step,group=cohort,branch=mode,count=len(ids),
                                   resolved=len(answered),unresolved=len(ids)-len(answered),wrong=wrong,
                                   mismatched_window=len(different),
                                   resolved_on_mismatches=sum(k in answered for k in different),
                                   matched_score_median=median(float(t['choice_full_slack']) for t in same),
                                   matched_max_score_error_median=median(float(t['max_slack_abs']) for t in same)))
    assert result
    with out.open('x') as stream:
        writer = csv.DictWriter(stream,fieldnames=list(result[0]),lineterminator='\n')
        writer.writeheader()
        writer.writerows(result)


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--decisions',type=Path,default=ROOT/'a14_shift_audit/decisions.csv')
    ap.add_argument('--column',default='shared')
    ap.add_argument('--step-column',default='steps')
    ap.add_argument('--out',required=True,type=Path)
    args = ap.parse_args()
    summarize(args.decisions, args.column, args.out, args.step_column)
