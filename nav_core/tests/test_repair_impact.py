"""Paired comparisons must stop at the first differing command."""
import pytest

from benchmarks.repair_impact import fresh_label, paired_prefix


def decision(h, w):
    return dict(t=0., state=[0.,0.,0.,.1], nominal=[0.,0.], commands=[[0.,w],[0.,w]],
                risk=dict(h_mm=h,best_slack_mm=1.))


def test_matching_state_only():
    a = dict(decisions=[decision(2.,.1),decision(1.,0.)])
    b = dict(decisions=[decision(2.,.2),decision(-5.,0.)],repairs=[dict(ready_s=.1)])
    d = paired_prefix(a,b,.1)
    assert d['ticks']==1 and not d['h_reduced'] and not d['sign_changed']
    b['decisions'][0]['risk']['h_mm'] = -2.
    assert paired_prefix(a,b,.1)['sign_changed']
    b['decisions'][0]['risk']['h_mm'] = 3.
    with pytest.raises(ValueError,match='raised h'):
        paired_prefix(a,b,.1)


def test_refresh_matches_both_substeps_and_same_proposal():
    a = dict(decisions=[decision(2.,.1)])
    b = dict(decisions=[decision(1.,.2)],repairs=[dict(ready_s=.1)])
    first = paired_prefix(a,b,.1)['first']
    row = dict(mode='shifted', t=0., nominal=first['nominal'],
               m4=dict(commands=first['m4_commands'], h_mm=2.),
               m5=dict(commands=first['m5_commands'], h_mm=1.,converged=True),
               fresh=dict(commands=[[0.,.1],[0.,.2]],converged=True))
    assert fresh_label(first,row)=='different_from_both'
    row['fresh']['commands'] = first['m4_commands']
    assert fresh_label(first,row)=='matches_M4'
    row['fresh']['commands'] = first['m5_commands']
    assert fresh_label(first,row)=='matches_M5'
    row['fresh']['converged'] = False
    assert fresh_label(first,row)=='unconverged'
    row['nominal'] = [1.,.1]
    with pytest.raises(ValueError,match='proposal'):
        fresh_label(first,row)
