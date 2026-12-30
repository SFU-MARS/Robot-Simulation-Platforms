"""Offline invariants for the query experiments; no simulator or GPU required."""
from pathlib import Path
import csv

import numpy as np
import pytest

from benchmarks.a14_query_starts import fail
from benchmarks.a14_query_progress import key
from benchmarks.a14_window import pick

ROOT=Path(__file__).resolve().parents[1]/'benchmarks/results/experiment_a'


def records(name):
    with (ROOT/name).open() as f:
        return list(csv.DictReader(f))


@pytest.mark.parametrize('values,chosen,failed',[
    ([.11,.07,.10],0,True),
    ([.11,.07,.10],1,False),
    ([.11,.025,.05],0,True),
    ([.11,.025,.05],1,False),
    ([.11,.025,.05],-1,True),
])
def test_reference_rule(values,chosen,failed):
    h=np.array(values)
    assert bool(fail(chosen,h,.025))==failed
    assert not fail(pick(h,.025),h,.025)


def test_same_grid_audit():
    full=records('a14_query_progress/scaled_pass.csv')
    raw=records('a14_refine/decisions.csv')
    assert len(full)==len(raw)==1819
    for row,old in zip(full,raw):
        assert (key(row),row['arm'])==(key(old),old['arm'])
        assert row['full']==old['full'] and row['any_pass']==old['any_pass']
        assert float(old['chosen_lo'])<=float(row['full_slack'])<=float(old['chosen_hi'])
        if row['any_pass']:
            assert float(row['any_slack'])>=0


def test_four_starts_are_paired():
    data=records('a14_query_progress/starts.csv')
    assert len(data)==859*4*3
    groups={}
    for row in data:
        group=groups.setdefault((key(row),row['steps']),{})
        assert row['arm'] not in group
        group[row['arm']]=row['ref']
    assert len(groups)==859*3
    for group in groups.values():
        assert set(group)=={'ell','only','prev','cap'} and len(set(group.values()))==1


def test_no_command_on_expired_map():
    import json
    for batch in ('parallel','parallel30','phase30'):
        traces=list((ROOT/'a14_query_progress'/batch).glob('*.json'))
        assert len(traces)==18
        for path in traces:
            data=json.loads(path.read_text())
            for r in data['rows']:
                scan=r['scan']
                age=r['ms']-100*scan
                assert age in (data['phase'],data['phase']+50)
                if scan:
                    assert data['jobs'][scan]['ready_ms']<=age
                if r['idx']>=0 and data['outcome']!='late':
                    assert r['delay_ms']<=50 and age+r['delay_ms']<=100
