"""Timing audit helpers, independent of recorded wall time and V0 assets."""
import numpy as np
import pytest

pytest.importorskip('numba')
from benchmarks.a_burger import circles
from benchmarks.a_scenarios import load
from benchmarks.a_sync import config
from benchmarks.a_sync_report import summarize
from nav_core.robots import load_profile
from nav_core.sim.world import World, Box


def test_ideal_publication_changes_only_clock():
    frozen = load()
    cfg = config(frozen)
    assert cfg['repair']['corner_mode'] == 'sync'
    assert cfg['repair']['corner_delay'] == 'measured'
    assert frozen['study']['repair']['corner_mode'] == 'delayed'
    cfg['repair'].update(corner_mode='delayed', corner_delay='model')
    assert cfg == frozen['study']


def test_burger_swept_circle_is_independent_of_world_rotation():
    p = load_profile('burger')
    for angle in [0., .8, -2.5]:
        normal = np.array([-np.sin(angle),np.cos(angle)])
        world = World([Box(.4*normal, [.1,.1], angle)])
        d = circles(p,world,np.array([[0.,0.,angle]]))[0]
        np.testing.assert_allclose(d,[.4-.224, .2-.224],atol=1e-12)


def test_status_change_and_action_change_are_distinct():
    row = dict(corner_solves=2, corner_unconverged=1, cbf_infeasible=1, cbf_substeps=10,
               deadline_misses=2, delayed='collision', status='collision', split_s=0.)
    result = summarize([row,dict(row,split_s=None)])
    assert result['changed']==1 and result['capped']==2
    assert result['transitions']=={'collision -> collision':2}
