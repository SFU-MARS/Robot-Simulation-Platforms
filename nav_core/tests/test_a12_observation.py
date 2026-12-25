"""Guard the new observation experiment's grid and reuse boundaries."""
import numpy as np
import pytest
from benchmarks.a12_observation import covering_grid, checked_query, signature, schedule
from fast_brt.corner import WindowGrid, WindowGrid4D


def test_expand_before_replay_keeps_original_nodes_and_query_margin():
    g=WindowGrid((.4,-.2),1.,21,12)
    path=np.array([[-1.1,.2],[.6,.1]])
    new,pad=covering_grid(g,path,2)
    assert pad>0 and new.n_xy==g.n_xy+2*pad
    np.testing.assert_array_equal(new.dx,g.dx)
    for d in [0,1]:np.testing.assert_allclose(new.axes()[d][pad:-pad],g.axes()[d],atol=1e-14,rtol=0)
    assert new.contains(path,2*g.dx[0]-1e-12).all()


def test_robot_queries_never_silently_clip_xy_or_speed():
    g=WindowGrid4D((0.,0.),1.,11,12,n_v=3,v_min=.1,v_max=1.)
    values=np.ones(g.shape)
    assert checked_query(g,values,[0.,0.,.5,3*np.pi])==pytest.approx(1.)
    with pytest.raises(ValueError,match='XY'):checked_query(g,values,[1.01,0.,.5,0.])
    with pytest.raises(ValueError,match='speed'):checked_query(g,values,[0.,0.,0.,0.])


def test_reuse_key_changes_with_problem_not_dict_order():
    old=dict(contract='fixed',ell='first')
    assert signature(old)==signature(dict(ell='first',contract='fixed'))
    assert signature(old)!=signature(dict(contract='fixed',ell='second'))
    assert signature(old)!=signature(dict(contract='new_grid',ell='first'))


def test_snapshot_repeats_do_not_count_as_new_scans():
    for robot,count in [('burger',5),('qbot_forward',3)]:
        rows=schedule(robot)
        scans=[r for r in rows if r['action']=='scan']
        assert len(scans)==count
        np.testing.assert_allclose(np.diff([r['time_s'] for r in scans]),.1)
        assert rows[1]['action']==rows[-1]['action']=='same_snapshot'


def test_physical_state_query_uses_model_units_and_qbot_axis_order():
    from benchmarks.a12_observation import model_query
    from nav_core.robots import load_profile
    burger=load_profile('burger');qbot=load_profile('qbot_forward')
    np.testing.assert_allclose(model_query(burger,np.array([.2,.3,.7])),[2.,3.,.7])
    np.testing.assert_allclose(model_query(qbot,np.array([1.6,3.2,.7,.4])),[1.,2.,.5,.7])
