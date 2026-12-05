"""Offline tests of the planning core (no ROS, no simulation needed).
Run from the repository root:  python3 -m pytest -q assignments/hw02/my_solution/hw02_solution/test
"""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from hw02_solution.planner_core import (CollisionChecker, GridInfo, PRMParams, PRMPlanner,  # noqa
                                        astar, build_cspace, grid_connected, raw_occupied)

INFO = GridInfo(0.025, 320, 240)
START, GOAL = (1.0, 3.0), (7.0, 3.0)


def scenario():
    try:
        from hw02_sim import scenario as sc
        return sc
    except ImportError:
        pytest.skip('hw02_sim not sourced')


def cspace(layout):
    sc = scenario()
    return build_cspace(sc.raw_map(layout) != 0, INFO, 0.30), sc


def test_unknown_cells_are_occupied():
    data = np.zeros(INFO.width * INFO.height, int); data[5] = -1; data[7] = 50
    raw = raw_occupied(data, INFO)
    assert raw.flat[5] and raw.flat[7] and not raw.flat[6]


def test_inflation_is_conservative():
    """A single occupied cell: every point within 0.30 m of that cell must be occupied in
    C-space; a point clearly farther away must stay free."""
    raw = np.zeros((INFO.height, INFO.width), bool); raw[120, 160] = True   # cell [4.0,4.025)x[3.0,3.025)
    cs = build_cspace(raw, INFO, 0.30)
    ck = CollisionChecker(cs, INFO)
    rng = np.random.default_rng(0)
    for _ in range(5000):
        a = rng.uniform(0, 2 * math.pi); r = rng.uniform(0, 0.30)
        x, y = 4.0125 + r * math.cos(a), 3.0125 + r * math.sin(a)   # from cell centre
        assert not ck.point_free(x, y)
    assert ck.point_free(4.0125 + 0.40, 3.0125)


def test_out_of_map_is_not_free():
    ck = CollisionChecker(np.zeros((INFO.height, INFO.width), bool), INFO)
    assert not ck.point_free(-0.01, 3) and not ck.point_free(8.0, 3) and not ck.point_free(math.nan, 3)
    assert not ck.edge_free((1, 3), (9, 3))


def test_edge_check_whole_length():
    """Endpoints free, a thin wall in the middle: the edge must be rejected."""
    raw = np.zeros((INFO.height, INFO.width), bool); raw[:, 160] = True
    ck = CollisionChecker(raw, INFO)
    assert ck.point_free(1, 3) and ck.point_free(7, 3)
    assert not ck.edge_free((1, 3), (7, 3))
    assert not ck.edge_free((3.99, 1.0), (4.04, 5.0))   # steep crossing


def test_traversal_never_misses_cells():
    ck = CollisionChecker(np.zeros((INFO.height, INFO.width), bool), INFO)
    rng = np.random.default_rng(1)
    for _ in range(500):
        p, q = rng.uniform([0, 0], [7.99, 5.99], (2, 2))
        cells = set(ck.segment_cells(p, q))
        for t in np.linspace(0, 1, 2000):
            assert ck.cell(*(p + t * (q - p))) in cells


def test_astar_optimal_small_graph():
    nodes = np.array([[0, 0], [1, 0], [1, 1], [2, 0]], float)
    adj = [[(1, 1.0), (2, math.sqrt(2))], [(0, 1.0), (3, 1.0)],
           [(0, math.sqrt(2)), (3, math.sqrt(2))], [(1, 1.0), (2, math.sqrt(2))]]
    ids, cost = astar(nodes, adj, 0, 3)
    assert ids == [0, 1, 3] and cost == pytest.approx(2.0)


@pytest.mark.parametrize('layout', ['wide', 'mixed'])
@pytest.mark.parametrize('seed', [0, 1, 2])
def test_solvable_layouts(layout, seed):
    cs, sc = cspace(layout)
    res = PRMPlanner(cs, INFO, PRMParams(seed=seed)).plan(sc.START, sc.GOAL)
    assert res.success
    ck = CollisionChecker(cs, INFO)
    assert res.path[0] == sc.START and res.path[-1] == sc.GOAL
    for a, b in zip(res.path, res.path[1:]):
        assert ck.edge_free(a, b)
    for a, b in zip(res.raw_path, res.raw_path[1:]):
        assert ck.edge_free(a, b)
    for x, y in res.path:                                  # helper's target bounds
        assert 0.25 <= x <= 7.75 and 0.25 <= y <= 5.75


def test_mixed_uses_the_only_open_gaps():
    cs, sc = cspace('mixed')
    res = PRMPlanner(cs, INFO, PRMParams(seed=0)).plan(sc.START, sc.GOAL)
    y_at = lambda X: np.interp(X, *zip(*[(x, y) for x, y in res.path]))
    assert 3.55 < y_at(3.0) < 3.72 and 2.30 < y_at(5.0) < 2.45


def test_blocked_reports_no_path_within_budget():
    cs, sc = cspace('blocked')
    p = PRMParams(seed=0)
    res = PRMPlanner(cs, INFO, p).plan(sc.START, sc.GOAL)
    assert not res.success and res.path == []
    assert res.rounds == p.max_retries + 1
    assert not grid_connected(cs, INFO, sc.START, sc.GOAL)


def test_reproducible_seed():
    cs, sc = cspace('mixed')
    a = PRMPlanner(cs, INFO, PRMParams(seed=1)).plan(sc.START, sc.GOAL)
    b = PRMPlanner(cs, INFO, PRMParams(seed=1)).plan(sc.START, sc.GOAL)
    assert a.path == b.path and a.edges == b.edges


def test_start_in_collision_is_reported():
    cs, sc = cspace('wide')
    res = PRMPlanner(cs, INFO, PRMParams()).plan((3.0, 2.15), sc.GOAL)
    assert not res.success and 'collision' in res.reason
