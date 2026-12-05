"""Tests of grid conversion, inflation, full-edge checking, roadmap construction and A*.

Run from the repository root, with ROS, the HW2 environment and this package sourced:
    python3 -m pytest -q assignments/hw02/my_solution/hw02_planner/test
"""
import math
import random
from types import SimpleNamespace

import numpy as np
from geometry_msgs.msg import PoseStamped
from scipy.sparse.csgraph import dijkstra

from hw02_planner.solution import a_star, build_cspace, collision_free, prm_preprocess, to_cell, to_pose

RES32 = 0.02500000037252903 # 0.025 as the float32 the map message carries
RADIUS = 12 # 0.30 m planning radius in cells


def make_info(width, height, ox=0.0, oy=0.0):
    return SimpleNamespace(width=width, height=height, resolution=RES32,
                           origin=SimpleNamespace(position=SimpleNamespace(x=ox, y=oy)))

def make_grid(width, height, occupied=(), unknown=()):
    data = [0] * (width * height)
    for x, y in occupied:
        data[y*width + x] = 100
    for x, y in unknown:
        data[y*width + x] = -1
    return SimpleNamespace(info=make_info(width, height), data=data)

def pose(x, y):
    p = PoseStamped()
    p.pose.position.x, p.pose.position.y = x, y
    return p

def blocked(cspace, width, x, y):
    return cspace[y*width + x] == 100


# ---------- grid conversion ----------

def test_start_and_goal_cells():
    info = make_info(320, 240)
    assert to_cell(pose(1.0, 3.0), info) == [40, 120] # 1.0 / 0.02500000037 = 39.9999994: needs the resolution rounding
    assert to_cell(pose(7.0, 3.0), info) == [280, 120]

def test_to_pose_is_the_cell_center():
    p = to_pose([40, 120], make_info(320, 240)).pose.position
    assert math.isclose(p.x, 1.0125) and math.isclose(p.y, 3.0125)

def test_cell_pose_round_trip_on_every_cell():
    info = make_info(320, 240)
    assert all(to_cell(to_pose([x, y], info), info) == [x, y] for x in range(320) for y in range(240))

def test_origin_is_used():
    info = make_info(100, 80, ox=-2.0, oy=1.5)
    assert to_cell(pose(-2.0 + 0.01, 1.5 + 0.03), info) == [0, 1]
    p = to_pose([0, 1], info).pose.position
    assert math.isclose(p.x, -2.0 + 0.0125) and math.isclose(p.y, 1.5 + 0.0375)


# ---------- inflation ----------

def brute_force_cspace(grid):
    """Cell (x, y) is blocked if the robot's center anywhere in it can come within RADIUS cells of any
    obstacle, unknown or off-map cell. Searches a window wider than the footprint on purpose."""
    width, height = grid.info.width, grid.info.height
    result = []
    for y in range(height):
        for x in range(width):
            hit = False
            for dy in range(-RADIUS - 3, RADIUS + 4):
                for dx in range(-RADIUS - 3, RADIUS + 4):
                    if max(abs(dx) - 1, 0)**2 + max(abs(dy) - 1, 0)**2 > RADIUS**2:
                        continue
                    X, Y = x + dx, y + dy
                    if not (0 <= X < width and 0 <= Y < height) or grid.data[Y*width + X] != 0:
                        hit = True
                        break
                if hit:
                    break
            result.append(100 if hit else 0)
    return result

def test_single_obstacle_is_inflated_by_the_footprint():
    width = height = 61
    cspace = build_cspace(make_grid(width, height, occupied=[(30, 30)]))
    assert blocked(cspace, width, 30 + 13, 30) and not blocked(cspace, width, 30 + 14, 30) # reach is radius + 1 = 13
    assert blocked(cspace, width, 30, 30 - 13) and not blocked(cspace, width, 30, 30 - 14)
    assert blocked(cspace, width, 30 + 9, 30 + 9) # (9-1)^2 + (9-1)^2 = 128 <= 144
    assert not blocked(cspace, width, 30 + 10, 30 + 10) # 9^2 + 9^2 = 162 > 144
    inflated = sum(blocked(cspace, width, x, y) for y in range(17, 44) for x in range(17, 44)) # clear of the edge band
    assert inflated == 545

def test_unknown_cells_are_obstacles():
    occupied = build_cspace(make_grid(61, 61, occupied=[(30, 30)]))
    unknown = build_cspace(make_grid(61, 61, unknown=[(30, 30)]))
    assert occupied == unknown

def test_edge_band_keeps_the_footprint_inside_the_map():
    width = height = 61
    cspace = build_cspace(make_grid(width, height))
    assert blocked(cspace, width, 12, 30) and not blocked(cspace, width, 13, 30)
    assert not blocked(cspace, width, 47, 30) and blocked(cspace, width, 48, 30)
    assert blocked(cspace, width, 30, 12) and not blocked(cspace, width, 30, 13)

def test_inflation_matches_brute_force_on_a_random_map():
    r = random.Random(2)
    width, height = 70, 50
    grid = make_grid(width, height)
    grid.data = [r.choice([0] * 2500 + [100, -1]) for _ in range(width * height)]
    assert build_cspace(grid) == brute_force_cspace(grid)


# ---------- full-edge checking ----------

def crossed_cells(a, b, steps=4000):
    """Cells the segment between the centers of a and b passes through, by dense sampling."""
    ax, ay, bx, by = a[0] + 0.5, a[1] + 0.5, b[0] + 0.5, b[1] + 0.5
    cells = {tuple(a), tuple(b)}
    for k in range(steps):
        t = (k + 0.5) / steps
        cells.add((math.floor(ax + t*(bx - ax)), math.floor(ay + t*(by - ay))))
    return cells

def test_edge_through_an_obstacle_is_rejected_even_with_free_endpoints():
    width = height = 11
    cspace = [0] * (width * height)
    cspace[5*width + 5] = 100
    assert not collision_free([2, 5], [9, 5], cspace, width, height)
    assert collision_free([2, 6], [9, 6], cspace, width, height)
    assert not collision_free([2, 2], [8, 8], cspace, width, height) # diagonal through (5, 5)

def test_segment_through_a_grid_corner_does_not_touch_the_side_cells():
    width = height = 5
    cspace = [0] * (width * height)
    cspace[0*width + 1] = cspace[1*width + 0] = 100 # (1, 0) and (0, 1)
    assert collision_free([0, 0], [1, 1], cspace, width, height)

def test_leaving_the_map_is_a_collision():
    cspace = [0] * 100
    assert not collision_free([3, 3], [10, 3], cspace, 10, 10)
    assert not collision_free([3, 3], [3, -1], cspace, 10, 10)
    assert collision_free([3, 3], [3, 3], cspace, 10, 10)

def test_edge_checking_matches_brute_force_on_random_edges():
    r = random.Random(1)
    width, height = 30, 20
    for _ in range(100):
        cspace = [100 if r.random() < 0.06 else 0 for _ in range(width * height)]
        for _ in range(40):
            a = [r.randrange(width), r.randrange(height)]
            b = [r.randrange(width), r.randrange(height)]
            expected = all(cspace[y*width + x] == 0 for x, y in crossed_cells(a, b))
            assert collision_free(a, b, cspace, width, height) == expected
            assert collision_free(b, a, cspace, width, height) == expected


# ---------- roadmap ----------

def test_roadmap_is_reproducible_and_valid():
    grid = make_grid(160, 120, occupied=[(x, y) for x in range(70, 90) for y in range(0, 80)])
    cspace = build_cspace(grid)
    start, goal = [20, 60], [140, 60]
    radius = 1.0 / 0.025
    samples, edges = prm_preprocess(cspace, 300, 160, radius, start, goal, random.Random(0))
    again, again_edges = prm_preprocess(cspace, 300, 160, radius, start, goal, random.Random(0))
    other, _ = prm_preprocess(cspace, 300, 160, radius, start, goal, random.Random(1))
    assert samples == again and np.array_equal(edges, again_edges)
    assert samples != other
    assert samples[0] == start and samples[1] == goal
    assert all(cspace[y*160 + x] == 0 for x, y in samples)
    assert np.array_equal(edges, edges.T)
    for i, j in zip(*np.nonzero(edges)):
        assert math.isclose(edges[i][j], math.dist(samples[i], samples[j]))
        assert edges[i][j] < radius
        assert collision_free(samples[i], samples[j], cspace, 160, 120)


# ---------- A* ----------

def random_roadmap(r, n, radius):
    samples = [[r.randrange(200), r.randrange(200)] for _ in range(n)]
    edges = np.zeros((n, n))
    for i in range(n):
        for j in range(i + 1, n):
            d = math.dist(samples[i], samples[j])
            if 0 < d < radius:
                edges[i][j] = edges[j][i] = d
    return samples, edges

def test_a_star_finds_the_shortest_path():
    r = random.Random(3)
    for n, radius in [(60, 45), (60, 25), (120, 30)]: # the sparser ones have disconnected parts
        samples, edges = random_roadmap(r, n, radius)
        shortest = dijkstra(edges, directed=False)
        for start in range(0, n, 7):
            for goal in range(n):
                path = a_star(samples, edges, start, goal)
                if math.isinf(shortest[start][goal]):
                    assert path is None
                    continue
                assert path[0] == start and path[-1] == goal
                assert all(edges[a][b] > 0 for a, b in zip(path, path[1:]))
                cost = sum(edges[a][b] for a, b in zip(path, path[1:]))
                assert math.isclose(cost, shortest[start][goal])

def test_a_star_takes_the_cheaper_detour():
    # 0 and 1 are not connected directly; the route over node 2 is shorter than over node 3
    samples = [[0, 0], [4, 0], [2, 1], [2, -3]]
    edges = np.zeros((4, 4))
    for a, b in [(0, 2), (2, 1), (0, 3), (3, 1)]:
        edges[a][b] = edges[b][a] = math.dist(samples[a], samples[b])
    assert a_star(samples, edges, 0, 1) == [0, 2, 1]

def test_a_star_start_is_goal():
    assert a_star([[0, 0], [1, 0]], np.zeros((2, 2)), 0, 0) == [0]
