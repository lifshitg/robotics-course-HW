"""Planning pipeline: PRM -> connect start/goal -> A* -> optional shortcut, with a bounded retry policy.

Pure Python (no ROS), shared by the ROS node and the tests.
Retry policy: try 1 uses `n_samples` Halton samples, each retry doubles them, at most `max_tries` tries.
If no try finds a path the status is `no_path_found` and no route is returned (never a partial one).
"""
import math
import time
from dataclasses import dataclass, field

from hw02_planner.prm.roadmap import build_prm, connect_point, try_connect
from hw02_planner.search.astar import astar


@dataclass
class PlanResult:
    status: str                  # 'path_found' | 'no_path_found' | 'failed'
    message: str
    route: list                  # [(x, y), ...] start -> goal that will be executed, or None
    astar_route: list            # raw A* route over the roadmap (before shortcutting), or None
    length: float                # length of `route` in metres (inf if none)
    astar_length: float          # length of `astar_route` in metres (inf if none)
    roadmap: object              # Roadmap of the LAST try (start and goal added); published as markers
    tries: int                   # roadmaps built
    n_samples: int               # Halton samples in the last try
    planning_time: float         # seconds, all tries together
    attempts: list = field(default_factory=list)    # one summary dict per try

    @property
    def found(self):
        return self.status == 'path_found'


def route_length(points):
    """Sum of the straight-line lengths between consecutive points."""
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def shortcut_route(cspace, points):
    """From each waypoint jump to the farthest later waypoint that is directly visible."""
    if len(points) <= 2:
        return list(points)
    shortened = [points[0]]
    current = 0
    while current < len(points) - 1:
        target = len(points) - 1
        while target > current + 1 and not cspace.edge_free(points[current], points[target]):
            target -= 1
        shortened.append(points[target])
        current = target
    return shortened


def plan_route(cspace, start, goal, seed, n_samples=1000, k=10, max_edge_length=2.0,
               max_tries=3, shorten=True, direct_edge=False):
    """Plan a collision-free route from `start` to `goal` (metres, map frame) and return a PlanResult.

    n_samples: Halton samples in try 1 (doubled on every retry); k: neighbours per node;
    max_edge_length: longest edge tried; shorten: apply `shortcut_route`;
    direct_edge: also try the straight start->goal edge (off, so the route comes from the roadmap).
    """
    t0 = time.perf_counter()
    start, goal = (float(start[0]), float(start[1])), (float(goal[0]), float(goal[1]))

    def result(status, message, **fields):
        values = dict(route=None, astar_route=None, length=math.inf, astar_length=math.inf,
                      roadmap=None, tries=0, n_samples=0, attempts=[])
        values.update(fields)
        return PlanResult(status=status, message=message, planning_time=time.perf_counter() - t0, **values)

    # An endpoint inside inflated space can never be planned from or to: report it, do not search.
    for name, point in (('start', start), ('goal', goal)):
        if not cspace.points_free(point)[0]:
            return result('failed', f'{name} {point} is not in free configuration space')

    attempts = []
    roadmap = None
    samples = n_samples
    for attempt in range(1, max_tries + 1):
        t_try = time.perf_counter()
        samples = n_samples * 2 ** (attempt - 1)
        roadmap = build_prm(cspace, samples, k, seed, max_edge_length)
        start_node = connect_point(roadmap, cspace, start, k, max_edge_length)
        goal_node = connect_point(roadmap, cspace, goal, k, max_edge_length)
        if direct_edge:
            try_connect(roadmap, cspace, start_node, goal_node)
        search = astar(roadmap.nodes, roadmap.adjacency, start_node, goal_node)
        attempts.append(dict(try_number=attempt, n_samples=samples, nodes=len(roadmap.nodes),
                             edges=len(roadmap.edges), found=search is not None,
                             seconds=time.perf_counter() - t_try))
        if search is not None:
            node_path, astar_length, _expanded = search
            astar_route = [(float(roadmap.nodes[i][0]), float(roadmap.nodes[i][1])) for i in node_path]
            route = shortcut_route(cspace, astar_route) if shorten else astar_route
            return result('path_found', f'path found on try {attempt} with {samples} samples',
                          route=route, astar_route=astar_route, length=route_length(route),
                          astar_length=astar_length, roadmap=roadmap, tries=attempt,
                          n_samples=samples, attempts=attempts)

    return result('no_path_found', f'no roadmap path after {max_tries} tries (last one with {samples} samples)',
                  roadmap=roadmap, tries=max_tries, n_samples=samples, attempts=attempts)