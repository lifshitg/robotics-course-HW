"""The whole planning pipeline, with no ROS in it (so it is easy to test).

    raw map -> configuration space -> PRM -> A*  (retry with more samples)
            -> shortcut (fewer, longer straight legs for the robot to drive)

Retry policy: try each sample count in SAMPLE_SCHEDULE in turn, each time with a
fresh roadmap from a random generator seeded with (seed, attempt number). Stop at
the first attempt that finds a path. If every attempt fails we report "no path".
The budget is finite, so a failure only means "not found with these samples",
not "impossible".
"""
import time
from dataclasses import dataclass, field

import numpy as np

from .astar import astar, path_length
from .cspace import build_configuration_space
from .prm import GOAL, START, build_roadmap, edge_is_free

SAMPLE_SCHEDULE = (1000, 2000, 5000)
NEIGHBOURS_PER_NODE = 12
MAX_EDGE_LENGTH = 1.5   # metres


@dataclass
class Attempt:
    samples_drawn: int
    nodes: int
    edges: int
    seconds: float
    found_path: bool


@dataclass
class PlanResult:
    cspace: object
    roadmap: object = None              # roadmap of the last attempt
    waypoints: list = None              # A* path on the roadmap: [(x, y), ...] start ... goal
    route: list = None                  # what the robot drives (shortcut of `waypoints`)
    attempts: list = field(default_factory=list)
    problem: str = ''                   # explanation when there is no path

    @property
    def found(self):
        return self.waypoints is not None

    @property
    def length(self):
        return path_length(self.waypoints) if self.found else float('nan')

    @property
    def route_length(self):
        return path_length(self.route) if self.found else float('nan')

    @property
    def total_seconds(self):
        return sum(a.seconds for a in self.attempts)


def shortcut_path(cspace, points):
    """Remove waypoints the robot can drive straight past.

    From the current point, jump to the FARTHEST later point that can be reached
    by a straight line passing the same full-length edge check as the roadmap.
    Neighbouring points are roadmap edges and always pass, so this always reaches
    the goal, and every leg of the result is collision-free.
    """
    route = [points[0]]
    current = 0
    while current < len(points) - 1:
        farthest = current + 1
        for later in range(len(points) - 1, current + 1, -1):
            if edge_is_free(cspace, points[current], points[later]):
                farthest = later
                break
        route.append(points[farthest])
        current = farthest
    return route


def plan(raw_map, start, goal, seed=0, sample_schedule=SAMPLE_SCHEDULE,
         neighbours_per_node=NEIGHBOURS_PER_NODE, max_edge_length=MAX_EDGE_LENGTH,
         shortcut=True):
    cspace = build_configuration_space(raw_map)
    result = PlanResult(cspace=cspace)

    for label, point in (('start', start), ('goal', goal)):
        if not cspace.is_free(point[0], point[1]):
            result.problem = f'{label} {tuple(point)} is inside a configuration-space obstacle'
            return result

    for attempt_number, sample_count in enumerate(sample_schedule):
        began = time.perf_counter()
        rng = np.random.default_rng([seed, attempt_number])   # reproducible per seed and attempt
        roadmap = build_roadmap(cspace, start, goal, sample_count, rng,
                                neighbours_per_node, max_edge_length)
        node_path = astar(roadmap, START, GOAL)
        result.roadmap = roadmap
        result.attempts.append(Attempt(samples_drawn=sample_count,
                                       nodes=len(roadmap.nodes),
                                       edges=len(roadmap.edges()),
                                       seconds=time.perf_counter() - began,
                                       found_path=node_path is not None))
        if node_path is not None:
            result.waypoints = [tuple(map(float, roadmap.nodes[n])) for n in node_path]
            result.route = (shortcut_path(cspace, result.waypoints) if shortcut
                            else list(result.waypoints))
            return result

    result.problem = (f'no roadmap path after {len(sample_schedule)} attempts '
                      f'({", ".join(map(str, sample_schedule))} samples)')
    return result
