"""PRM planning: roadmap, start and goal, A*, and a larger roadmap if no route was found."""

from __future__ import annotations

import time
from dataclasses import dataclass, field

from hw02_planner.roadmap import Roadmap
from hw02_planner.search import astar, path_length

SEED_STRIDE = 1000      # attempt i uses seed + SEED_STRIDE * i

FOUND = 'found'
START_NOT_FREE = 'start_not_free'
GOAL_NOT_FREE = 'goal_not_free'
NOT_CONNECTED = 'not_connected'


@dataclass
class PlanResult:
    path: list[tuple[float, float]] | None    # exact start ... exact goal, or None
    reason: str                               # one of the four constants above
    roadmap: Roadmap | None = None            # the last roadmap built
    attempts: list[dict] = field(default_factory=list)   # one dict per roadmap built
    seconds: float = 0.0                      # wall-clock time of all attempts

    @property
    def found(self) -> bool:
        return self.path is not None

    @property
    def retries(self) -> int:
        return max(len(self.attempts) - 1, 0)

    @property
    def length(self) -> float | None:
        return None if self.path is None else path_length(self.path)


def plan(cspace, start, goal, *, num_samples: int, num_neighbors: int, seed: int,
         max_retries: int, sample_growth: float) -> PlanResult:
    """Plan a route from `start` to `goal` (map metres) with PRM + A*, retrying on failure."""
    if not cspace.is_free(*start):
        return PlanResult(path=None, reason=START_NOT_FREE)
    if not cspace.is_free(*goal):
        return PlanResult(path=None, reason=GOAL_NOT_FREE)

    result = PlanResult(path=None, reason=NOT_CONNECTED)
    began = time.perf_counter()
    for attempt in range(max_retries + 1):
        samples = round(num_samples * sample_growth ** attempt)
        attempt_seed = seed + SEED_STRIDE * attempt
        roadmap = Roadmap(cspace, num_samples=samples, num_neighbors=num_neighbors,
                          seed=attempt_seed)
        start_id, goal_id = roadmap.add_node(start), roadmap.add_node(goal)
        ids = astar(roadmap, start_id, goal_id)

        result.roadmap = roadmap
        result.attempts.append(dict(
            attempt=attempt, seed=attempt_seed, samples=samples,
            nodes=roadmap.num_nodes, edges=roadmap.num_edges, found=ids is not None))
        if ids is not None:
            result.path = [roadmap.point(i) for i in ids]
            result.reason = FOUND
            break

    result.seconds = time.perf_counter() - began
    return result
