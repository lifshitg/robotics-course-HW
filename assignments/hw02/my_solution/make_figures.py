#!/usr/bin/env python3
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent / 'hw02_plan'))

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from hw02_sim.scenario import raw_map, START, GOAL, RESOLUTION

from hw02_plan import astar
from hw02_plan.cspace import CSpace, PLAN_RADIUS
from hw02_plan.prm import Roadmap

LAYOUTS = ['wide', 'mixed', 'blocked']
SEEDS = [0, 1, 2]
NUM_SAMPLES = 3000
K_NEIGHBORS = 15
MAX_RETRIES = 2


def plan(cspace, seed):
    samples = NUM_SAMPLES
    started = time.perf_counter()
    for attempt in range(MAX_RETRIES + 1):
        rng = np.random.default_rng(seed + attempt)
        roadmap = Roadmap(cspace, samples, K_NEIGHBORS, rng)
        start_index = roadmap.add_node(START)
        goal_index = roadmap.add_node(GOAL)
        order = astar.search(roadmap.nodes, roadmap.edges, start_index, goal_index)
        if order is not None:
            break
        samples *= 2
    elapsed = time.perf_counter() - started
    route = astar.shortcut([roadmap.nodes[i] for i in order], cspace) if order else None
    return roadmap, route, elapsed


def draw(ax, grid, title):
    h, w = grid.shape
    ax.imshow(grid, origin='lower', cmap='gray_r', vmin=0, vmax=100,
              extent=(0, w * RESOLUTION, 0, h * RESOLUTION))
    ax.set_title(title)
    ax.set_xlabel('map X (m)')
    ax.set_ylabel('map Y (m)')
    ax.set_aspect('equal')


def main():
    out = Path(__file__).resolve().parent / 'figures'
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    for layout in LAYOUTS:
        grid = raw_map(layout)
        cspace = CSpace(grid, RESOLUTION, (0.0, 0.0))
        cgrid = np.where(cspace.occupied, 100, 0)
        for seed in SEEDS:
            roadmap, route, elapsed = plan(cspace, seed)
            found = route is not None
            rows.append((layout, seed, roadmap.samples, roadmap.edge_count(), elapsed,
                         len(route) if found else 0, astar.length(route) if found else 0.0, found))
            if seed == SEEDS[0]:
                fig, (left, right) = plt.subplots(1, 2, figsize=(13, 5))
                draw(left, grid, f'{layout}: physical map')
                draw(right, cgrid, f'{layout}: configuration space (radius {PLAN_RADIUS:.2f} m)')
                pts = np.array(roadmap.nodes)
                right.plot(pts[:, 0], pts[:, 1], '.', color='#1f77b4', markersize=2, alpha=0.5)
                for i, j in roadmap.edge_list:
                    right.plot([roadmap.nodes[i][0], roadmap.nodes[j][0]],
                               [roadmap.nodes[i][1], roadmap.nodes[j][1]],
                               '-', color='#999999', linewidth=0.3, alpha=0.4)
                if found:
                    rt = np.array(route)
                    right.plot(rt[:, 0], rt[:, 1], '-', color='#d62728', linewidth=2.5)
                right.plot(*START, 'o', color='#2ca02c', markersize=10, label='start')
                right.plot(*GOAL, '*', color='#ff7f0e', markersize=16, label='goal')
                right.legend(loc='upper right')
                fig.tight_layout()
                fig.savefig(out / f'hw02_{layout}.png', dpi=150)
                plt.close(fig)
    print(f'{"layout":8} {"seed":4} {"nodes":6} {"edges":6} {"time_s":7} {"wpts":5} {"length_m":9} outcome')
    for layout, seed, nodes, edges, elapsed, wpts, length, found in rows:
        print(f'{layout:8} {seed:<4} {nodes:<6} {edges:<6} {elapsed:<7.2f} {wpts:<5} '
              f'{length:<9.2f} {"path" if found else "no_path"}')
    print(f'figures saved to {out}')


if __name__ == '__main__':
    main()
