#!/usr/bin/env python3
"""Draw the report figures: raw map vs configuration space, and the seed-0 roadmap and path, per layout.

Rebuilds each layout's raw map with the simulation's own raw_map() (the map /map publishes) and runs the
planner functions from hw02_planner with the same settings and seeds as the node, so the roadmaps match
the live runs. No simulation needed. From the repository root, with ROS, the HW2 environment and
my_solution/install sourced:
    python3 assignments/hw02/my_solution/make_figures.py
"""
import math
import random
import struct
from pathlib import Path
from types import SimpleNamespace

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import ListedColormap

from hw02_planner.solution import (NEIGHBOR_RADIUS, PRM_SAMPLE_ATTEMPTS, a_star, build_cspace, prm_preprocess,
                                   to_cell, to_pose)
from hw02_sim.scenario import GOAL, LAYOUTS, START, raw_map

OUT = Path(__file__).resolve().parent / 'figures'
RES32 = struct.unpack('f', struct.pack('f', 0.025))[0] # the resolution as the float32 /map carries it
COLORS = ListedColormap(['white', '#b9d7f0', 'black']) # free, blocked by inflation only, raw obstacle


def message_like(grid):
    height, width = grid.shape
    info = SimpleNamespace(width=width, height=height, resolution=RES32,
                           origin=SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0)))
    return SimpleNamespace(info=info, data=grid.ravel().tolist())

def pose(xy):
    return SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=xy[0], y=xy[1])))

def plan(layout, seed):
    grid = message_like(raw_map(layout))
    cspace = build_cspace(grid)
    start, goal = to_cell(pose(START), grid.info), to_cell(pose(GOAL), grid.info)
    samples, edges = prm_preprocess(cspace, PRM_SAMPLE_ATTEMPTS, grid.info.width, NEIGHBOR_RADIUS / RES32,
                                    start, goal, random.Random(seed))
    return grid, cspace, samples, edges, a_star(samples, edges, 0, 1)

def layers(grid, cspace):
    raw = np.array(grid.data).reshape(grid.info.height, grid.info.width) != 0
    inflated = np.array(cspace).reshape(raw.shape) != 0
    return np.where(raw, 2, np.where(inflated, 1, 0))

def center(cell, info):
    p = to_pose(cell, info).pose.position
    return p.x, p.y

def draw_map(ax, image, title):
    ax.imshow(image, origin='lower', cmap=COLORS, vmin=0, vmax=2, extent=(0, 8, 0, 6), interpolation='nearest')
    for (x, y), label in [(START, 'start'), (GOAL, 'goal')]:
        ax.plot(x, y, 'o', color='#d62728', ms=7, zorder=5)
        ax.annotate(label, (x, y), xytext=(6, 6), textcoords='offset points', fontsize=9, zorder=5)
    ax.set_title(title, fontsize=10)
    ax.set_xlabel('map X (m)')
    ax.set_ylabel('map Y (m)')
    ax.set_xlim(0, 8)
    ax.set_ylim(0, 6)

def figure(layout):
    grid, cspace, samples, edges, path = plan(layout, 0)
    image = layers(grid, cspace)
    fig, (left, right) = plt.subplots(1, 2, figsize=(12, 4.6), constrained_layout=True)
    draw_map(left, np.where(image == 2, 2, 0), f'{layout}: raw /map (physical, uninflated)')
    draw_map(right, image, f'{layout}: configuration space, seed-0 roadmap and path' if path is not None
             else f'{layout}: configuration space and seed-0 roadmap: no path, nothing executed')
    points = np.array([center(cell, grid.info) for cell in samples])
    for i, j in zip(*np.nonzero(np.triu(edges))):
        right.plot(points[[i, j], 0], points[[i, j], 1], color='#1f4e9c', lw=0.25, alpha=0.25, zorder=2)
    right.plot(points[:, 0], points[:, 1], '.', color='#1f4e9c', ms=3, zorder=3)
    if path is not None:
        right.plot(points[path, 0], points[path, 1], '-', color='#d62728', lw=2.5, zorder=4)
    OUT.mkdir(exist_ok=True)
    fig.savefig(OUT / f'{layout}.png', dpi=130, bbox_inches='tight', pad_inches=0.15)
    plt.close(fig)

def gaps(layout):
    """Surface-to-surface gaps between neighbouring pillars in each column, and whether cspace keeps them open."""
    grid, cspace, *_ = plan(layout, 0)
    width = grid.info.width
    rows = []
    for x in sorted({x for x, _ in LAYOUTS[layout]}):
        ys = sorted(y for px, y in LAYOUTS[layout] if px == x)
        column = to_cell(pose((x, 0.0)), grid.info)[0]
        for low, high in zip(ys, ys[1:]):
            gap = high - low - 0.8
            cells = [to_cell(pose((x, y)), grid.info)[1] for y in (low + 0.4, high - 0.4)]
            free = sum(cspace[y*width + column] == 0 for y in range(cells[0], cells[1] + 1))
            rows.append((x, low, high, gap, free * RES32))
    return rows


if __name__ == '__main__':
    for layout in LAYOUTS:
        figure(layout)
        for seed in (0, 1, 2):
            _, _, samples, edges, path = plan(layout, seed)
            length = 'no path' if path is None else f'{sum(edges[a][b] for a, b in zip(path, path[1:])) * RES32:.2f} m'
            print(f'{layout} seed {seed}: {len(samples)} nodes, {np.count_nonzero(edges)//2} edges, path {length}')
        for x, low, high, gap, free in gaps(layout):
            print(f'  column x={x}: pillars y={low:.2f}/{high:.2f}, gap {gap:.2f} m, free in cspace {free:.3f} m')
    print(f'figures written to {OUT}')
