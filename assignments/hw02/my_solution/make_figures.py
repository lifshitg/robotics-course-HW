"""Render the report figures: physical map, configuration space, PRM, A* and driven routes.

Run from the repository root after sourcing the course and solution overlays:

    python3 assignments/hw02/my_solution/make_figures.py --layouts wide mixed blocked

The raw maps come from the course map generator that the map server publishes, with the
resolution converted to float32 as it arrives in nav_msgs/MapMetaData. Planning repeats the
node: up to three roadmaps with consecutive seeds and a doubling sample budget.
"""

import argparse
from math import dist
from pathlib import Path

from hw02_planner.astar import find_path, shortcut_route
from hw02_planner.cspace import build_cspace
from hw02_planner.planner_node import MAX_PLANNING_ATTEMPTS, SAMPLE_COUNT
from hw02_planner.prm import build_roadmap
from hw02_sim import scenario
from matplotlib.collections import LineCollection
from matplotlib.colors import ListedColormap
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
import numpy as np

FREE, CLEARANCE, OBSTACLE = '#f7f6f2', '#bacbd9', '#30414e'
SAMPLE, ROUTE, START, GOAL = '#1f5c99', '#cf500d', '#097b66', '#714286'
TITLE, SUBTITLE, FRAME = '#22313b', '#5b6b78', '#5b6b78'


def plan(layout, seed):
    """Repeat the node's planning for one layout and return the grids, roadmap and route."""
    raw = scenario.raw_map(layout)
    height, width = raw.shape
    resolution = float(np.float32(scenario.RESOLUTION))
    blocked = build_cspace(raw.ravel(), width=width, height=height, resolution=resolution)
    for attempt in range(1, MAX_PLANNING_ATTEMPTS + 1):
        samples = SAMPLE_COUNT * 2 ** (attempt - 1)
        roadmap = build_roadmap(blocked, scenario.START, scenario.GOAL, origin=(0.0, 0.0),
                                resolution=resolution, sample_count=samples,
                                seed=seed + attempt - 1)
        route = find_path(roadmap)
        if route is not None:
            break
    extent = (0.0, width * resolution, 0.0, height * resolution)
    return raw != 0, blocked, roadmap, route, attempt, samples, extent, resolution


def draw(layout, seed, path):
    """Plan one layout, save its two-panel figure and return a summary line."""
    occupied, blocked, roadmap, route, attempt, samples, extent, resolution = plan(layout, seed)
    edges = [(roadmap.points[a], roadmap.points[b])
             for a, neighbors in enumerate(roadmap.adjacency) for b in neighbors if a < b]
    final_seed = seed + attempt - 1
    seeds = f'seed {seed}' if attempt == 1 else f'initial seed {seed}, final seed {final_seed}'
    counts = f'{len(roadmap.points):,} nodes  |  {len(edges):,} accepted edges'
    driven, length, driven_length = [], 'none', 'none'
    if route is None:
        stats = f'{seeds} with {samples:,} samples  |  {counts}  |  no route in the final roadmap'
    else:
        points = [roadmap.points[node] for node in route]
        driven = shortcut_route(blocked, points, origin=(0.0, 0.0), resolution=resolution)
        length = f'{sum(roadmap.adjacency[a][b] for a, b in zip(route, route[1:])):.3f}'
        driven_length = f'{sum(dist(a, b) for a, b in zip(driven, driven[1:])):.3f}'
        legs = len(driven) - 1
        stats = (f'{seeds}  |  {counts}  |  A* route {length} m, driven {driven_length} m '
                 f'in {legs} leg{"" if legs == 1 else "s"}')

    figure = Figure(figsize=(13.6, 6.4), dpi=165)
    figure.text(0.055, 0.975, f'HW2 navigation / {layout.capitalize()} layout', color=TITLE,
                fontsize=20, fontweight='bold', va='top')
    figure.text(0.055, 0.91, stats, color=SUBTITLE, fontsize=11.5, va='top')
    panels = (
        (0.0655, 'Physical occupancy grid', occupied.astype(int), [FREE, OBSTACLE]),
        (0.565, 'Configuration space and PRM', blocked.astype(int) + occupied,
         [FREE, CLEARANCE, OBSTACLE]),
    )
    for index, (left, title, grid, colours) in enumerate(panels):
        axes = figure.add_axes((left, 0.181, 0.41, 0.653))
        axes.imshow(grid, origin='lower', extent=extent, cmap=ListedColormap(colours),
                    vmin=0, vmax=len(colours) - 1, interpolation='nearest')
        if index == 1:
            axes.add_collection(LineCollection(edges, colors=SAMPLE, linewidths=0.35,
                                               alpha=0.18, zorder=2))
            xs, ys = zip(*roadmap.points[2:])
            axes.scatter(xs, ys, s=2.5, color=SAMPLE, linewidths=0, zorder=3)
            if route is not None:
                x, y = zip(*(roadmap.points[node] for node in route))
                axes.plot(x, y, color=ROUTE, linewidth=1.3, linestyle='--', zorder=4)
                x, y = zip(*driven)
                axes.plot(x, y, color=ROUTE, linewidth=2.8, solid_capstyle='round', zorder=4)
        axes.plot(*scenario.START, 'o', color=START, markersize=9, markeredgecolor='white',
                  zorder=5)
        axes.plot(*scenario.GOAL, '*', color=GOAL, markersize=13, markeredgecolor='white',
                  markeredgewidth=0.6, zorder=5)
        axes.set_xlim(extent[:2])
        axes.set_ylim(extent[2:])
        axes.set_title(title, loc='left', fontsize=14, fontweight='bold', pad=10)
        axes.set_xlabel('Map x (m)', fontsize=12)
        axes.set_ylabel('Map y (m)', fontsize=12)
        for spine in axes.spines.values():
            spine.set_color(FRAME)
            spine.set_linewidth(1.2)

    handles = [
        Patch(color=OBSTACLE, label='Physical obstacle'),
        Patch(color=CLEARANCE, label='Inflated clearance'),
        Line2D([], [], marker='o', linestyle='', color=SAMPLE, markersize=4, label='PRM sample'),
        Line2D([], [], color=SAMPLE, alpha=0.5, linewidth=1.2, label='Accepted edge'),
    ]
    if route is not None:
        handles.append(Line2D([], [], color=ROUTE, linewidth=1.3, linestyle='--',
                              label='A* route'))
        handles.append(Line2D([], [], color=ROUTE, linewidth=2.8, label='Driven route'))
    handles += [
        Line2D([], [], marker='o', linestyle='', color=START, markersize=9, label='Start'),
        Line2D([], [], marker='*', linestyle='', color=GOAL, markersize=13, label='Goal'),
    ]
    figure.legend(handles=handles, loc='lower center', bbox_to_anchor=(0.5, 0.01),
                  ncol=len(handles), frameon=False, fontsize=11)
    figure.savefig(path)
    return (f'{layout}: final_seed={final_seed} attempts={attempt} samples={samples} '
            f'nodes={len(roadmap.points)} edges={len(edges)} path_length_m={length} '
            f'driven_length_m={driven_length} legs={max(len(driven) - 1, 0)} -> {path}')


def main():
    parser = argparse.ArgumentParser(description='Render the HW2 report figures.')
    parser.add_argument('--layouts', nargs='+', choices=list(scenario.LAYOUTS),
                        default=list(scenario.LAYOUTS))
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--output', type=Path,
                        default=Path(__file__).resolve().parent / 'figures')
    options = parser.parse_args()
    options.output.mkdir(parents=True, exist_ok=True)
    for layout in options.layouts:
        print(draw(layout, options.seed, options.output / f'{layout}.png'))


if __name__ == '__main__':
    main()
