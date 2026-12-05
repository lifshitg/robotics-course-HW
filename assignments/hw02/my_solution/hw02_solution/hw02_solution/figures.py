"""Figures for HW2 (matplotlib, Agg backend; works headless)."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.colors import ListedColormap
import numpy as np


def _extent(info):
    return [info.origin_x, info.x_max, info.origin_y, info.y_max]


def plot_plan(ax, raw, cspace, info, result, start, goal, title, max_edges=6000):
    """C-space obstacles (light) + physical obstacles (dark) + roadmap + path.
    origin='lower' so row 0 (y=0) is at the bottom, exactly like Gazebo/RViz."""
    layer = np.zeros(raw.shape, int)
    layer[cspace] = 1
    layer[raw] = 2
    cmap = ListedColormap(['white', '#f2c7b5', '#8c3b1f'])
    ax.imshow(layer, origin='lower', extent=_extent(info), cmap=cmap, vmin=0, vmax=2,
              interpolation='nearest')
    if result is not None and result.nodes is not None and len(result.nodes):
        nodes = result.nodes
        edges = result.edges[:max_edges]
        if edges:
            segs = [(nodes[i], nodes[j]) for i, j in edges]
            ax.add_collection(LineCollection(segs, colors='#4a7fb5', linewidths=0.25, alpha=0.35))
        ax.plot(nodes[:, 0], nodes[:, 1], '.', ms=1.5, color='#1f3b5c', alpha=0.7)
    if result is not None and result.success:
        if result.raw_path and result.raw_path != result.path:
            rp = np.array(result.raw_path)
            ax.plot(rp[:, 0], rp[:, 1], '--', color='#e39b1b', lw=1.4, label='A* on roadmap')
        p = np.array(result.path)
        ax.plot(p[:, 0], p[:, 1], '-o', color='#d62728', lw=2, ms=4, label='executed waypoints')
    ax.plot(*start, 'o', color='#1f77b4', ms=9, mec='k', label='start')
    ax.plot(*goal, '*', color='#2ca02c', ms=14, mec='k', label='goal')
    ax.set_xlim(info.origin_x, info.x_max); ax.set_ylim(info.origin_y, info.y_max)
    ax.set_aspect('equal'); ax.set_xlabel('map X (m)'); ax.set_ylabel('map Y (m)')
    ax.set_title(title, fontsize=10)
    ax.legend(loc='upper right', fontsize=7, framealpha=0.85)


def save_plan_figure(path, raw, cspace, info, result, start, goal, title):
    fig, ax = plt.subplots(figsize=(8, 6.4), dpi=130)
    plot_plan(ax, raw, cspace, info, result, start, goal, title)
    fig.tight_layout(); fig.savefig(path); plt.close(fig)


def save_cspace_comparison(path, layouts, info):
    """layouts: list of (name, raw, cspace). Top row physical map, bottom row C-space."""
    fig, axes = plt.subplots(2, len(layouts), figsize=(5.2 * len(layouts), 8), dpi=120)
    for k, (name, raw, cs) in enumerate(layouts):
        for row, (grid, lab) in enumerate(((raw, 'physical (raw map)'),
                                           (cs, 'configuration space, r = 0.30 m'))):
            ax = axes[row, k]
            ax.imshow(grid, origin='lower', extent=_extent(info), cmap='Greys',
                      interpolation='nearest')
            ax.set_title(f'{name}: {lab}', fontsize=9); ax.set_aspect('equal')
            ax.set_xlabel('X (m)'); ax.set_ylabel('Y (m)')
    fig.tight_layout(); fig.savefig(path); plt.close(fig)
