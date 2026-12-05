"""The report figures and results table: ros2 run hw02_planner make_figures"""

import argparse
import time
from pathlib import Path

import numpy as np

LAYOUTS = ('wide', 'mixed', 'blocked')
SEEDS = (0, 1, 2)

# RGBA colours
_CSPACE_ONLY = (0.94, 0.60, 0.48, 0.55)      # free in the raw map, forbidden for the centre
_PHYSICAL = (0.85, 0.35, 0.19, 1.0)          # occupied in the raw map
_ROADMAP = (0.25, 0.35, 0.55)
_PATH = (0.05, 0.55, 0.25)


def plot_configuration_space(cspace, ax, title):
    """Physical obstacles over configuration-space obstacles, in map coordinates.

    origin='lower' puts row 0 at the bottom, so the axes are Gazebo's map X/Y.
    """
    image = np.zeros(cspace.inflated.shape + (4,))         # transparent where free
    image[cspace.inflated & ~cspace.blocked] = _CSPACE_ONLY
    image[cspace.blocked] = _PHYSICAL
    ax.imshow(image, origin='lower', extent=cspace.bounds, interpolation='nearest')
    ax.set_xlabel('map X (m)')
    ax.set_ylabel('map Y (m)')
    ax.set_aspect('equal')
    ax.set_title(title)


def plot_roadmap(roadmap, ax):
    """Roadmap edges (thin lines) and samples (dots)."""
    from matplotlib.collections import LineCollection
    segments = [(roadmap.point(i), roadmap.point(j)) for i, j, _ in roadmap.edges()]
    ax.add_collection(LineCollection(segments, colors=[_ROADMAP + (0.35,)], linewidths=0.4))
    points = roadmap.points
    ax.scatter(points[:, 0], points[:, 1], s=2.0, color=_ROADMAP, linewidths=0)


def plot_path(points, ax):
    points = np.asarray(points)
    ax.plot(points[:, 0], points[:, 1], '-o', color=_PATH, linewidth=2.2, markersize=3.5,
            zorder=4)


def plot_start_goal(start, goal, ax):
    ax.plot(*start, '^', color='black', markersize=10, zorder=5)
    ax.plot(*goal, '*', color='black', markersize=14, zorder=5)


def load_parameters() -> dict:
    """The planner parameters from config/planner_params.yaml (source tree, else install)."""
    import yaml
    path = Path(__file__).resolve().parents[1] / 'config' / 'planner_params.yaml'
    if not path.exists():
        from ament_index_python.packages import get_package_share_directory
        path = Path(get_package_share_directory('hw02_planner')) / 'config' / path.name
    return yaml.safe_load(path.read_text())['/**']['ros__parameters']


def _default_out() -> Path:
    for parent in Path(__file__).resolve().parents:
        if parent.name == 'my_solution':
            return parent / 'figures'
    return Path.cwd() / 'figures'


def _plan_layout(layout, params):
    """Build the layout's C-space once, plan every seed: (cspace, cspace seconds, results)."""
    from hw02_sim import scenario
    from hw02_planner.config_space import ConfigurationSpace
    from hw02_planner.prm import plan

    t0 = time.perf_counter()
    cspace = ConfigurationSpace(scenario.raw_map(layout), scenario.RESOLUTION, (0.0, 0.0),
                                planning_radius=params['robot_radius'] + params['safety_margin'],
                                edge_check_step=params['edge_check_step'])
    cspace_s = time.perf_counter() - t0
    results = {seed: plan(cspace, scenario.START, scenario.GOAL,
                          num_samples=params['num_samples'],
                          num_neighbors=params['num_neighbors'], seed=seed,
                          max_retries=params['max_retries'],
                          sample_growth=params['retry_sample_growth'])
               for seed in SEEDS}
    return cspace, cspace_s, results


def _panel_title(layout, seed, result):
    last = result.attempts[-1] if result.attempts else None
    if result.found:
        return (f'{layout}, seed {seed}: path {result.length:.2f} m, '
                f'{len(result.path)} waypoints\n{last["nodes"]} nodes, {last["edges"]} edges, '
                f'retries {result.retries}')
    detail = (f'{len(result.attempts)} roadmaps, last {last["nodes"]} nodes'
              if last else result.reason)
    return f'{layout}, seed {seed}: NO PATH ({result.reason})\n{detail}'


def _legend_handles(with_plan):
    """Legend entries; the roadmap and path entries only for the planning figures."""
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    handles = [Patch(color=_PHYSICAL, label='obstacle (raw map)'),
               Patch(color=_CSPACE_ONLY, label='forbidden for the centre (C-space only)')]
    if with_plan:
        handles += [Line2D([], [], color=_ROADMAP, lw=0.8, label='roadmap edge / sample'),
                    Line2D([], [], color=_PATH, lw=2.2, marker='o', ms=3.5,
                           label='planned path')]
    return handles + [Line2D([], [], color='black', marker='^', ls='', ms=9, label='start'),
                      Line2D([], [], color='black', marker='*', ls='', ms=12, label='goal')]


def _results_rows(layout, cspace_s, results, params):
    rows = []
    for seed in SEEDS:
        r = results[seed]
        last = r.attempts[-1] if r.attempts else {}
        rows.append(dict(
            layout=layout, seed=seed,
            samples='/'.join(str(a['samples']) for a in r.attempts) or '-',
            neighbors=params['num_neighbors'], retries=r.retries,
            planning_s=cspace_s + r.seconds, nodes=last.get('nodes', '-'),
            edges=last.get('edges', '-'),
            length='no path' if r.length is None else f'{r.length:.2f}',
            waypoints=len(r.path) if r.found else 0))
    return rows


def main(args=None) -> None:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from hw02_sim import scenario

    parser = argparse.ArgumentParser(description='Save the HW2 report figures.')
    parser.add_argument('--out', type=Path, default=_default_out())
    options = parser.parse_args(args)
    options.out.mkdir(parents=True, exist_ok=True)
    params = load_parameters()

    comparison, comparison_axes = plt.subplots(1, len(LAYOUTS), figsize=(6 * len(LAYOUTS), 5.2))
    rows = []
    for layout, comparison_ax in zip(LAYOUTS, comparison_axes):
        cspace, cspace_s, results = _plan_layout(layout, params)

        plot_configuration_space(cspace, comparison_ax, f'{layout}: raw map vs C-space')
        plot_start_goal(scenario.START, scenario.GOAL, comparison_ax)

        fig, axes = plt.subplots(1, len(SEEDS), figsize=(6 * len(SEEDS), 5.2))
        for ax, seed in zip(axes, SEEDS):
            result = results[seed]
            plot_configuration_space(cspace, ax, _panel_title(layout, seed, result))
            if result.roadmap is not None:
                plot_roadmap(result.roadmap, ax)
            if result.found:                       # never draw a route that was not found
                plot_path(result.path, ax)
            plot_start_goal(scenario.START, scenario.GOAL, ax)
        fig.legend(handles=_legend_handles(with_plan=True), loc='lower center', ncol=6, fontsize=8)
        fig.tight_layout(rect=(0, 0.06, 1, 1))
        fig.savefig(options.out / f'plan_{layout}.png', dpi=130)
        plt.close(fig)
        rows += _results_rows(layout, cspace_s, results, params)

    comparison.tight_layout(rect=(0, 0.08, 1, 0.97))
    comparison.legend(handles=_legend_handles(with_plan=False), loc='lower center',
                      ncol=4, fontsize=8)
    comparison.savefig(options.out / 'cspace_comparison.png', dpi=130)
    plt.close(comparison)

    print('| Layout | Seed | Samples | Neighbours | Retries | Planning time (s) | Nodes | Edges '
          '| Path length (m) | Waypoints |')
    print('|---|---|---|---|---|---|---|---|---|---|')
    for r in rows:
        print(f'| {r["layout"]} | {r["seed"]} | {r["samples"]} | {r["neighbors"]} '
              f'| {r["retries"]} | {r["planning_s"]:.2f} | {r["nodes"]} | {r["edges"]} '
              f'| {r["length"]} | {r["waypoints"]} |')
    print('figures ->', options.out)


if __name__ == '__main__':
    main()
