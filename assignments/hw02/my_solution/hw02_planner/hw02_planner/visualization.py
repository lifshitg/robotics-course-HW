"""Saved figures and ROS-independent evaluation metrics."""
import numpy as np


def save_figure(filename, raw, cspace, roadmap):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection

    figure, axes = plt.subplots(1, 2, figsize=(14, 6), constrained_layout=True)
    height, width = raw.occupied.shape
    corners = raw.to_world(np.array([[0, 0], [width, 0], [width, height], [0, height]]))
    for axis, grid, title in zip(axes, (raw, cspace),
                                 ('Received physical map', 'Configuration space and PRM / A*')):
        xs, ys = np.meshgrid(np.arange(width + 1), np.arange(height + 1))
        vertices = grid.to_world(np.stack((xs, ys), axis=-1))
        axis.pcolormesh(vertices[:, :, 0], vertices[:, :, 1], grid.occupied,
                        cmap='gray_r', vmin=0, vmax=1, shading='flat', rasterized=True)
        axis.scatter(*roadmap.points[0], c='royalblue', s=65, label='Start', zorder=5)
        axis.scatter(*roadmap.points[1], c='green', marker='*', s=120, label='Goal', zorder=5)
        axis.set(xlabel='map X (m)', ylabel='map Y (m)', title=title, aspect='equal',
                 xlim=(corners[:, 0].min(), corners[:, 0].max()),
                 ylim=(corners[:, 1].min(), corners[:, 1].max()))
    if roadmap.edges:
        segments = roadmap.points[np.asarray(roadmap.edges)]
        axes[1].add_collection(LineCollection(segments, colors='cornflowerblue',
                                              linewidths=0.3, alpha=0.25))
    axes[1].scatter(*roadmap.points[2:].T, s=2, c='steelblue', label='Samples')
    if roadmap.path:
        axes[1].plot(*roadmap.waypoints.T, color='darkorange', linewidth=2.5,
                     label=f'A* path: {roadmap.path_length:.2f} m', zorder=4)
    else:
        axes[1].set_title('Configuration space and PRM / A*\n'
                          'No roadmap path found (finite budget)')
    axes[1].legend(loc='upper right', fontsize=8)
    figure.savefig(filename, dpi=160)
    plt.close(figure)
