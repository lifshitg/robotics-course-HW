import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def view_configuration_space(grid, cspace, samples=None,
                             resolution=0.025, path=None, graph=None,
                             save_path='assignments/hw02/my_solution/student_solution/figures/hw02_cspace.png'):

    height, width = grid.shape

    extent = (0, width * resolution,
              0, height * resolution)

    fig, axes = plt.subplots(
        1, 2,
        figsize=(16, 7),
        sharex=True,
        sharey=True
    )

    # Original map
    axes[0].imshow(
        grid != 0,
        cmap='gray_r',
        origin='lower',
        interpolation='nearest',
        extent=extent,
        vmin=0,
        vmax=1
    )
    axes[0].set_title('Original Map')

    # Configuration space
    axes[1].imshow(
        cspace,
        cmap='gray_r',
        origin='lower',
        interpolation='nearest',
        extent=extent,
        vmin=0,
        vmax=1
    )
    axes[1].set_title('Configuration Space')

    # Display PRM samples
    if samples is not None and len(samples) > 0:
        x = (samples[:, 1] + 0.5) * resolution
        y = (samples[:, 0] + 0.5) * resolution

        axes[1].scatter(
            x, y,
            color='blue',
            s=10,
            label='PRM samples'
        )

        # Draw PRM roadmap edges in the background
        if graph is not None:
            for u, neighbors in graph.items():
                for v in neighbors:
                    if u < v:
                        axes[1].plot(
                            [x[u], x[v]],
                            [y[u], y[v]],
                            color='lightgray',
                            linewidth=0.6,
                            alpha=0.7,
                            zorder=1
                        )


        # Display A* path if available
        if path is not None and len(path) > 0:
            path_points = samples[path]

            path_x = (path_points[:, 1] + 0.5) * resolution
            path_y = (path_points[:, 0] + 0.5) * resolution

            axes[1].plot(
                path_x, path_y,
                color='red',
                linewidth=2,
                label='A* path',
                zorder=3
            )

        # Always draw Start (index 0) and Goal (index 1)
        if len(samples) >= 2:
            axes[1].scatter(
                x[0], y[0],
                color='green', s=100,
                label='Start', zorder=4
            )
            axes[1].scatter(
                x[1], y[1],
                color='orange', s=100,
                marker='*',
                label='Goal', zorder=4
            )

        axes[1].legend(loc='upper right')

    for ax in axes:
        ax.set_xlabel('X (m)')
        ax.set_ylabel('Y (m)')
        ax.set_aspect('equal')

    plt.tight_layout()
    plt.savefig(save_path)
    plt.close(fig)