from pathlib import Path

import matplotlib
matplotlib.use('Agg')

import matplotlib.pyplot as plt


def save_figure(raw_map, cspace, nodes, graph, path,
                resolution, origin, run_name):
    """Save the original map and the planning results."""

    # Create a folder for the figures
    folder = Path(__file__).resolve().parents[2] / 'figures'
    folder.mkdir(exist_ok=True)

    # Calculate the map boundaries in meters
    height, width = raw_map.shape

    extent = [
        origin[0],
        origin[0] + width * resolution,
        origin[1],
        origin[1] + height * resolution
    ]

    # Create two plots
    fig, axes = plt.subplots(1, 2, figsize=(14, 6))

    # Plot the original map
    axes[0].imshow(
        raw_map != 0,
        cmap='gray_r',
        origin='lower',
        extent=extent
    )

    axes[0].set_title('Raw Map')

    # Plot the configuration space
    axes[1].imshow(
        cspace,
        cmap='gray_r',
        origin='lower',
        extent=extent
    )

    axes[1].set_title('Configuration Space and PRM')

    # Draw all roadmap edges
    for i, neighbors in enumerate(graph):
        for j in neighbors:

            # Draw each edge only once
            if j > i:
                axes[1].plot(
                    [nodes[i][0], nodes[j][0]],
                    [nodes[i][1], nodes[j][1]],
                    color='blue',
                    linewidth=0.3,
                    alpha=0.2
                )

    # Draw all sampled points
    axes[1].scatter(
        nodes[:, 0],
        nodes[:, 1],
        s=4,
        color='blue',
        label='Samples'
    )

    # Draw the selected path if one exists
    if path is not None:

        path_points = nodes[path]

        axes[1].plot(
            path_points[:, 0],
            path_points[:, 1],
            color='green',
            linewidth=2,
            label='Planned path'
        )

    else:
        axes[1].set_title('PRM - No Path Found')

    # Mark the start and goal on both maps
    for ax in axes:

        ax.scatter(
            nodes[0][0], nodes[0][1],
            color='red',
            s=60,
            label='Start',
            zorder=5
        )

        ax.scatter(
            nodes[1][0], nodes[1][1],
            color='lime',
            s=60,
            label='Goal',
            zorder=5
        )

        ax.set_xlabel('X [m]')
        ax.set_ylabel('Y [m]')

        ax.set_xlim(extent[0], extent[1])
        ax.set_ylim(extent[2], extent[3])

        ax.set_aspect('equal')
        ax.legend(loc='upper right')

    # Save the figure as a PNG file
    fig.suptitle(run_name)
    fig.tight_layout()

    filename = folder / (run_name + '.png')

    fig.savefig(filename, dpi=200)

    plt.close(fig)

    return filename
