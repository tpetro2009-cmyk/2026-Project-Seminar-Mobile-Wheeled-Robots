
import csv
import os
import glob

import matplotlib.pyplot as plt
import numpy as np
import yaml
from PIL import Image


# Resolve the source package directory, not the build directory.
PACKAGE_DIR = os.path.dirname(
    os.path.dirname(os.path.realpath(__file__))
)

MAP_DIR = os.path.join(PACKAGE_DIR, 'maps')
RESULTS_DIR = os.path.join(PACKAGE_DIR, 'results')

START = (1.5, 0.5)

WAYPOINTS = [
    (1.5, 1.8),
    (0.8, 2.0),
    (-1.2, 1.8),
    (-1.5, -0.8),
]


def load_map():
    yaml_path = os.path.join(MAP_DIR, 'home.yaml')

    with open(yaml_path, 'r', encoding='utf-8') as file:
        config = yaml.safe_load(file)

    image_path = os.path.join(MAP_DIR, config['image'])

    with Image.open(image_path) as source:
        image = np.asarray(source.convert('L'))

    # Apply ROS map negate convention for visualization.
    if config.get('negate', 0):
        image = 255 - image

    # PGM images have their origin at the upper-left.
    # Flip vertically to obtain conventional Cartesian coordinates.
    image = np.flipud(image)

    height, width = image.shape

    resolution = float(config['resolution'])
    origin_x, origin_y = config['origin'][:2]

    extent = [
        origin_x,
        origin_x + width * resolution,
        origin_y,
        origin_y + height * resolution,
    ]

    return image, extent


def load_trajectory(filename):
    times = []
    xs = []
    ys = []

    with open(filename, 'r', newline='', encoding='utf-8') as file:
        reader = csv.DictReader(file)

        for row in reader:
            try:
                times.append(float(row['time']))
                xs.append(float(row['gt_x']))
                ys.append(float(row['gt_y']))
            except (ValueError, KeyError):
                continue

    return times, xs, ys


def main():
    os.makedirs(RESULTS_DIR, exist_ok=True)

    image, extent = load_map()

    fig, ax = plt.subplots(figsize=(11, 10))

    ax.imshow(
        image,
        cmap='gray',
        origin='lower',
        extent=extent,
        interpolation='nearest',
        vmin=0,
        vmax=255,
        alpha=0.9,
        label='Occupancy map'
    )

    files = sorted(
        glob.glob(
            os.path.join(RESULTS_DIR, 'run_*_trajectory.csv')
        )
    )

    if not files:
        print('No run_*_trajectory.csv files found.')
        return

    print(f'Found {len(files)} trajectory files.')

    for filename in files:
        times, xs, ys = load_trajectory(filename)

        if not xs:
            print(f'No trajectory data in {filename}')
            continue

        label = os.path.basename(filename).replace(
            '_trajectory.csv', ''
        )

        ax.plot(
            xs,
            ys,
            linewidth=1.8,
            label=label
        )

        ax.scatter(
            xs[0],
            ys[0],
            marker='o',
            s=28
        )

        ax.scatter(
            xs[-1],
            ys[-1],
            marker='x',
            s=45
        )

        print(
            f'{label}: {len(xs)} samples, '
            f'time={times[-1]:.2f} s'
        )

    # Start position.
    ax.scatter(
        START[0],
        START[1],
        marker='*',
        s=160,
        color='black',
        label='Start',
        zorder=10
    )

    # Numbered target poses.
    for index, (x, y) in enumerate(WAYPOINTS, start=1):
        ax.scatter(
            x,
            y,
            marker='o',
            s=90,
            facecolors='none',
            edgecolors='black',
            linewidths=1.5,
            label='Waypoints' if index == 1 else None,
            zorder=10
        )

        ax.annotate(
            str(index),
            (x, y),
            xytext=(7, 7),
            textcoords='offset points',
            fontsize=10,
            fontweight='bold'
        )

    # Straight segments between consecutive target poses.
    route = [START] + WAYPOINTS

    for index, (first, second) in enumerate(
        zip(route[:-1], route[1:])
    ):
        ax.plot(
            [first[0], second[0]],
            [first[1], second[1]],
            linestyle='--',
            color='black',
            alpha=0.55,
            linewidth=1.2,
            label='Straight waypoint segments'
            if index == 0 else None
        )

    ax.set_title(
        'Practice 06 — Ground Truth Trajectories (5 Runs)'
    )
    ax.set_xlabel('X, m')
    ax.set_ylabel('Y, m')

    ax.set_xlim(extent[0], extent[1])
    ax.set_ylim(extent[2], extent[3])

    ax.set_aspect('equal', adjustable='box')
    ax.grid(True, alpha=0.25)
    ax.legend(loc='best', fontsize=8)

    fig.tight_layout()

    output_path = os.path.join(
        RESULTS_DIR,
        'trajectories.png'
    )

    fig.savefig(
        output_path,
        dpi=200,
        bbox_inches='tight'
    )

    plt.close(fig)

    print(f'Plot saved to: {output_path}')


if __name__ == '__main__':
    main()
