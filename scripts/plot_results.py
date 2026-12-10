#!/usr/bin/env python3

import argparse
import csv
import os

import matplotlib.pyplot as plt
import numpy as np


def read_csv(filename):
    with open(filename, newline='') as csvfile:
        rows = list(csv.DictReader(csvfile))

    if not rows:
        raise RuntimeError('The CSV file contains no data.')

    def column(name):
        values = []
        for row in rows:
            value = row[name]
            values.append(float(value) if value else float('nan'))
        return values

    return {key: column(key) for key in rows[0]}


def generate_reference():
    t = np.linspace(0.0, 12.6, 253)

    x = 2.0 * np.sin(0.5 * t)
    y = 1.0 * np.sin(t)

    return x, y


def main():
    parser = argparse.ArgumentParser(
        description='Plot mobile robot trajectory tracking results.'
    )
    parser.add_argument(
        '--input',
        default='results/run.csv',
        help='Input CSV file'
    )
    parser.add_argument(
        '--output-dir',
        default='results/plots',
        help='Directory for generated plots'
    )
    args = parser.parse_args()

    data = read_csv(args.input)
    os.makedirs(args.output_dir, exist_ok=True)

    ref_x, ref_y = generate_reference()

    plt.figure(figsize=(8, 7))

    plt.plot(
        ref_x, ref_y,
        '--',
        label='Reference trajectory'
    )

    plt.plot(
        data['x'], data['y'],
        label='Robot trajectory'
    )

    plt.xlabel('x [m]')
    plt.ylabel('y [m]')
    plt.title('Reference vs actual trajectory')
    plt.axis('equal')
    plt.grid(True)
    plt.legend()
    plt.tight_layout()

    plt.savefig(
        os.path.join(args.output_dir, 'trajectory.png'),
        dpi=200
    )

    # Plot tracking errors and commanded/measured velocities.
    fig, axes = plt.subplots(3, 1, figsize=(10, 9), sharex=True)

    axes[0].plot(data['time'], data['position_error'])
    axes[0].set_ylabel('Position error [m]')
    axes[0].grid(True)

    axes[1].plot(data['time'], data['heading_error'])
    axes[1].set_ylabel('Heading error [rad]')
    axes[1].grid(True)

    axes[2].plot(data['time'], data['v'], label='Linear velocity')
    axes[2].plot(data['time'], data['omega'], label='Angular velocity')
    axes[2].set_xlabel('Time [s]')
    axes[2].set_ylabel('Velocity')
    axes[2].legend()
    axes[2].grid(True)

    fig.suptitle('Tracking errors and robot velocities')
    fig.tight_layout()
    fig.savefig(
        os.path.join(args.output_dir, 'tracking_metrics.png'),
        dpi=200
    )

    print(f'Plots saved in: {args.output_dir}')


if __name__ == '__main__':
    main()
