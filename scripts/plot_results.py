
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
        raise RuntimeError(f'CSV file contains no data: {filename}')

    data = {}

    for key in rows[0]:
        values = []

        try:
            for row in rows:
                value = row.get(key, '')
                values.append(float(value) if value else float('nan'))
        except ValueError:
            # Ignore non-numeric columns, such as "controller".
            continue

        data[key] = np.asarray(values)

    return data

def generate_reference():
    t = np.linspace(0.0, 12.6, 253)
    x = 2.0 * np.sin(0.5 * t)
    y = 1.0 * np.sin(t)
    return x, y


def calculate_metrics(data):
    error = data['position_error']
    valid = error[np.isfinite(error)]

    if len(valid) == 0:
        return {
            'mean': float('nan'),
            'rmse': float('nan'),
            'max': float('nan')
        }

    return {
        'mean': float(np.mean(valid)),
        'rmse': float(np.sqrt(np.mean(valid ** 2))),
        'max': float(np.max(valid))
    }


def plot_trajectory(runs, output_dir):
    ref_x, ref_y = generate_reference()

    plt.figure(figsize=(8, 7))
    plt.plot(ref_x, ref_y, '--', label='Reference trajectory')

    for name, data in runs.items():
        plt.plot(data['x'], data['y'], label=f'{name.upper()} trajectory')

    plt.xlabel('x [m]')
    plt.ylabel('y [m]')
    plt.title('Trajectory tracking comparison')
    plt.axis('equal')
    plt.grid(True)
    plt.legend()
    plt.tight_layout()
    plt.savefig(os.path.join(output_dir, 'trajectory_comparison.png'), dpi=200)
    plt.close()


def plot_tracking_errors(runs, output_dir):
    fig, axes = plt.subplots(2, 1, figsize=(10, 8), sharex=True)

    for name, data in runs.items():
        axes[0].plot(
            data['time'],
            data['position_error'],
            label=name.upper()
        )
        axes[1].plot(
            data['time'],
            data['heading_error'],
            label=name.upper()
        )

    axes[0].set_ylabel('Position error [m]')
    axes[1].set_ylabel('Heading error [rad]')
    axes[1].set_xlabel('Time [s]')

    for axis in axes:
        axis.grid(True)
        axis.legend()

    fig.suptitle('Tracking error comparison')
    fig.tight_layout()
    fig.savefig(os.path.join(output_dir, 'error_comparison.png'), dpi=200)
    plt.close(fig)


def plot_velocities(runs, output_dir):
    fig, axes = plt.subplots(2, 1, figsize=(10, 8), sharex=True)

    for name, data in runs.items():
        axes[0].plot(data['time'], data['v'], label=name.upper())
        axes[1].plot(data['time'], data['omega'], label=name.upper())

    axes[0].set_ylabel('Linear velocity [m/s]')
    axes[1].set_ylabel('Angular velocity [rad/s]')
    axes[1].set_xlabel('Time [s]')

    for axis in axes:
        axis.grid(True)
        axis.legend()

    fig.suptitle('Control effort comparison')
    fig.tight_layout()
    fig.savefig(os.path.join(output_dir, 'velocity_comparison.png'), dpi=200)
    plt.close(fig)


def print_summary(runs):
    print('\nPosition tracking error summary')
    print('-' * 65)
    print(
        f'{"Controller":<15} {"Mean [m]":>12} {"RMSE [m]":>12} {"Max [m]":>12}')
    print('-' * 65)

    for name, data in runs.items():
        metrics = calculate_metrics(data)
        print(
            f'{name.upper():<15} '
            f'{metrics["mean"]:>12.4f} '
            f'{metrics["rmse"]:>12.4f} '
            f'{metrics["max"]:>12.4f}'
        )

    print('-' * 65)


def main():
    parser = argparse.ArgumentParser(
        description='Compare MPC and PID trajectory tracking results.'
    )

    parser.add_argument('--input', help='Single CSV input file')
    parser.add_argument('--mpc', help='MPC CSV input file')
    parser.add_argument('--pid', help='PID CSV input file')

    parser.add_argument(
        '--output-dir',
        default='results/plots',
        help='Directory for generated plots'
    )

    args = parser.parse_args()

    runs = {}

    if args.input:
        runs['run'] = read_csv(args.input)

    if args.mpc:
        runs['mpc'] = read_csv(args.mpc)

    if args.pid:
        runs['pid'] = read_csv(args.pid)

    if not runs:
        parser.error('Specify at least one of --input, --mpc, or --pid.')

    os.makedirs(args.output_dir, exist_ok=True)

    plot_trajectory(runs, args.output_dir)
    plot_tracking_errors(runs, args.output_dir)
    plot_velocities(runs, args.output_dir)
    print_summary(runs)

    print(f'\nPlots saved in: {args.output_dir}')


if __name__ == '__main__':
    main()
