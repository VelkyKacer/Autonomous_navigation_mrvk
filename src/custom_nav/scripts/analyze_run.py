#!/usr/bin/env python3
"""Plots and metrics for runs recorded by run_experiment.py.

Usage:
  ros2 run custom_nav analyze_run.py ~/dwa_runs/crossing_20261206_101500 --world corridor_crossing
  ros2 run custom_nav analyze_run.py ~/dwa_runs/crossing_* --world corridor_crossing   (several runs)

For every run folder it writes
  trajectory.png   path driven, global plan, sphere path, both at the closest approach
  velocities.png   commanded vs measured linear and angular velocity
  clearance.png    distance to the sphere and the tracked speed (only if the sphere was recorded)
  metrics.json     the numbers below
and with several runs also summary.csv next to the first run folder.

--world draws the corridor walls and adds wall clearance to the metrics.
"""
import argparse
import csv
import json
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

# x_min, x_max, half width of the corridor worlds
WORLDS = {
    'corridor_crossing': (-3.0, 17.0, 2.0),
    'corridor_headon': (-3.0, 17.0, 2.0),
    'corridor_circle': (-3.0, 18.0, 3.0),
}

ROBOT = '#257de0'
SPHERE = '#f47230'
SECOND = '#00b894'
NEUTRAL = '#8a8a8a'
GRID = '#e6e6e6'
TEXT = '#3a3a3a'
TRUE_SPEED=1.0

plt.rcParams.update({
    'axes.edgecolor': NEUTRAL, 'axes.labelcolor': TEXT, 'xtick.color': TEXT, 'ytick.color': TEXT,
    'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8,
    'axes.spines.top': False, 'axes.spines.right': False,
    'legend.frameon': False, 'font.size': 10, 'axes.titlesize': 11, 'axes.titlelocation': 'left',
    'lines.linewidth': 2.0, 'savefig.dpi': 150, 'savefig.bbox': 'tight',
})

# DWA settings drawn as reference lines on the clearance plot
DYNAMIC_COLLISION_MARGIN = 0.1
DYNAMIC_INFLUENCE_DIST = 0.8
OSCILLATION_W_THRESHOLD = 0.05
DYNAMIC_SPEED_THRESHOLD = 0.12


def load_run(folder):
    data = np.genfromtxt(os.path.join(folder, 'samples.csv'), delimiter=',', names=True,
                         dtype=float, missing_values='', filling_values=np.nan)
    data = np.atleast_1d(data)
    plan = np.genfromtxt(os.path.join(folder, 'plan.csv'), delimiter=',', skip_header=1, dtype=float)
    plan = plan.reshape(-1, 2) if plan.size else np.empty((0, 2))
    with open(os.path.join(folder, 'meta.json')) as f:
        meta = json.load(f)
    return data, plan, meta


def nan_if_empty(values, fn):
    values = values[~np.isnan(values)]
    return float(fn(values)) if values.size else None


def compute_metrics(d, meta, world):
    t, x, y = d['t'], d['x'], d['y']
    m = {'name': meta['name'], 'result': meta['result'], 'duration_s': round(meta['duration'], 2)}

    steps = np.hypot(np.diff(x), np.diff(y))
    m['path_length_m'] = round(float(steps.sum()), 3)
    m['average_speed_mps'] = round(m['path_length_m'] / meta['duration'], 3) if meta['duration'] > 0 else None
    m['max_linear_vel_mps'] = nan_if_empty(d['v_odom'], np.max)

    goal = meta['goal']
    m['goal_position_error_m'] = round(math.hypot(x[-1] - goal['x'], y[-1] - goal['y']), 3)
    m['goal_yaw_error_rad'] = round(abs(math.remainder(d['yaw'][-1] - goal['yaw'], 2 * math.pi)), 3)

    dt = np.gradient(t) if t.size > 1 else np.ones_like(t)
    m['reversing_time_s'] = round(float(dt[d['v_cmd'] < -0.01].sum()), 2)
    w = d['w_cmd']
    turning = w[np.abs(w) > OSCILLATION_W_THRESHOLD]
    m['angular_direction_changes'] = int(np.sum(np.diff(np.sign(turning)) != 0)) if turning.size > 1 else 0
    if t.size > 2:
        m['rms_linear_accel_mps2'] = nan_if_empty(np.gradient(d['v_odom'], t), lambda a: np.sqrt(np.mean(a ** 2)))
        m['rms_angular_accel_radps2'] = nan_if_empty(np.gradient(d['w_odom'], t), lambda a: np.sqrt(np.mean(a ** 2)))
    m['recoveries'] = int(np.nanmax(d['recoveries'])) if np.any(~np.isnan(d['recoveries'])) else 0

    clearance = d['sphere_clearance']
    if np.any(~np.isnan(clearance)):
        i = int(np.nanargmin(clearance))
        m['min_sphere_clearance_m'] = round(float(clearance[i]), 3)
        m['min_sphere_clearance_time_s'] = round(float(t[i]), 2)
        m['collided_with_sphere'] = bool(clearance[i] < 0.0)
        m['time_inside_influence_s'] = round(float(dt[clearance < DYNAMIC_INFLUENCE_DIST].sum()), 2)
        moving = d['tracked_max_speed'][d['tracked_max_speed'] > DYNAMIC_SPEED_THRESHOLD]
        m['mean_tracked_speed_mps'] = round(float(moving.mean()), 3) if moving.size else None

    if world:
        x_min, x_max, half = world
        wall = np.minimum.reduce([half - np.abs(y), x - x_min, x_max - x]) - meta['robot_radius']
        m['min_wall_clearance_m'] = round(float(wall.min()), 3)

    return {k: (round(v, 3) if isinstance(v, float) else v) for k, v in m.items()}


def plot_trajectory(d, plan, meta, metrics, world, path):
    fig, ax = plt.subplots(figsize=(10, 5))
    if world:
        x_min, x_max, half = world
        for yy in (-half, half):
            ax.plot([x_min, x_max], [yy, yy], color=NEUTRAL, linewidth=3, solid_capstyle='butt')
        for xx in (x_min, x_max):
            ax.plot([xx, xx], [-half, half], color=NEUTRAL, linewidth=3, solid_capstyle='butt')
    if len(plan):
        ax.plot(plan[:, 0], plan[:, 1], '--', color=NEUTRAL, linewidth=1.5, label='Global plan')
    has_sphere = np.any(~np.isnan(d['sphere_x']))
    if has_sphere:
        ax.plot(d['sphere_x'], d['sphere_y'], color=SPHERE, linewidth=1.5, alpha=0.7, label='Sphere path')
    ax.plot(d['x'], d['y'], color=ROBOT, label='Robot path')
    ax.plot(d['x'][0], d['y'][0], 'o', color=ROBOT, markersize=8, markeredgecolor='white', markeredgewidth=2)
    ax.annotate('Start', (d['x'][0], d['y'][0]), textcoords='offset points', xytext=(0, -16),
                ha='center', color=TEXT)
    goal = meta['goal']
    ax.plot(goal['x'], goal['y'], 'X', color=TEXT, markersize=9)
    ax.annotate('Goal', (goal['x'], goal['y']), textcoords='offset points', xytext=(0, 10),
                ha='center', color=TEXT)

    if has_sphere and 'min_sphere_clearance_time_s' in metrics:
        i = int(np.nanargmin(d['sphere_clearance']))
        ax.add_patch(plt.Circle((d['x'][i], d['y'][i]), meta['robot_radius'], fill=False,
                                edgecolor=ROBOT, linewidth=1.5))
        ax.add_patch(plt.Circle((d['sphere_x'][i], d['sphere_y'][i]), meta['sphere_radius'], fill=False,
                                edgecolor=SPHERE, linewidth=1.5))
        ax.annotate(f"Closest: {metrics['min_sphere_clearance_m']:.2f} m at {d['t'][i]:.1f} s",
                    (d['x'][i], d['y'][i]), textcoords='offset points', xytext=(0, -28),
                    ha='center', va='top', color=TEXT)

    ax.set_aspect('equal', adjustable='datalim')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.set_title(f"{meta['name']}: {meta['result']} in {meta['duration']:.1f} s, "
                 f"path {metrics['path_length_m']:.2f} m")
    ax.legend(loc='upper left', bbox_to_anchor=(1.0, 1.0))
    fig.savefig(path)
    plt.close(fig)


def plot_velocities(d, meta, path):
    fig, (ax_v, ax_w) = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    for ax, cmd, odom, label in ((ax_v, 'v_cmd', 'v_odom', 'Linear velocity [m/s]'),
                                 (ax_w, 'w_cmd', 'w_odom', 'Angular velocity [rad/s]')):
        ax.plot(d['t'], d[cmd], '--', color=ROBOT, label='Commanded')
        ax.plot(d['t'], d[odom], color=SECOND, label='Measured')
        ax.axhline(0.0, color=NEUTRAL, linewidth=0.8)
        ax.set_ylabel(label)
    ax_v.legend(loc='upper left', bbox_to_anchor=(1.0, 1.0))
    ax_w.set_xlabel('Time since goal [s]')
    ax_v.set_title(f"{meta['name']}: velocities")
    fig.savefig(path)
    plt.close(fig)


def plot_clearance(d, meta, path):
    fig, (ax_c, ax_s) = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    ax_c.plot(d['t'], d['sphere_clearance'], color=ROBOT)
    # contact and collision margin are 5 cm apart, so their labels go below and above their lines
    for level, text, va in ((0.0, 'Contact', 'top'), (DYNAMIC_COLLISION_MARGIN, 'Collision margin', 'bottom'),
                            (DYNAMIC_INFLUENCE_DIST, 'Influence distance', 'bottom')):
        ax_c.axhline(level, color=NEUTRAL, linewidth=1, linestyle=':')
        ax_c.annotate(text, (1.0, level), xycoords=('axes fraction', 'data'), xytext=(4, 0),
                      textcoords='offset points', va=va, color=TEXT)
    ax_c.set_ylabel('Robot-sphere clearance [m]')
    ax_c.set_title(f"{meta['name']}: distance to the sphere")

    ax_s.plot(d['t'], d['tracked_max_speed'], color=SPHERE)
    ax_s.axhline(TRUE_SPEED, color=NEUTRAL, linewidth=1, linestyle=':')
    ax_s.annotate('True speed', (1.0, TRUE_SPEED), xycoords=('axes fraction', 'data'), xytext=(4, 0),
                  textcoords='offset points', va='center', color=TEXT)
    ax_s.axhline(DYNAMIC_SPEED_THRESHOLD, color=NEUTRAL, linewidth=1, linestyle=':')
    ax_s.annotate('Dynamic threshold', (1.0, DYNAMIC_SPEED_THRESHOLD), xycoords=('axes fraction', 'data'),
                  xytext=(4, 0), textcoords='offset points', va='center', color=TEXT)
    ax_s.set_ylabel('Fastest tracked obstacle [m/s]')
    ax_s.set_xlabel('Time since goal [s]')
    fig.savefig(path)
    plt.close(fig)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('runs', nargs='+', help='run folders written by run_experiment.py')
    p.add_argument('--world', choices=sorted(WORLDS), help='draw this corridor and measure wall clearance')
    args = p.parse_args()
    world = WORLDS.get(args.world)

    all_metrics = []
    for folder in args.runs:
        d, plan, meta = load_run(folder)
        if d.size == 0:
            print(f'{folder}: no samples, skipped')
            continue
        metrics = compute_metrics(d, meta, world)
        all_metrics.append(metrics)
        plot_trajectory(d, plan, meta, metrics, world, os.path.join(folder, 'trajectory.png'))
        plot_velocities(d, meta, os.path.join(folder, 'velocities.png'))
        if np.any(~np.isnan(d['sphere_clearance'])):
            plot_clearance(d, meta, os.path.join(folder, 'clearance.png'))
        with open(os.path.join(folder, 'metrics.json'), 'w') as f:
            json.dump(metrics, f, indent=2)
        print(f'== {folder}')
        for k, v in metrics.items():
            print(f'  {k:30s} {v}')

    if len(all_metrics) > 1:
        summary = os.path.join(os.path.dirname(os.path.abspath(args.runs[0])), 'summary.csv')
        keys = list(dict.fromkeys(k for m in all_metrics for k in m))
        with open(summary, 'w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=keys)
            writer.writeheader()
            writer.writerows(all_metrics)
        print(f'summary of {len(all_metrics)} runs written to {summary}')


if __name__ == '__main__':
    main()
