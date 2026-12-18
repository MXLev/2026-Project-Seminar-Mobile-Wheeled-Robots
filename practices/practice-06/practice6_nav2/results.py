"""Recalculate the ordered visits from CSV and plot a five-run series."""

import argparse
import csv
import json
from math import hypot
from pathlib import Path
from statistics import mean

import yaml
from ament_index_python.packages import get_package_share_directory


RUN_COUNT = 5


def evaluate(rows, summary):
    route = summary['route']
    targets = route['poses']
    reached = [None] * len(targets)
    index = 0
    collisions = 0
    touching = False
    previous = None
    complete = bool(rows) and rows[0][0] == 0 and rows[-1][0] == summary['duration_s']

    for t, x, y, _, count in rows:
        # One synchronized sample per 20 ms Webots step.
        if previous is not None and round((t - previous) * 1000) != 20:
            complete = False
        previous = t
        if count and not touching:
            collisions += 1
        touching = count > 0
        if index < len(targets):
            gx, gy, _ = targets[index]
            if hypot(x - gx, y - gy) <= route['radius']:
                reached[index] = t
                index += 1

    final_error = None
    if rows:
        _, x, y, _, _ = rows[-1]
        final_error = hypot(x - targets[-1][0], y - targets[-1][1])
    success = (summary['nav2_success'] and complete and index == len(targets)
               and final_error <= route['radius'] and collisions == 0
               and summary['duration_s'] <= route['time_limit'])
    return {
        'reached_s': reached, 'collisions': collisions, 'complete_gt': complete,
        'final_error_m': final_error, 'success': success,
    }


def read_run(folder):
    summary = json.loads((folder / 'summary.json').read_text())
    with (folder / 'trajectory.csv').open(newline='') as stream:
        rows = [(float(r['t_s']), float(r['x_m']), float(r['y_m']),
                 float(r['yaw_rad']), int(r['contact_points'])) for r in csv.DictReader(stream)]
    if not rows:
        raise ValueError(f'{folder.name}: no ground truth samples')
    if summary['duration_s'] != (summary['end_ms'] - summary['start_ms']) / 1000:
        raise ValueError(f'{folder.name}: inconsistent simulation time')
    measured = evaluate(rows, summary)
    for key, value in measured.items():
        if summary[key] != value:
            raise ValueError(f'{folder.name}: {key} does not match the CSV')
    return summary, rows


def plot(runs, averages, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from PIL import Image

    maps = Path(get_package_share_directory('practice6_nav2')) / 'maps'
    info = yaml.safe_load((maps / 'number_13.yaml').read_text())
    floor = Image.open(maps / info['image']).convert('L')
    x0, y0, _ = info['origin']
    res = info['resolution']
    extent = (x0, x0 + res * floor.width, y0, y0 + res * floor.height)
    fig, axes = plt.subplots(2, 3, figsize=(15, 11), layout='constrained')
    fig.suptitle('Nav2  ·  Объезд цифр 1 и 3', fontsize=19, weight='bold')
    for i, (summary, rows) in enumerate(runs):
        ax = axes.flat[i]
        ax.imshow(floor, cmap='gray', origin='upper', extent=extent, interpolation='nearest')
        targets = summary['route']['poses']
        tx, ty, _ = zip(*targets)
        _, x, y, _, _ = zip(*rows)
        ax.plot(x, y, color='#006da9', lw=2.3, label='GT Webots')
        ax.plot(tx, ty, 'o--', color='#c64c10', lw=1.5, ms=5, label='Цели')
        ax.plot(x[0], y[0], 'D', color='#258458', ms=6, label='Старт')
        for n, (gx, gy, _) in enumerate(targets, 1):
            # Put the numbers outside the loop, clear of the measured path.
            k = 0.30 / hypot(gx, gy)
            ax.text(gx * (1 + k), gy * (1 + k), str(n), ha='center', va='center',
                    color='#953300', fontsize=11, weight='bold')
        ax.set_aspect('equal')
        ax.set_xlabel('X, м')
        ax.set_ylabel('Y, м')
        status = 'успех' if summary['success'] else 'неудача'
        ax.set_title(f"Заезд {i + 1}   ·   {summary['duration_s']:.2f} с   ·   {status}", pad=9)
        ax.legend(loc='lower center', ncol=3, fontsize=9, frameon=False, columnspacing=1.2)

    panel = axes.flat[-1]
    panel.axis('off')
    panel.set_xlim(0, 1)
    panel.set_ylim(0, 1)
    panel.text(0.06, 0.90, 'Первое попадание в цель', fontsize=15, weight='bold')
    panel.text(0.06, 0.82, 'Среднее время от отправки задания', fontsize=11)
    for n, t in enumerate(averages, 1):
        height = 0.77 - 0.59 * n / len(averages)
        panel.text(0.06, height, f'Точка {n}', fontsize=12)
        value = f'{t:.2f} с' if t is not None else 'нет данных'
        panel.text(0.86, height, value, ha='right', color='#006da9', fontsize=12, weight='bold')
    passed = sum(s['success'] for s, _ in runs)
    contacts = sum(s['collisions'] for s, _ in runs)
    panel.text(0.06, 0.06, f'Успешно {passed} из {len(runs)}   ·   Столкновений {contacts}',
               fontsize=12, weight='bold')
    fig.savefig(output, dpi=170)
    plt.close(fig)


def report(root):
    runs = [read_run(root / f'run_{i:02d}') for i in range(1, RUN_COUNT + 1)]
    start = runs[0][1][0][1:4]
    for i, (summary, rows) in enumerate(runs, 1):
        if summary['route'] != runs[0][0]['route']:
            raise ValueError(f'Run {i}: route, radius or time limit changed')
        if any(abs(a - b) > 1e-4 for a, b in zip(rows[0][1:4], start)):
            raise ValueError(f'Run {i}: initial pose does not match the first run')
        status = 'PASS' if summary['success'] else 'FAIL'
        print(f"{i}: {status}, {summary['duration_s']:.2f} s, "
              f"collisions: {summary['collisions']}, reached: {summary['reached_s']}")
    times = zip(*(s['reached_s'] for s, _ in runs))
    averages = [mean(values) if None not in values else None for values in times]
    print('Mean arrival times (s):', [round(t, 3) if t is not None else None for t in averages])
    output = root / 'trajectories.png'
    plot(runs, averages, output)
    print(f'Saved {output}')
    return 0 if all(s['success'] for s, _ in runs) else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path, help='Directory with run_01 through run_05')
    return report(parser.parse_args().directory.expanduser())
