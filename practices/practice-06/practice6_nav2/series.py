"""Run five independent Webots simulations in a new directory."""

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess

from .results import RUN_COUNT, report


def launch_once(output):
    command = [
        'ros2', 'launch', 'practice6_nav2', 'experiment.launch.py',
        'render:=false', 'use_rviz:=false', f'output_dir:={output}',
    ]
    process = subprocess.Popen(command, start_new_session=True)
    try:
        # Covers startup, route timeout and shutdown, including a stalled simulation.
        code = process.wait(timeout=405)
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()

    summary = output / 'summary.json'
    if code or not summary.is_file() or not (output / 'trajectory.csv').is_file():
        raise RuntimeError(f'{output.name} did not finish cleanly (launch code {code})')
    return json.loads(summary.read_text())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path, help='New directory for all five runs')
    root = parser.parse_args().directory.expanduser().resolve()
    if root.exists():
        parser.error(f'{root} already exists. Choose a new directory.')
    root.mkdir(parents=True)
    for i in range(1, RUN_COUNT + 1):
        output = root / f'run_{i:02d}'
        print(f'\nStarting run {i}/{RUN_COUNT} in {output}', flush=True)
        try:
            result = launch_once(output)
        except (RuntimeError, subprocess.TimeoutExpired) as exc:
            print(f'Launch stopped: {exc}', flush=True)
            return 1
        if result['error']:
            print(f"Navigation stopped: {result['error']}", flush=True)
            return 1

    return report(root)
