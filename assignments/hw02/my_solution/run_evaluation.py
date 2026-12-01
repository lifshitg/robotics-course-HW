#!/usr/bin/env python3
"""Restart Gazebo for each required run and record independent verification."""
import argparse
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time
import uuid

from ament_index_python.packages import get_package_prefix


ROOT = Path(__file__).resolve().parents[3]


def executable(package, name):
    return str(Path(get_package_prefix(package)) / 'lib' / package / name)


def identity(pid):
    try:
        # Start time distinguishes an exited child from a subsequently reused PID.
        fields = (Path('/proc') / str(pid) / 'stat').read_text().rsplit(')', 1)[1].split()
        return None if fields[0] == 'Z' else fields[19]
    except FileNotFoundError:
        return None


def descendants(pid):
    rows = subprocess.check_output(['ps', '-eo', 'pid=,ppid='], text=True).splitlines()
    parents = [tuple(map(int, row.split())) for row in rows]
    pending = [pid]
    children = {}
    while pending:
        parent = pending.pop()
        for child, ppid in parents:
            if ppid == parent:
                children[child] = identity(child)
                pending.append(child)
    return children


def stop(process):
    children = descendants(process.pid) if process.poll() is None else {}
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=20)
        except subprocess.TimeoutExpired:
            process.terminate()
            process.wait(timeout=10)
    for pid, started in reversed(children.items()):
        if started is not None and identity(pid) == started:
            try:
                os.kill(pid, signal.SIGTERM)
                print(f'Stopping owned leftover subprocess PID {pid}', flush=True)
            except ProcessLookupError:
                continue
    deadline = time.monotonic() + 5
    while any(started is not None and identity(pid) == started
              for pid, started in children.items()):
        if time.monotonic() >= deadline:
            raise RuntimeError('Owned subprocess did not stop after SIGTERM; inspect process logs')
        time.sleep(0.05)


def checked(command, filename, environment, timeout):
    with filename.open('w') as log:
        process = subprocess.Popen(command, cwd=ROOT, env=environment, stdout=log,
                                   stderr=subprocess.STDOUT)
        try:
            returncode = process.wait(timeout=timeout)
            if returncode:
                raise subprocess.CalledProcessError(returncode, command)
        finally:
            stop(process)


def evaluate(layout, seed, directory, domain):
    directory.mkdir(parents=True, exist_ok=True)
    environment = dict(os.environ, ROS_DOMAIN_ID=str(domain),
                       ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                       GZ_PARTITION=f'hw02_eval_{uuid.uuid4().hex}')
    observer = None
    with (directory / 'simulation.log').open('w') as sim_log:
        simulation = subprocess.Popen(
            ['ros2', 'launch', 'hw02_sim', 'simulation.launch.py',
             f'layout:={layout}', 'gui:=false'],
            cwd=ROOT, env=environment, stdout=sim_log, stderr=subprocess.STDOUT)
        try:
            checked([executable('hw02_sim', 'readiness_demo')],
                    directory / 'readiness.log', environment, 60)
            if simulation.poll() is not None:
                raise RuntimeError(f'{layout}: simulation exited during readiness')
            with (directory / 'observer.log').open('w') as observer_log:
                observer = subprocess.Popen(
                    [executable('hw02_sim', 'check_navigation'),
                     '--layout', layout, '--timeout', '240'],
                    cwd=ROOT, env=environment, stdout=observer_log, stderr=subprocess.STDOUT)
                # Discover the observer before the planner can publish or move.
                time.sleep(2)
                checked([executable('hw02_planner', 'plan'), '--seed', str(seed),
                         '--output-dir', str(directory)],
                        directory / 'planner.log', environment, 240)
                if observer.wait(timeout=20) != 0:
                    raise RuntimeError(f'{layout} seed {seed}: independent observer failed')
            metrics = json.loads((directory / 'metrics.json').read_text())
            expected = 'no_path_found' if layout == 'blocked' else 'completed'
            if metrics['status'] != expected:
                raise RuntimeError(f'Expected {expected}, received {metrics["status"]}')
            metrics.update(layout=layout, readiness_passed=True, observer_passed=True,
                           observer=(directory / 'observer.log').read_text().strip())
            (directory / 'metrics.json').write_text(json.dumps(metrics, indent=2) + '\n')
            return metrics
        finally:
            if observer is not None:
                stop(observer)
            stop(simulation)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--layout', choices=['all', 'wide', 'mixed', 'blocked'], default='all')
    parser.add_argument('--seeds', type=int, nargs='+', default=[0, 1, 2])
    parser.add_argument('--domain-base', type=int, default=160)
    parser.add_argument('--output-dir', type=Path,
                        default=ROOT / 'build/hw02/evaluation',
                        help='Working directory for simulation and process logs')
    parser.add_argument('--results-dir', type=Path,
                        default=Path(__file__).resolve().parent / 'results',
                        help='Submitted figures and metrics (without build/process logs)')
    options = parser.parse_args()
    layouts = ['wide', 'mixed', 'blocked'] if options.layout == 'all' else [options.layout]
    runs = [(layout, seed) for layout in layouts
            for seed in ([0] if layout == 'blocked' else options.seeds)]
    if options.domain_base < 0 or options.domain_base + len(runs) > 232:
        parser.error('Choose unused ROS domain IDs in the range 0..231')
    results = []
    try:
        for index, (layout, seed) in enumerate(runs):
            print(f'Running {layout}, seed {seed} (fresh world)', flush=True)
            directory = (options.output_dir / f'{layout}_seed{seed}').resolve()
            result = evaluate(layout, seed, directory, options.domain_base + index)
            results.append(result)
            saved = options.results_dir / directory.name
            saved.mkdir(parents=True, exist_ok=True)
            for name in ('plan.png', 'metrics.json'):
                shutil.copy2(directory / name, saved / name)
            print(f'PASS: {layout}, seed {seed}; {result["observer"]}', flush=True)
        (options.results_dir / 'summary.json').write_text(json.dumps(results, indent=2) + '\n')
        return 0
    except (subprocess.SubprocessError, RuntimeError, OSError) as error:
        print(f'FAIL: {error}; inspect per-run logs under {options.output_dir}', file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print('Interrupted; cancelling planner and stopping verification processes', file=sys.stderr)
        return 130


if __name__ == '__main__':
    raise SystemExit(main())
