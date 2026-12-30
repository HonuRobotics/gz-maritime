#!/usr/bin/env python3
# Copyright 2026 Honu Robotics
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
"""
Record the waves, inside the ROS environment.

    python3 record.py BUILD_DIR bins
    python3 record.py BUILD_DIR scaled|shipped [sea state ...]
    python3 record.py BUILD_DIR gazebo

Each seed runs on a core of its own, leaving two free.
"""
from concurrent.futures import ThreadPoolExecutor
import os
import queue
import subprocess
import sys

import common as c
import numpy as np


def run_all(commands):
    """Run commands in parallel, each pinned to one core."""
    cores = sorted(os.sched_getaffinity(0))[2:] or [0]
    free = queue.Queue()
    for core in cores:
        free.put(core)

    def one(command):
        core = free.get()
        try:
            subprocess.run(['taskset', '-c', str(core), *map(str, command)],
                           check=True, stdout=subprocess.DEVNULL)
        finally:
            free.put(core)

    with ThreadPoolExecutor(len(cores)) as pool:
        list(pool.map(one, commands))


def gauge_file(name, tile, grid):
    """Write the gauge positions and return the file."""
    file = c.path(name)
    np.savetxt(file, c.gauges(tile, grid), fmt='%.17g')
    return file


def main():
    """Run the recordings asked for."""
    build, what = sys.argv[1:3]
    states = [int(s) for s in sys.argv[3:]] or list(c.STATES)
    recorder = os.path.join(build, 'wave_recorder')
    os.makedirs(c.DATA, exist_ok=True)
    commands = []
    if what == 'bins':
        for s in states:
            tile, grid = c.tile_grid(s, 'scaled')
            commands.append([recorder, 'bins', repr(c.wind(s)), tile, grid, 1,
                             c.SEEDS, c.path(f'bins_{s}.bin')])
    elif what in ('scaled', 'shipped'):
        for s in states:
            tile, grid = c.tile_grid(s, what)
            at = gauge_file(f'gauges_{what}_{s}.txt', tile, grid)
            dt, steps = c.sampling(s) if s else (0.1, 1000)
            for seed in range(1, (c.SEEDS if s else 1) + 1):
                commands.append(
                    [recorder, 'gauges', s, tile, grid, seed, c.T0, repr(dt),
                     steps, at, c.path(f'{what}_{s}_{seed}.bin')])
    elif what == 'gazebo':
        here = os.path.dirname(os.path.abspath(__file__))
        template = open(os.path.join(here, 'verification.sdf.in')).read()
        for s in [0, *c.STATES]:
            tile, grid = c.tile_grid(s, 'scaled' if s else 'shipped')
            world = template
            for key, value in (('sea_state', s), ('tile', tile),
                               ('grid', grid), ('seed', 1)):
                world = world.replace(f'@{key}@', str(value))
            with open(c.path(f'world_{s}.sdf'), 'w') as out:
                out.write(world)
            at = gauge_file(f'gauges_gazebo_{s}.txt', tile, grid)
            commands.append([os.path.join(build, 'gazebo_recorder'),
                             c.path(f'world_{s}.sdf'), 60, at,
                             c.path(f'gazebo_{s}.bin')])
    else:
        sys.exit(__doc__)
    run_all(commands)

    if what == 'gazebo':
        # The engine alone, at the times Gazebo updated it: where the height
        # changed, plus the first step.
        commands = []
        for s in [0, *c.STATES]:
            rows = np.fromfile(c.path(f'gazebo_{s}.bin')).reshape(-1, 33)
            new = np.any(np.diff(rows[:, 1:17], axis=0) != 0, axis=1)
            keep = np.concatenate([[True], new])
            np.savetxt(c.path(f'times_{s}.txt'), rows[keep, 0], fmt='%.17g')
            tile, grid = c.tile_grid(s, 'scaled' if s else 'shipped')
            commands.append([recorder, 'replay', s, tile, grid, 1,
                             c.path(f'times_{s}.txt'),
                             c.path(f'gauges_gazebo_{s}.txt'),
                             c.path(f'replay_{s}.bin')])
        run_all(commands)


if __name__ == '__main__':
    main()
