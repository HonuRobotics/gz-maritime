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

    python3 record.py BUILD_DIR pms|tma|jonswap bins
    python3 record.py BUILD_DIR pms|tma|jonswap chosen|fixed [sea state ...]
    python3 record.py BUILD_DIR pms|tma|jonswap gazebo

For tma, 'fixed' includes the world without a sea state, -1.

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
    build, spectrum, what = sys.argv[1:4]
    # What each spectrum adds: a flat sea, or a world with nothing set.
    extra = {'pms': [0], 'tma': [c.DEFAULT]}.get(spectrum, [])
    states = [int(s) for s in sys.argv[4:]] or [
        *c.STATES, *(extra if what == 'fixed' else [])]
    recorder = os.path.join(build, 'wave_recorder')
    os.makedirs(c.DATA, exist_ok=True)
    commands = []
    if spectrum != 'pms':
        subprocess.run([recorder, 'gammas', '1', str(c.SEEDS),
                        c.path('gammas.txt')], check=True)
    if what == 'bins':
        for s in states:
            tile, grid = c.tile_grid(s, 'chosen', spectrum)
            commands.append([recorder, 'bins', spectrum, repr(c.wind(s)),
                             repr(c.developed_fetch(c.wind(s)) / 1e3),
                             repr(tile), grid, 1, c.SEEDS,
                             c.path(c.case('bins', s, spectrum) + '.bin')])
    elif what in ('chosen', 'fixed'):
        for s in states:
            tile, grid = c.tile_grid(s, what, spectrum)
            name = c.case(what, s, spectrum)
            at = gauge_file(f'gauges_{name}.txt', tile, grid)
            dt, steps = c.sampling(s, spectrum) if s else (0.1, 1000)
            # Ask only for what the case is about; the engine has the rest.
            ask = (0, 0) if what == 'chosen' or s == c.DEFAULT else (
                tile, grid)
            named = 'auto' if s == c.DEFAULT or spectrum == 'pms' else spectrum
            for seed in range(1, (c.SEEDS if s else 1) + 1):
                commands.append(
                    [recorder, 'gauges', named, s, *ask, seed, c.T0, repr(dt),
                     steps, at, c.path(f'{name}_{seed}.bin')])
    elif what == 'gazebo':
        here = os.path.dirname(os.path.abspath(__file__))
        template = open(os.path.join(here, 'verification.sdf.in')).read()
        for s in [*extra, *c.STATES]:
            tile, grid = c.tile_grid(
                s, 'fixed' if s == c.DEFAULT else 'chosen', spectrum)
            name = c.case('gazebo', s, spectrum)
            named = '' if s == c.DEFAULT or spectrum == 'pms' else (
                f'<spectrum>{spectrum}</spectrum>')
            world = template
            for key, value in (('sea_state', s), ('seed', 1),
                               ('spectrum', named)):
                world = world.replace(f'@{key}@', str(value))
            with open(c.path(f'world_{name}.sdf'), 'w') as out:
                out.write(world)
            at = gauge_file(f'gauges_{name}.txt', tile, grid)
            commands.append([os.path.join(build, 'gazebo_recorder'),
                             c.path(f'world_{name}.sdf'), 60, at,
                             c.path(f'{name}.bin')])
    else:
        sys.exit(__doc__)
    run_all(commands)

    if what == 'gazebo':
        # The engine alone, at the times Gazebo updated it: where the height
        # changed, plus the first step.
        commands = []
        for s in [*extra, *c.STATES]:
            name = c.case('gazebo', s, spectrum)
            named = 'auto' if s == c.DEFAULT else spectrum
            rows = np.fromfile(c.path(f'{name}.bin')).reshape(-1, 33)
            new = np.any(np.diff(rows[:, 1:17], axis=0) != 0, axis=1)
            keep = np.concatenate([[True], new])
            np.savetxt(c.path(f'times_{name}.txt'), rows[keep, 0], fmt='%.17g')
            commands.append([recorder, 'replay', named, s, 0, 0, 1,
                             c.path(f'times_{name}.txt'),
                             c.path(f'gauges_{name}.txt'),
                             c.path(f'replay_{name}.bin')])
        run_all(commands)


if __name__ == '__main__':
    main()
