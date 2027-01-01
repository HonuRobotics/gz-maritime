# Copyright 2026 Honu Robotics
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
"""
What the recording and the analysis share: the sea states and the cases.

The sea-state heights and relations are written here independently of the
code under test, from the WMO table and the Pierson-Moskowitz relations.
"""
import math
import os

import numpy as np

G = 9.8  # Gazebo's default gravity, m/s^2
HS = {0: 0.0, 1: 0.05, 3: 0.875, 5: 3.25, 7: 7.5}  # WMO band midpoints, m
STATES = (1, 3, 5, 7)

# A world without a sea state, at the plugin's defaults: a 5 s period.
DEFAULT = -1
HS[DEFAULT] = 0.21 * G * (0.879 * 5.0 / (2 * math.pi)) ** 2
SEEDS = 32
T0 = 20.0  # s; the startup ramp (time constant 2 s) is over

DATA = os.environ.get('WAVE_VERIFICATION_DATA') or os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', '..', 'build_wv', 'data')


def wind(state):
    """Return the 19.5 m wind of a fully developed sea of this Hs, m/s."""
    return math.sqrt(HS[state] * G / 0.21)


def developed_fetch(speed):
    """
    Return the fetch, m, the engine uses when the world sets none.

    It is where JONSWAP's peak, 3.5 g / U (g F / U^2)^-0.33 in Hz, reaches
    that of a fully developed sea, 0.879 g / U in rad/s.
    """
    return (2 * math.pi * 3.5 / 0.879) ** (1 / 0.33) * speed ** 2 / G


def peak_period(state, spectrum='pms'):
    """
    Return the peak period of the spectrum, s.

    For 'pms' this is the period the sea state asks for. The peak of 'tma'
    is that of 'jonswap', set by the wind and the fetch (Hasselmann et al.,
    1973).
    """
    if spectrum != 'pms':
        u = wind(state)
        return 1 / (3.5 * G / u * (G * developed_fetch(u) / u ** 2) ** -0.33)
    return 2 * math.pi * wind(state) / (0.879 * G)


def peak_wavelength(state, spectrum='pms'):
    """Return the deep-water wavelength at the peak period, m."""
    return G * peak_period(state, spectrum) ** 2 / (2 * math.pi)


def tile_grid(state, tiles, spectrum='pms'):
    """
    Return (tile in m, points per side).

    'chosen' is what the engine should choose for the sea state, 'fixed' the
    tile and grid it uses without one.
    """
    if tiles == 'fixed' or state == 0:
        return 200.0, 128
    return 8 * peak_wavelength(state, spectrum), 256


def sampling(state, spectrum='pms'):
    """Return (sample period in s, sample count): 16 per Tp for 200 Tp."""
    return peak_period(state, spectrum) / 16, 16 * 200


def gauges(tile, grid):
    """Return 16 points on grid nodes, one at random in each 4 x 4 cell."""
    rng = np.random.default_rng(2026)
    cell = grid // 4
    corner = np.array([(i, j) for i in range(4) for j in range(4)]) * cell
    return (corner + rng.integers(0, cell, (16, 2))) * tile / grid


def case(tiles, state, spectrum='pms'):
    """Return the name of a case, for its files."""
    prefix = '' if spectrum == 'pms' else spectrum + '_'
    return prefix + (f'{tiles}_{state}' if state != DEFAULT else 'default')


def gammas():
    """Return the JONSWAP peak sharpening Ehukai draws for each seed."""
    return np.loadtxt(path('gammas.txt'))


def path(name):
    """Return a file of the data folder."""
    return os.path.join(DATA, name)
