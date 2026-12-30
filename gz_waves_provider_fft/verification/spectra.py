# Copyright 2026 Honu Robotics
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
"""
The specified spectrum, written from the published formulas.

One-sided, over angular frequency: S(w) in m^2 s/rad, whose integral over w
is the variance of the surface height.
"""
import common as c
import numpy as np
from scipy.special import gammaln

DEPTH = 100.0  # m, the engine's default
TENSION = 0.074 / 1000.0  # surface tension over density, m^3/s^2


def pierson_moskowitz(w, wind):
    """Pierson and Moskowitz (1964), wind at 19.5 m."""
    w = np.asarray(w, float)
    s = np.zeros_like(w)
    p = w > 0
    s[p] = (8.1e-3 * c.G ** 2 / w[p] ** 5 *
            np.exp(-0.74 * (c.G / (wind * w[p])) ** 4))
    return s


def dispersion(k):
    """Return w and dw/dk of capillary-gravity waves in finite depth."""
    def w_of(q):
        return np.sqrt((c.G * q + TENSION * q ** 3) * np.tanh(q * DEPTH))
    h = k * 1e-5
    return w_of(k), (w_of(k + h) - w_of(k - h)) / (2 * h)


def hasselmann(w, theta, wind, fetch=300e3):
    """Directional spreading of Hasselmann et al. (1980), per rad."""
    modal = 22 * c.G / wind * (c.G * fetch / wind ** 2) ** -0.33
    r = w / modal
    s = np.where(r > 1, 9.77 * r ** (-2.33 - 1.45 * (wind * modal / c.G -
                                                     1.17)), 6.97 * r ** 4.06)
    log_norm = ((2 * s - 1) * np.log(2) - np.log(np.pi) +
                2 * gammaln(s + 1) - gammaln(2 * s + 1))
    return np.exp(log_norm) * np.abs(np.cos(theta / 2)) ** (2 * s)


def lattice(state, tile, grid):
    """
    Return kx, ky, w and the specified variance of every wave of the grid.

    kx runs over 0 .. N/2 and ky over the FFT order, as Ehukai stores them.
    The variance is given for the direction k and for the opposite one.
    """
    dk = 2 * np.pi / tile
    kx = np.arange(grid // 2 + 1) * dk
    ky = np.fft.fftfreq(grid, 1 / grid) * dk
    ky[grid // 2] = abs(ky[grid // 2])
    kx, ky = np.meshgrid(kx, ky)
    k = np.hypot(kx, ky)
    k[0, 0] = dk
    w, slope = dispersion(k)
    wind = c.wind(state)
    cell = pierson_moskowitz(w, wind) * slope / k * dk ** 2
    theta = np.arctan2(ky, kx)
    ahead = cell * hasselmann(w, theta, wind)
    back = cell * hasselmann(w, theta + np.pi, wind)
    for a in (ahead, back):
        a[0, 0] = 0
        a[:, 0] /= 2  # both ky and -ky are stored for kx = 0
    return kx, ky, w, ahead, back
