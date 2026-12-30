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


def jonswap(w, wind, gamma):
    """Hasselmann et al. (1973), at the fetch of a fully developed sea."""
    w = np.asarray(w, float)
    x = c.G * c.developed_fetch(wind) / wind ** 2
    peak = 2 * np.pi * 3.5 * c.G / wind * x ** -0.33
    s = np.zeros_like(w)
    p = w > 0
    v = w[p]
    width = np.where(v <= peak, 0.07, 0.09)
    s[p] = (0.076 * x ** -0.22 * c.G ** 2 / v ** 5 *
            np.exp(-1.25 * (peak / v) ** 4) *
            gamma ** np.exp(-((v - peak) / (width * peak)) ** 2 / 2))
    return s


def depth_factor(w):
    """
    Kitaigorodskii's factor for finite depth, from linear wave theory.

    It is k^-3 dk/dw at this depth over the same in deep water, as in Bouws
    et al. (1985). Ehukai solves for kh and uses the closed form.
    """
    k = np.geomspace(1e-7, 1e4, 20000)
    kh = k * DEPTH
    w_k = np.sqrt(c.G * k * np.tanh(kh))
    ratio = np.where(kh < 300, 2 * kh / np.sinh(np.minimum(2 * kh, 600)), 0)
    group = w_k / (2 * k) * (1 + ratio)
    factor = w_k ** 5 / (2 * c.G ** 2 * k ** 3 * group)
    return np.interp(w, w_k, factor)


def tma(w, wind, gamma):
    """Bouws et al. (1985): JONSWAP in finite depth."""
    return jonswap(w, wind, gamma) * depth_factor(w)


def specified(w, state, spectrum='pms', gamma=3.3, scaled=True):
    """
    Return the spectrum specified for a sea state.

    'jonswap' and 'tma' are scaled to the Hs of the sea state, as the engine
    does, unless scaled is False.
    """
    wind = c.wind(state)
    if spectrum == 'pms':
        return pierson_moskowitz(w, wind)
    shape = tma if spectrum == 'tma' else jonswap
    s = shape(w, wind, gamma)
    if scaled:
        fine = np.geomspace(0.2, 200, 20000) * 2 * np.pi / c.peak_period(
            state, spectrum)
        s *= c.HS[state] ** 2 / 16 / np.trapz(shape(fine, wind, gamma), fine)
    return s


def dispersion(k):
    """Return w and dw/dk of capillary-gravity waves in finite depth."""
    def w_of(q):
        return np.sqrt((c.G * q + TENSION * q ** 3) * np.tanh(q * DEPTH))
    h = k * 1e-5
    return w_of(k), (w_of(k + h) - w_of(k - h)) / (2 * h)


def hasselmann(w, theta, wind):
    """Directional spreading of Hasselmann et al. (1980), per rad."""
    modal = 2 * np.pi * 3.5 * c.G / wind * (
        c.G * c.developed_fetch(wind) / wind ** 2) ** -0.33
    r = w / modal
    s = np.where(r > 1, 9.77 * r ** (-2.33 - 1.45 * (wind * modal / c.G -
                                                     1.17)), 6.97 * r ** 4.06)
    log_norm = ((2 * s - 1) * np.log(2) - np.log(np.pi) +
                2 * gammaln(s + 1) - gammaln(2 * s + 1))
    return np.exp(log_norm) * np.abs(np.cos(theta / 2)) ** (2 * s)


def lattice(state, tile, grid, spectrum='pms', gamma=3.3, scaled=True):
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
    density = specified(w, state, spectrum, gamma, scaled)
    cell = density * slope / k * dk ** 2
    theta = np.arctan2(ky, kx)
    ahead = cell * hasselmann(w, theta, wind)
    back = cell * hasselmann(w, theta + np.pi, wind)
    for a in (ahead, back):
        a[0, 0] = 0
        a[:, 0] /= 2  # both ky and -ky are stored for kx = 0
    return kx, ky, w, ahead, back
