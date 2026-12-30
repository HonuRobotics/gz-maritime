#!/usr/bin/env python3
# Copyright 2026 Honu Robotics
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
"""
Estimate the spectrum from the recorded heights and draw the figures.

    python3 analyze.py OUT_DIR check            # known synthetic records
    python3 analyze.py OUT_DIR chosen|fixed   # the engine's records
    python3 analyze.py OUT_DIR gazebo           # Gazebo against the engine
"""
import os
import sys

import common as c
import matplotlib
import numpy as np
from scipy import signal
from scipy.stats import t as student
import spectra

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402, I100

SEGMENT = 40 * 16  # samples: 40 Tp
BLUE, ORANGE, INK, MUTED, GRID = (
    '#2a78d6', '#eb6834', '#0b0b0b', '#52514e', '#e1e0d9')
plt.rcParams.update({
    'font.size': 10, 'axes.edgecolor': MUTED, 'axes.labelcolor': INK,
    'xtick.color': MUTED, 'ytick.color': MUTED, 'axes.spines.top': False,
    'axes.spines.right': False, 'axes.grid': True, 'grid.color': GRID,
    'grid.linewidth': 0.6, 'svg.fonttype': 'none'})


def estimate(eta, dt):
    """Return w and S(w), one-sided, averaged over the gauges (columns)."""
    f, s = signal.welch(eta, 1 / dt, 'hann', SEGMENT, axis=0,
                        detrend='constant', scaling='density')
    return 2 * np.pi * f, s.mean(axis=1) / (2 * np.pi)


def as_measured(lines_w, lines_e, w, dt):
    """Return what `estimate` gives for waves of these w and variances."""
    window = signal.get_window('hann', SEGMENT)
    fine = 16
    spec = np.abs(np.fft.rfft(window, SEGMENT * fine)) ** 2
    dw = w[1] / fine
    kernel = np.concatenate([spec[8 * fine:0:-1], spec[:8 * fine + 1]])
    kernel /= kernel.sum() * dw
    edges = (np.arange(len(w) * fine + 1) - 0.5) * dw
    energy, _ = np.histogram(lines_w, edges, weights=lines_e)
    return np.convolve(energy, kernel, 'same')[::fine]


def numbers(w, s, wp):
    """Return Hs, Tp and the mean period Tm02 over 0.5 .. 2.8 wp."""
    use = (w > 0.5 * wp) & (w < 2.8 * wp)
    w, s = w[use], s[..., use]
    m0 = np.trapz(s, w)
    m2 = np.trapz(s * w ** 2, w)
    peak = np.trapz(s ** 4 * w, w) / np.trapz(s ** 4, w)
    return np.array([4 * np.sqrt(m0), 2 * np.pi / peak,
                     2 * np.pi * np.sqrt(m0 / m2)])


def interval(x):
    """Return the mean over seeds and the half width of its 90% interval."""
    n = len(x)
    return x.mean(0), student.ppf(0.95, n - 1) * x.std(0, ddof=1) / n ** 0.5


def settings(state, tiles):
    """Return the tile and grid settings, for a title."""
    tile, grid = c.tile_grid(state, tiles)
    size = f'{tile:.1f}' if tile < 100 else f'{tile:.0f}'
    return (f'{size} m tile, {grid} × {grid} points, '
            f'{tile / grid:.2g} m apart')


def figure(state, w, seeds, grid_s, name, title, out,
           expected='Expected on this tile'):
    """Draw a sea state's two panels and return a row for the table."""
    wp = 2 * np.pi / c.peak_period(state)
    spec = spectra.pierson_moskowitz(w, c.wind(state))
    mean, half = interval(seeds)
    show = (w > 0.45 * wp) & (w < 3 * wp)
    # Energy in bands of 0.1 wp, for the ratio.
    edges = np.arange(0.65, 2.76, 0.1) * wp
    index = np.digitize(w, edges)
    bands = range(1, len(edges))
    summed = np.stack([seeds[:, index == b].sum(1) for b in bands], 1)
    spec_b = np.array([spec[index == b].sum() for b in bands])
    grid_b = np.array([grid_s[index == b].sum() for b in bands])
    ratio, ratio_half = interval(summed / spec_b)
    centers = (edges[1:] + edges[:-1]) / 2

    fig, (top, low) = plt.subplots(
        2, 1, figsize=(7.2, 6), sharex=True, height_ratios=(3, 2)) \
        if matplotlib.__version_info__ >= (3, 6) else plt.subplots(
        2, 1, figsize=(7.2, 6), sharex=True,
        gridspec_kw={'height_ratios': (3, 2)})
    for i, s in enumerate(seeds):
        top.plot(w[show], s[show], color=BLUE, lw=0.5, alpha=0.18,
                 label='Measured, one seed' if i == 0 else None)
    top.fill_between(w[show], (mean - half)[show], (mean + half)[show],
                     color=BLUE, alpha=0.3, lw=0,
                     label='90% confidence of the mean')
    top.plot(w[show], mean[show], color=BLUE, lw=2,
             label=f'Measured, mean of {len(seeds)} seeds')
    top.plot(w[show], spec[show], color=INK, lw=1.8, label='Specified')
    top.plot(w[show], grid_s[show], color=ORANGE, lw=1.6, ls='--',
             label=expected)
    limit = 1.25 * max((mean + half)[show].max(), spec.max())
    top.set_ylim(0, limit)
    top.set_ylabel('S(ω), m² s/rad')
    legend = top.legend(frameon=False, fontsize=9)
    legend.get_lines()[0].set(alpha=0.6, lw=1)
    top.set_title(title, loc='left', fontsize=11, color=INK, pad=14)
    low.axhline(1, color=INK, lw=1.8)
    low.fill_between(centers, ratio - ratio_half, ratio + ratio_half,
                     color=BLUE, alpha=0.3, lw=0)
    low.plot(centers, ratio, color=BLUE, lw=2, marker='o', ms=4)
    low.plot(centers, grid_b / spec_b, color=ORANGE, lw=1.6, ls='--')
    low.set_ylim(0, max(2, min(4, 1.1 * np.nanmax(ratio + ratio_half))))
    low.set_ylabel('Measured / specified')
    low.set_xlabel('ω, rad/s')
    fig.align_ylabels()
    fig.tight_layout()
    fig.savefig(os.path.join(out, name + '.png'), dpi=110)
    plt.close(fig)

    want = numbers(w, spec, wp)
    each = np.array([numbers(w, s, wp) for s in seeds])
    got = numbers(w, mean, wp)
    _, spread = interval(each)
    print('  %-8s Hs %.3f/%.3f+-%.3f  Tp %.2f/%.2f+-%.2f  Tm02 '
          '%.2f/%.2f+-%.2f  ratio %.2f..%.2f  outside band %d/%d' % (
              name, got[0], want[0], spread[0], got[1], want[1], spread[1],
              got[2], want[2], spread[2], ratio.min(), ratio.max(),
              (np.abs(ratio - grid_b / spec_b) > ratio_half).sum(),
              len(ratio)))


def check(out):
    """Run the estimate on records whose spectrum is known."""
    state = 3
    dt, steps = c.sampling(state)
    rng = np.random.default_rng(7)
    n = steps * 4
    dw = 2 * np.pi / (n * dt)
    w = np.arange(n // 2 + 1) * dw
    s = spectra.pierson_moskowitz(w, c.wind(state))
    sigma = np.sqrt(s * dw)  # E|a|^2 = 2 S dw, variance |a|^2 / 2
    records = []
    for _ in range(c.SEEDS):
        a = sigma * (rng.standard_normal((16, w.size)) +
                     1j * rng.standard_normal((16, w.size)))
        # irfft divides by n and gives a bin of value c the amplitude 2|c|/n.
        records.append(np.fft.irfft(a * n / 2, n, axis=1)[:, :steps].T)
    for name, gain, title in (
            ('check_right', 1.0, 'Known record, sea state 3, right height'),
            ('check_wrong', 1.2,
             'Known record, sea state 3, height 20% too high')):
        est = [estimate(gain * r, dt) for r in records]
        w_est = est[0][0]
        figure(state, w_est, np.array([e[1] for e in est]),
               as_measured(w, s * dw, w_est, dt), name, title, out,
               'Expected from the estimate')


def engine(out, tiles):
    """Draw the engine's records for one kind of tile."""
    for state in c.STATES:
        dt, steps = c.sampling(state)
        est = []
        drawn = []
        for seed in range(1, c.SEEDS + 1):
            data = np.fromfile(c.path(f'{tiles}_{state}_{seed}.bin'))
            data = data.reshape(steps, 32)
            w, s = estimate(data[:, :16], dt)
            est.append(s)
            drawn.append(estimate(data[:, 16:], dt)[1])
        tile, grid = c.tile_grid(state, tiles)
        _, _, lw, ahead, back = spectra.lattice(state, tile, grid)
        held = as_measured(lw.ravel(), (ahead + back).ravel(), w, dt)
        figure(state, w, np.array(est), held, f'{tiles}_{state}',
               f'Sea state {state}: {settings(state, tiles)}', out)
        wp = 2 * np.pi / c.peak_period(state)
        print('      drawn surface: Hs %.3f Tp %.2f Tm02 %.2f' % tuple(
            numbers(w, np.mean(drawn, 0), wp)))
        mean, half = interval(np.array(est))
        np.savez(c.path(f'mean_{tiles}_{state}.npz'), w=w, mean=mean,
                 half=half, held=held, drawn=np.mean(drawn, 0))
    if tiles == 'fixed':
        flat = np.fromfile(c.path('fixed_0_1.bin'))
        print(f'  Sea state 0: {flat.size} heights, largest |height| '
              f'{np.abs(flat).max()} m')


def panels(tiles, draw, name, out):
    """Draw one panel per sea state, with one legend above them."""
    fig, axes = plt.subplots(2, 2, figsize=(8.4, 6.6))
    for ax, state in zip(axes.flat, c.STATES):
        data = np.load(c.path(f'mean_{tiles}_{state}.npz'))
        wp = 2 * np.pi / c.peak_period(state)
        use = (data['w'] > 0.45 * wp) & (data['w'] < 3 * wp)
        x = data['w'][use] / wp
        # In units of m0 / wp, so that the panels share their axes.
        unit = c.HS[state] ** 2 / 16 / wp
        spec = spectra.pierson_moskowitz(data['w'][use], c.wind(state))
        draw(ax, x, {k: data[k][use] / unit for k in data if k != 'w'},
             spec / unit)
        ax.set_title(f'Sea state {state}', loc='left', fontsize=10,
                     fontweight='bold', pad=18)
        ax.text(0, 1.03, settings(state, tiles), transform=ax.transAxes,
                fontsize=8.5, color=MUTED)
        ax.set_ylim(0)
    for ax in axes[1]:
        ax.set_xlabel('Frequency / specified peak frequency')
    for ax in axes[:, 0]:
        ax.set_ylabel('S(ω), scaled')
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, labels, loc='upper center', ncol=len(labels),
               frameon=False, fontsize=9)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    fig.savefig(os.path.join(out, name + '.png'), dpi=130)
    plt.close(fig)


def overview(out, tiles):
    """Draw measured and specified spectra of the four sea states."""
    def draw(ax, x, data, spec):
        ax.fill_between(x, data['mean'] - data['half'],
                        data['mean'] + data['half'], color=BLUE, alpha=0.3,
                        lw=0, label='90% confidence')
        ax.plot(x, data['mean'], color=BLUE, lw=2, label='Measured')
        ax.plot(x, spec, color=INK, lw=1.6, label='Specified')
        ax.plot(x, data['held'], color=ORANGE, lw=1.4, ls='--',
                label='Expected on this tile')
    panels(tiles, draw, f'overview_{tiles}', out)


def drawn_surface(out):
    """Draw the spectra of the elevation and of the drawn surface."""
    def draw(ax, x, data, spec):
        ax.plot(x, spec, color=INK, lw=1.6, label='Specified')
        ax.plot(x, data['mean'], color=BLUE, lw=2, label='Elevation')
        ax.plot(x, data['drawn'], color=ORANGE, lw=1.4, ls='--',
                label='Drawn surface, with chop')
    panels('chosen', draw, 'drawn_surface', out)


def gazebo():
    """Compare Gazebo's heights with the engine's at the same times."""
    for state in (0, *c.STATES):
        rows = np.fromfile(c.path(f'gazebo_{state}.bin')).reshape(-1, 33)
        times = np.atleast_1d(np.loadtxt(c.path(f'times_{state}.txt')))
        alone = np.fromfile(c.path(f'replay_{state}.bin')).reshape(-1, 32)
        at = np.searchsorted(times, rows[:, 0], 'right') - 1
        diff = np.abs(rows[:, 1:] - alone[at]).max(axis=0)
        gap = np.diff(times).mean() if times.size > 1 else float('nan')
        print('  Sea state %d: %d steps, %d updates (every %.4f s), largest '
              'height %.3f m, largest difference %.1e m (elevation), %.1e m '
              '(drawn)' % (state, len(rows), times.size, gap,
                           np.abs(rows[:, 1:17]).max(), diff[:16].max(),
                           diff[16:].max()))


if __name__ == '__main__':
    folder, what = sys.argv[1:3]
    os.makedirs(folder, exist_ok=True)
    if what == 'check':
        check(folder)
    elif what == 'gazebo':
        gazebo()
    else:
        engine(folder, what)
        overview(folder, what)
        if what == 'chosen':
            drawn_surface(folder)
