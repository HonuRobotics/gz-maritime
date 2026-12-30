#!/usr/bin/env python3
# Copyright 2026 Honu Robotics
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
"""Steps 1 and 2: the PM function and the bins inside Ehukai."""
import common as c
import numpy as np
import spectra


def main():
    """Print the comparison for each sea state."""
    for state in c.STATES:
        tile, n = c.tile_grid(state, 'chosen')
        raw = np.fromfile(c.path(f'bins_{state}.bin'), dtype=np.uint8)
        size = n * (n // 2 + 1)
        w = raw[:4 * size].view(np.float32).reshape(n, -1).astype(float)
        density = raw[4 * size:8 * size].view(np.float32).reshape(n, -1)
        seeds = raw[8 * size:].reshape(c.SEEDS, 16 * size + 8)
        h = seeds[:, :16 * size].copy().view(np.complex64).reshape(
            c.SEEDS, 2, n, -1)
        variance = seeds[:, 16 * size:].copy().view(np.float64).ravel()

        _, _, w_ref, ahead, back = spectra.lattice(state, tile, n)
        big = density > 1e-3 * density.max()
        s_ref = spectra.pierson_moskowitz(w, c.wind(state))
        ws = np.linspace(0.3, 60, 600000) * 2 * np.pi / c.peak_period(state)
        s = spectra.pierson_moskowitz(ws, c.wind(state))
        print(f'\nSea state {state}: tile {tile} m, {n} points')
        print('  PM: Hs %.4f m (table %.4f), Tp %.3f s (table %.3f)' % (
            4 * np.sqrt(np.trapz(s, ws)), c.HS[state],
            2 * np.pi / ws[s.argmax()], c.peak_period(state)))
        print('  Ehukai/ours, largest difference: S(w) %.1e, w(k) %.1e' % (
            np.abs(density[big] / s_ref[big] - 1).max(),
            np.abs(w.ravel()[1:] / w_ref.ravel()[1:] - 1).max()))

        # A cosine of variance v has a coefficient of mean square v / 2, and
        # v where the grid stores both members of a pair (first and last kx).
        target = np.stack([ahead, back]) / 2
        target[:, :, 0] *= 4  # lattice() has already halved these
        target[:, :, -1] *= 2
        total = target.sum()
        stored = (np.abs(h) ** 2).sum(axis=(1, 2, 3)) / total
        spec = c.HS[state] ** 2 / 16
        held = (ahead + back).sum() / spec
        ratio = variance / (ahead + back).sum()
        sem = 1.645 / np.sqrt(c.SEEDS)
        print('  Variance the grid holds / specified: %.3f' % held)
        print('  Mean square amplitude / intended: %.3f +- %.3f' % (
            stored.mean(), stored.std(ddof=1) * sem))
        print('  Height variance / specified: %.3f +- %.3f -> Hs x %.3f' % (
            ratio.mean(), ratio.std(ddof=1) * sem, np.sqrt(ratio.mean())))

        # Variance of the waves with kx = 0, averaged over several times.
        spec_0 = (ahead + back)[:, 0].sum()
        got = np.zeros(c.SEEDS)
        for t in np.arange(12) * 7.3 * c.peak_period(state):
            turn = np.exp(-1j * w[:, 0] * t)
            q = h[:, 0, :, 0] * turn + h[:, 1, :, 0] * turn.conj()
            real = (q + np.roll(q[:, ::-1], 1, 1).conj()) / 2
            got += (np.abs(real) ** 2).sum(1) / 12
        print('  Same, for the waves straight across the wind (kx = 0): '
              '%.2f +- %.2f, %.1f%% of the variance' % (
                  got.mean() / spec_0, got.std(ddof=1) * sem / spec_0,
                  100 * spec_0 / (ahead + back).sum()))

        z = h / np.sqrt(np.maximum(target, 1e-300))
        use = np.broadcast_to((target > 1e-6 * target.max()) &
                              np.all(h != 0, axis=0), z.shape)
        a2 = np.abs(z[use]) ** 2
        phase = z[use] / np.abs(z[use])
        both = target > 1e-6 * target.max()
        near = both[:, :, 1:] & both[:, :, :-1]
        corr = np.mean((z[..., 1:] * z[..., :-1].conj())[:, near])
        cseed = np.mean((z[1:] * z[:-1].conj())[:, both])
        rows = np.arange(1, n // 2)
        a, b = z[:, 0, rows], z[:, 0, -rows]
        tied = (np.abs(a + b.conj()) < 0.02 * np.abs(a))[:, both[0, rows]]
        print('  Waves mirrored about the wind with tied draws: %.0f%%' % (
            100 * tied.mean()))
        pair = np.mean((z[:, 0] * z[:, 1].conj())[:, both[0] & both[1]])
        print('  Draws: <a^2> %.3f (1), <a^4> %.2f (3 normal), |<phase>| '
              '%.4f; correlation: neighbor %.4f, seed %.4f, opposite %.4f' % (
                  a2.mean(), (a2 ** 2).mean(), abs(phase.mean()), abs(corr),
                  abs(cseed), abs(pair)))


if __name__ == '__main__':
    main()
