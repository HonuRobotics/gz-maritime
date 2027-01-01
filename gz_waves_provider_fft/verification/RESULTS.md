# Results: verification of the FFT wave field

Pierson-Moskowitz (PM), TMA and JONSWAP, run 2026-12-30. The method is in [PLAN.md](PLAN.md) and the commands are in [README.md](README.md). The first run found the problems listed under [What changed](#what-changed). These are the results after fixing them, with Ehukai 0.0.5.

**The processing is consistent.** A world that sets only `<sea_state>` gets a sea whose measured spectrum follows the PM spectrum specified, at sea states 1, 3, 5 and 7. Sea state 0 is exactly flat. Gazebo gives the same heights as the engine alone.

The same holds for [TMA](#tma) and [JONSWAP](#jonswap), and for a world that sets nothing. The sections before it are about PM.

## With only a sea state

![Measured and specified spectra on the tile the engine chooses](figures/overview_chosen.png)

The engine chooses the PM spectrum, a tile of 8 peak wavelengths and 256 points a side. Each curve is the mean of 32 seeds and 16 gauges. The vertical scale is normalized so that the panels compare.

| Sea state | Tile (m) | Hs (m), measured / specified | Peak period (s), measured / specified | Mean period (s), measured / specified |
|---|---|---|---|---|
| 1 | 15.5 | 0.049 ± 0.001 / 0.049 | 1.07 / 1.06 | 0.85 / 0.86 |
| 3 | 271 | 0.868 ± 0.012 / 0.863 | 4.57 / 4.45 | 3.60 / 3.59 |
| 5 | 1007 | 3.22 ± 0.04 / 3.21 | 8.62 / 8.58 | 6.93 / 6.91 |
| 7 | 2323 | 7.41 ± 0.10 / 7.40 | 12.96 / 13.04 | 10.47 / 10.50 |

All three numbers are computed the same way from both spectra, between 0.5 and 2.8 times the peak frequency. The specified values are therefore a little below the sea-state table's. The peak period is an energy-weighted average around the peak, steadier than the highest point but slightly shorter. The ± is the 90% confidence interval of the mean over seeds. A single seed's Hs varies by about 4%.

The dashed line, "Expected on this tile", is the specified spectrum after two effects that are not errors of the wave model. A repeating tile holds only waves that fit it a whole number of times, and that are at least two grid points long, so the smooth spectrum becomes a set of separate waves. The estimate then spreads each of them over a narrow band of frequencies. The line is computed from the specified spectrum alone, without any measurement. Measured against dashed checks the processing; dashed against black shows what the tile and grid cost.

The ripple near the peak is the tile: 8 wavelengths hold few separate waves there, and the dashed line ripples too. On a tile of 16 peak wavelengths, run before the changes, the curves were smooth and within 7% of PM at every frequency.

Each sea state on its own, with every seed and the ratio: [1](figures/chosen_1.png), [3](figures/chosen_3.png), [5](figures/chosen_5.png), [7](figures/chosen_7.png).

## On a fixed 200 m tile

![Measured and specified spectra on a 200 m tile](figures/overview_fixed.png)

This is the tile and grid (128 points) that every world had before, and that a world without a sea state still has.

| Sea state | Hs (m), measured / specified | Mean period (s), measured / specified | What happens |
|---|---|---|---|
| 1 | 0.014 / 0.049 | 1.41 / 0.86 | The 1.56 m spacing cannot hold the 1.9 m peak waves |
| 3 | 0.848 / 0.863 | 3.57 / 3.59 | Matches |
| 5 | 3.14 / 3.21 | 6.96 / 6.91 | Right on average, but only a few separate waves |
| 7 | 6.24 / 7.40 | 9.51 / 10.50 | The 290 m peak waves are longer than the tile |

The measured curve follows what the grid can hold, so this is a limit of the grid and not an error in the processing.

Each sea state on its own: [1](figures/fixed_1.png), [3](figures/fixed_3.png), [5](figures/fixed_5.png), [7](figures/fixed_7.png).

## Sea state 0

16 gauges, 1000 samples each: every height, of the elevation and of the drawn surface, is exactly 0.

## Gazebo

A headless world with only a sea state ran for 60 s at each one. At every 2 ms step, all 16 gauges had exactly the height the engine alone gives for the latest update, a difference of 0. The heights hold still between updates, which come every 34 ms: the 30 Hz of `<update_rate>` rounded up to whole steps.

## The drawn surface

![Spectra of the elevation and of the drawn surface](figures/drawn_surface.png)

`SurfaceHeight`, the surface vehicles float on, includes the horizontal displacement that sharpens the crests. Its Hs is about 1% lower than the elevation's and its mean period about 1% longer.

The gauges are on grid points. Between them the engine interpolates, which smooths the short waves. By calculation, on the tile it chooses, Hs averaged over all positions is 1.7% lower for PM and 1.2% lower for TMA.

## TMA

![Measured and specified TMA spectra on the tile the engine chooses](figures/tma_overview_chosen.png)

These worlds set `<sea_state>` and `<spectrum>tma</spectrum>`. The specified spectrum is written from the published formulas (Hasselmann et al. 1973, Bouws et al. 1985), scaled to the Hs of the sea state. Ehukai draws the sharpness of the peak from the seed, so each seed is compared with its own spectrum.

| Case | Tile (m), points | Hs (m), measured / specified | Peak period (s), measured / specified | Mean period (s), measured / specified |
|---|---|---|---|---|
| Sea state 1 | 15.5, 256 | 0.049 ± 0.001 / 0.050 | 1.11 / 1.10 | 0.92 / 0.92 |
| Sea state 3 | 271, 256 | 0.873 ± 0.016 / 0.869 | 4.66 / 4.62 | 3.86 / 3.84 |
| Sea state 5 | 1007, 256 | 3.22 ± 0.06 / 3.23 | 8.86 / 8.90 | 7.40 / 7.40 |
| Sea state 7 | 2323, 256 | 7.53 ± 0.14 / 7.44 | 13.41 / 13.43 | 11.00 / 10.99 |
| Nothing set (5 s `<period>`) | 200, 128 | 0.98 ± 0.03 / 1.00 | 4.97 / 4.96 | 4.09 / 4.12 |

Each on its own: [1](figures/tma_chosen_1.png), [3](figures/tma_chosen_3.png), [5](figures/tma_chosen_5.png), [7](figures/tma_chosen_7.png), [nothing set](figures/tma_default.png). The fixed 200 m tile has the same effect as for PM ([figure](figures/tma_overview_fixed.png)).

The peak is at the period of the sea state, where PM has it, and it is sharper ([figure](figures/tma_against_sea_state.png)).

As a check on scatter, 2 of the 21 frequency bands are outside the 90% confidence interval at each of the four sea states, for PM and for TMA alike, which is what chance gives. Inside Ehukai, the variance is 0.97 to 1.03 times the specified one, and no draws are tied. Gazebo's heights are the engine's, with a difference of 0, in all five worlds.

## JONSWAP

JONSWAP is TMA without the depth factor, and TMA uses its code, so this is a shorter check: the tile the engine chooses, Ehukai's bins, and Gazebo.

| Sea state | Hs (m), measured / specified | Peak period (s), measured / specified | Mean period (s), measured / specified |
|---|---|---|---|
| 1 | 0.049 ± 0.001 / 0.050 | 1.11 / 1.10 | 0.92 / 0.92 |
| 3 | 0.873 ± 0.016 / 0.869 | 4.66 / 4.62 | 3.86 / 3.84 |
| 5 | 3.22 ± 0.06 / 3.23 | 8.86 / 8.90 | 7.41 / 7.41 |
| 7 | 7.53 ± 0.14 / 7.45 | 13.49 / 13.53 | 11.25 / 11.26 |

It matches at every sea state ([figure](figures/jonswap_overview_chosen.png)), with 2 of the 21 bands outside the confidence interval, as for the others. The depth makes a difference only at sea state 7. Gazebo's heights are the engine's, with a difference of 0.

## What changed

| | Before | Now |
|---|---|---|
| Spectrum of a sea state | TMA, whose peak is not at the sea state's period | PM, unless the world names one |
| Tile and grid of a sea state | 200 m, 128 | 8 peak wavelengths, 256, unless the world sets them |
| Height of Ehukai's waves | Hs twice too high: variance 3.97 to 4.09 times the specified one | Variance 0.97 to 1.03 times |
| Hs in `FFTWaveSimulation` | Each sea measured and forced to the target | From the spectrum. TMA and JONSWAP get a scale computed from theirs |
| Waves mirrored about the wind | A third had tied random draws | None |
| Peak period of TMA and JONSWAP | From a fixed fetch of 300 km: 4.6 s at sea state 1, which asks for 1.1 s, and 7.6 s with nothing set, for 5 s | The one asked for, unless the world sets `<fetch>` |
| Sharpness of the TMA and JONSWAP peak | Repeated about every 12 seeds, between 2.4 and 4.2 | Random, 1.3 to 4.8 over 32 seeds |
| Depth factor of TMA | A fitted curve, up to 14% low below the peak of high seas | Linear wave theory |

The factor of 2 was in the original EncinoWaves code. It stored the height of each cosine wave as its Fourier coefficient, and the inverse transform adds the mirror image of each coefficient, which doubles the wave. This answers ehukai issue #4.

The averages over 24 seeds of Hs are within 2% of the target for PM, JONSWAP and TMA at all four sea states.

Consequences to know about:

- Every existing seed gives a different sea.
- **A world without a sea state** keeps TMA on a 200 m tile, 5 wavelengths of the default 5 s waves. Hs, no longer forced, varies by 8% between seeds. Its waves are shorter than before: 5 s, where they were 7.6 s.
- The fetch also sets how widely the waves spread around the wind, for PM too. The spread now follows the sea's own peak. This verification does not cover direction.
- A wave update takes about 1.5 ms instead of 0.4 ms on four cores.
- At sea states 5 and 7 the shortest waves are now 7.9 m and 18 m, where they were 3.1 m, so the water is smoother up close.
- At sea state 1 the tile repeats every 15.5 m, and the drawn water has a point only every 1 m, too few for waves of 1.9 m.

The last two are to be looked at in Gazebo.

## The analysis itself

Run on a synthetic record of known spectrum, it recovers the spectrum to within 2% ([figure](figures/check_right.png)). With the height 20% too high, the ratio sits at 1.44, as it should ([figure](figures/check_wrong.png)).
