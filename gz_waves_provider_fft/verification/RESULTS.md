# Results: verification of the FFT wave field

Phase 1, Pierson-Moskowitz (PM), run 2026-12-30 with Ehukai 0.0.4. The method is in [PLAN.md](PLAN.md) and the commands are in [README.md](README.md).

**The processing is consistent.** On a tile scaled to the waves, the spectrum measured from the surface height matches the PM spectrum specified, at sea states 1, 3, 5 and 7. Sea state 0 is exactly flat. Gazebo gives the same heights as the engine alone.

**The default tile is not enough for most sea states.** With 200 m and 128 points, only sea state 3 matches. Hs is right at every sea state, but the wave periods are wrong at 1 and 7.

## Scaled tile

![Measured and specified spectra on the scaled tile](figures/overview_scaled.png)

The tile is 16 peak wavelengths with 256 points a side. Each curve is the mean of 32 seeds and 16 gauges. The vertical scale is normalized so that the panels compare.

| Sea state | Tile (m) | Hs (m), measured / specified | Peak period (s), measured / specified | Mean period (s), measured / specified | Ratio of the spectra |
|---|---|---|---|---|---|
| 1 | 31 | 0.050 / 0.049 | 1.06 / 1.06 | 0.86 / 0.86 | 1.00 to 1.04 |
| 3 | 542 | 0.872 / 0.863 | 4.48 / 4.45 | 3.59 / 3.59 | 0.99 to 1.05 |
| 5 | 2014 | 3.24 / 3.21 | 8.64 / 8.58 | 6.94 / 6.91 | 0.98 to 1.07 |
| 7 | 4647 | 7.46 / 7.40 | 12.95 / 13.04 | 10.47 / 10.50 | 0.99 to 1.06 |

All three numbers are computed the same way from both spectra, between 0.5 and 2.8 times the peak frequency. The specified values are therefore a little below the sea-state table's. The peak period is an energy-weighted average around the peak, steadier than the highest point but slightly shorter.

The measured spectrum is about 2% high throughout. The grid holds 97.7% of the specified variance, and the engine rescales the sea to the full Hs, which spreads the missing 2.3% over the waves the grid does hold.

Each sea state on its own, with every seed and the ratio: [1](figures/scaled_1.png), [3](figures/scaled_3.png), [5](figures/scaled_5.png), [7](figures/scaled_7.png).

## Default tile

![Measured and specified spectra on the default tile](figures/overview_shipped.png)

| Sea state | Hs (m), measured / specified | Peak period (s), measured / specified | Mean period (s), measured / specified | What happens |
|---|---|---|---|---|
| 1 | 0.050 / 0.049 | 1.42 / 1.06 | 1.41 / 0.86 | The 1.56 m spacing cannot hold the 1.9 m peak waves. All the energy goes into the longer waves that fit. |
| 3 | 0.870 / 0.863 | 4.58 / 4.45 | 3.59 / 3.59 | Matches, with fewer separate waves near the peak. |
| 5 | 3.22 / 3.21 | 9.13 / 8.58 | 6.68 / 6.91 | Right on average, but a few separate waves instead of a continuous spectrum. |
| 7 | 7.33 / 7.40 | 11.35 / 13.04 | 8.91 / 10.50 | The 290 m peak waves are longer than the tile. Most of the energy is in one 200 m wave. |

The measured curve follows what the grid can hold, so this is a limit of the grid and not an error in the processing. At sea states 1 and 7 the rescaling to Hs also raises the waves that remain. It hides the problem from any check of Hs.

Each sea state on its own: [1](figures/shipped_1.png), [3](figures/shipped_3.png), [5](figures/shipped_5.png), [7](figures/shipped_7.png).

## Sea state 0

16 gauges, 1000 samples each: every height, of the elevation and of the drawn surface, is exactly 0.

## Gazebo

A headless world ran each sea state for 60 s. At every 2 ms step, all 16 gauges had exactly the height the engine alone gives for the latest update, a difference of 0. The heights hold still between updates, which come every 34 ms: the 30 Hz of `<update_rate>` rounded up to whole steps.

## The drawn surface

![Spectra of the elevation and of the drawn surface](figures/drawn_surface.png)

`SurfaceHeight`, the surface vehicles float on, includes the horizontal displacement that sharpens the crests. Its Hs is about 2% lower than the elevation's and its mean period about 1.5% longer.

## Inside Ehukai

- **Its spectrum function is right.** It agrees with PM written independently to 0.6%, which is the rounding of its published constants. The dispersion relation agrees to within single precision.
- **Its waves are twice too high.** The height variance is 3.97 to 4.09 times the specified one at the four sea states, so Hs is a factor of 2 too high. This answers ehukai issue #4. `FFTWaveSimulation` rescales the height, so Gazebo is not affected, but any other user of Ehukai is.
- **Waves running straight across the wind are low by half.** Their variance is about 2 times the specified one where all others get 4. They hold less than 1% of the variance, so the effect here is negligible.
- **Some random draws are tied.** For a third of the waves, the wave mirrored about the wind has the opposite amplitude, where the two should be independent. The seeds of the two bins are related. I found no effect on the variance along or away from the wind axis. It could matter for a study of wave direction.

## The analysis itself

Run on a synthetic record of known spectrum, it recovers the spectrum to within 2% ([figure](figures/check_right.png)). With the height 20% too high, the ratio sits at 1.44, as it should ([figure](figures/check_wrong.png)).

## For discussion

1. The default tile: whether `<sea_state>` should also choose the tile and grid size. % CLAUDE: yes.  Let's make that change in the same PR.
2. The factor of 2 in Ehukai: whether to fix it there. The rescaling in `FFTWaveSimulation` would absorb the change. % CLAUDE: Why is the factor of 2 in Ehukai?   If it is a mistake, we should fix it both in Ehukai and in FFTWaveSimulaiton.  We want Ehukai to be "correct" and useful elsewhere. 
3. The tied draws in Ehukai: fixing them changes the sea every existing seed gives.% CLAUDE: Present the tradeoffs and we'll decide. 
4. Phase 2, TMA. The plan's prediction still stands: with the default fetch, its peak period at sea state 1 is about 4.6 s, where the sea state asks for 1.1 s. % CLAUDE: Defer for now.
