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

## Proposed changes

Nothing here has been implemented. The questions are in [Decisions needed](#decisions-needed).

### 1. `<sea_state>` chooses the tile and grid

Agreed, in the same PR as this verification. A `<tile_size>` or `<grid_size>` in the world would still take precedence.

The choice is a trade between three things. A larger tile holds more separate waves and repeats less often, a finer grid holds shorter waves, and the cost follows the number of points.

| Choice | Variance held | Repeats every | Shortest wave at sea states 1, 3, 5, 7 (m) | Time per update |
|---|---|---|---|---|
| Today: 200 m, 128 | 8%, 98%, 101%, 76% | 200 m | 3.1 at all | 0.4 ms |
| 16 peak wavelengths, 256 (as verified) | 98% | 16 waves | 0.2, 4.2, 16, 36 | 1.5 ms |
| **8 peak wavelengths, 256** | 99% | 8 waves | 0.1, 2.1, 7.9, 18 | 1.5 ms |
| 8 peak wavelengths, 512 | 99% | 8 waves | 0.06, 1.1, 3.9, 9.1 | 6 ms |

Times are on four cores, once per wave update (30 Hz by default). The variance today is given per sea state.

I suggest 8 peak wavelengths with 256 points. It keeps shorter waves than the tile verified here, and these matter to a small vehicle although they hold little energy. Two effects need looking at in Gazebo:

- At sea state 1 the tile is 15 m, so the pattern repeats often enough to see. The drawn water also has a point only every 1 m, so waves 1.9 m long are drawn poorly, although vehicles would feel them correctly.
- At sea states 5 and 7 the sea loses the 3 m to 8 m and 3 m to 18 m waves it has today, so it will look and feel smoother up close.

**This also needs a decision about the spectrum.** `<sea_state>` without `<spectrum>` gives TMA today, whose peak is not at the sea state's period. A tile sized for the sea state would be wrong for it: at sea state 1, a 15 m tile for 33 m waves. With TMA deferred, I suggest that `<sea_state>` selects `pms` unless the world names a spectrum. Every world that sets only a sea state would then get the period it asks for. A world that names `tma` or `jonswap` would get a tile sized from that spectrum's own peak.% CLAUDE: yes

### 2. The factor of 2 in Ehukai

It is a mistake, and it is in the original EncinoWaves code of 2015, which Ehukai still carries unchanged.

`InitialState.h` computes `amp` from (1/2)amp² = S dω dθ, so `amp` is the height of a cosine wave. It then stores `amp` as the Fourier coefficient of that wave. The inverse transform takes each stored coefficient c together with its mirror image, and c e^(iθ) plus its conjugate is a cosine of height 2|c|. The coefficient should be amp / 2. The waves with kx = 0 are stored twice instead of being mirrored, so theirs should be amp / √2.

The fix has two parts:

- **Ehukai:** store the right coefficients. Hs then comes out as specified, with no scaling by the user. It needs its own PR, since it is a separate repository.
- **`FFTWaveSimulation`:** stop measuring each sea and forcing it to the target Hs. For PM no scaling is needed. TMA and JONSWAP still need a scale to reach the sea state's Hs, but one computed from the spectrum, the same for every seed.

Without the forcing, Hs varies a little from seed to seed, as it does between records of a real sea: about 4% at 8 peak wavelengths. A tile that cannot hold the waves would also show too low an Hs, instead of hiding the problem.

### 3. The tied draws in Ehukai

The seed of each bin is a hash of its wavenumber. For ky and -ky the hash gives nearly complementary seeds, and the generator turns those into opposite draws for a third of the pairs. A hash that mixes its bits better fixes it.

| | Fix now | Leave it |
|---|---|---|
| Correctness | The waves are independent, as the theory assumes | A third of the mirrored pairs are not |
| Effect seen here | None on the spectrum | None on the spectrum |
| Wave direction | Can be verified later without this in the way | Would have to be fixed first |
| Existing seeds | Each gives a different sea with the same statistics | Unchanged |
| Work | A few lines in `Random.h` | None |

The only cost is that existing seeds change, and change 1 already changes the sea of every world that sets a sea state. I suggest fixing it now, with the factor of 2, so that seeds change once.

### 4. TMA

Deferred. The prediction stands for when it is taken up: with the default fetch, its peak period at sea state 1 is about 4.6 s, where the sea state asks for 1.1 s.

## Decisions needed

1. Tile and grid for a sea state: 8 peak wavelengths with 256 points? % CLAUDE: yes
2. `<sea_state>` selects `pms` unless the world names a spectrum? % CLAUDE: yes
3. Remove the forcing to Hs in `FFTWaveSimulation`, so that Hs varies slightly with the seed? % CLAUDE: yes
4. Fix the tied draws together with the factor of 2? % CLAUDE: yes  
