# Plan: verify the FFT wave field

Status: draft for review, 2026-12-30. No verification code has been written or run.

Goal: Verify that the synthetic, generated wave field is statistically consistent with the input spectrum.
- specify a sea state, 
- generate the waves, 
- measure the surface height at fixed points,
- estimate the spectrum from those measurements, and 
- show it is statistically equivalent to the spectrum specified. Sea states 0, 1, 3, 5 and 7.

This covers ehukai issues [#16](https://github.com/HonuRobotics/ehukai/issues/16) (spectrum round trip) and [#4](https://github.com/HonuRobotics/ehukai/issues/4) (amplitude scaling).

## Decisions for you

Each has a default, which I will use unless you change it.

1. **Which spectrum is "specified"?** `<sea_state>` sets Hs and Tp from Pierson-Moskowitz (PM) relations, but the default spectrum is TMA with a 300 km fetch, whose peak is elsewhere. Default: use `pms` as the main case, where the two agree, then run `tma` and compare it with both its own formula and the sea state's Hs and Tp.  % CLAUDE: Maybe just do PMS for now. 
2. **Which grid?** The shipped 200 m, 128-point tile cannot represent every sea state. Default: pass or fail on a tile scaled to the waves, and report the shipped tile separately.% CLAUDE: yes
3. **How close is "equivalent"?** Default: Hs and Tp within 5%, energy in each frequency band within 10%, at 90% confidence.% CLAUDE: There isn't really a quantifiable threshold.  Just want it to verify thhe processing is consistent. 
4. **What happens when a check fails?** Default: this work reports it. Fixes are separate PRs, agreed with you first.% CLAUDE: Will cross that bridge when we get to it. 

## What reading the code already shows

These come from the source and from evaluating the published formulas. None has been measured yet.

| Sea state | Hs (m) | Specified Tp (s) | Peak wavelength (m) | Tp of default TMA (s) | Peak wavelengths per 200 m tile | PM variance the shipped grid holds |
|---|---|---|---|---|---|---|
| 1 | 0.05 | 1.1 | 1.9 | 4.6 | 103 | 8% |
| 3 | 0.875 | 4.7 | 34 | 7.5 | 5.9 | 99% |
| 5 | 3.25 | 9.0 | 126 | 9.3 | 1.6 | about 100%, in very few waves |
| 7 | 7.5 | 13.7 | 290 | 10.7 | 0.7 | 74% |

- **The default sea likely has the wrong period.** At sea state 1 the TMA peak is about four times longer than specified. The fetch formula is being used far beyond a fully developed sea.
- **The shipped grid misses the peak at both ends.** Its spacing is 1.56 m, too coarse for the 1.9 m waves of sea state 1. Its 200 m tile is shorter than the 290 m waves of sea state 7.
- **Hs alone proves little.** `FFTWaveSimulation::SetParameters` measures each sea's RMS height and rescales it to the target Hs. Hs then comes out right even when the spectrum is wrong, so the shape has to be tested, and the scale has to be tested in Ehukai before the rescaling.
- **Ehukai's own amplitude looks twice too high.** I get the same factor of 4 in variance that #4 suspects: a bin of amplitude c gives a cosine of amplitude 2|c|. The kx = 0 column does not get that doubling, so waves running straight across the wind would be low relative to the rest.

## Method

Four steps, each isolating one part of the chain, so that a failure points to its cause.

### Step 1: the reference spectrum

Write PM, JONSWAP and TMA independently in Python, from the published formulas, and compare them with Ehukai's functions point by point. Check Hs and Tp from the integrated spectrum against the sea-state table.

Convention: one-sided S(ω) in m²·s/rad, whose integral over ω is the variance. This is Γxx in your scaling note. `scipy.signal.welch` returns the one-sided density per Hz, so it is divided by 2π.

### Step 2: the spectrum inside Ehukai

Read the amplitudes in `InitialState` directly, bin their energy by ω, and average over seeds. This tests the absolute scale, the kx = 0 column and the random draws (normal amplitudes, uniform phases, no correlation between neighboring bins), without any time-series estimation.

Confirm the factor of 4 on the height grid as well, using Ehukai without the Gazebo wrapper.

### Step 3: the round trip

This is the main result. It runs `FFTWaveSimulation`, the engine Gazebo uses, in a small C++ program without starting Gazebo.

| Setting | Value | Why |
|---|---|---|
| Tile | 16 peak wavelengths | Enough separate waves near the peak |
| Grid | 256 × 256 | Resolves to about 2.8 times the peak frequency along each axis; holds 98% of the variance |
| Seeds | 32 per case | Brings the noisiest band to about ±5% |
| Gauges | 16 fixed points, on grid nodes | Waves of equal frequency interfere, so one point is not representative |
| Record | 200 Tp, after the startup ramp | |
| Sampling | 16 samples per Tp | Well above the highest frequency on the grid |

Then, for each case:

1. Record η(t) at each gauge with `Elevation`.
2. Estimate S(ω) by Welch's method, with Hann windows of 40 Tp and 50% overlap.
3. Average over gauges, then over seeds.
4. Compare Hs, Tp, the mean period and the energy in seven bands from 0.7 to 3 times the peak frequency.

**Seeds matter more than record length.** Each seed fixes the wave amplitudes for the whole run. A longer record measures that one sea more precisely, but does not bring it closer to the specified spectrum. Confidence intervals therefore come from the spread between seeds.

**The test is for equivalence.** A case passes when the whole 90% confidence interval lies inside the tolerance. Finding "no significant difference" is not enough, since a noisy measurement would pass that easily. The reference is summed over the same grid of waves, so the finite tile is not counted as an error.% CLAUDE: Illustrate visually

**Sea state 0** has no spectrum. It passes if the height is exactly zero at every gauge and time.% CLAUDE: Yes, but good to verify the trivial case

### Step 4: the same waves in Gazebo

Run a headless world with the `gz-sim-waves-fft-system` plugin and record the same gauges through `SurfaceElevation`. The engine is deterministic, so for the same seed the heights should equal those of step 3 at each engine update. That carries the step 3 result into the simulator without repeating its statistics. One seed per sea state is enough.

Also record `SurfaceHeight`, the surface vehicles float on. It includes the horizontal displacement that sharpens the crests, so its spectrum should differ from the linear one. I will report the difference, without a pass or fail.

## Runs

| Set | Spectrum | Tile | Result |
|---|---|---|---|
| A | `pms` | scaled | Pass or fail: the engine reproduces the specified spectrum |
| B | `tma` | scaled | Pass or fail against the TMA formula; difference from the sea state's Hs and Tp reported |
| C | `pms` and `tma` | shipped, 200 m and 128 | Reported: what users get today |

Each set covers sea states 1, 3, 5 and 7. Before the full sets, a pilot at sea state 3 checks the seed count and run time. The analysis is also run on a synthetic record with a known spectrum, and on one with a deliberate 20% error in Hs, to show that it passes the first and rejects the second.

## Deliverables

All on branch `bsb/wave-verification`, in `gz_waves_provider_fft/verification/`:

- the C++ recorder and the headless world
- the Python analysis (host Python, since the container has no SciPy)
- `RESULTS.md`, with a table and a plot of measured against specified spectrum for each sea state

After you have seen the results, I will propose a short regression test for CI: one sea state, few seeds, wider tolerances.% CLAUDE: No CI test - this will change rarely and these can be a semi-manual verification step

## Order of work

1. Steps 1 and 2. Stop and report, since a scale error in Ehukai affects how the rest is read.
2. The analysis self-check and the sea state 3 pilot.
3. Sets A, B and C.
4. Step 4 in Gazebo.
5. `RESULTS.md`, then the proposed fixes and CI test for discussion.

The worktree is built into its own build and install directories, so your workspace build is untouched.

## Not covered

- Direction: whether the waves spread around the wind as specified. It needs a gauge array or the full height grid. #16 asks for it, and it would come next.
- The rendered surface, which `drawn_surface_test` compares with the wave field.
- The Gerstner engine.
- Whether PM or TMA is the right model for a given site.
