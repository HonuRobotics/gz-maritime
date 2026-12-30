# Plan: verify the FFT wave field

Status: approved 2026-12-30. Phase 1 has been run, see [RESULTS.md](RESULTS.md); Phase 2 has not started.

Goal: Verify that the synthetic, generated wave field is statistically consistent with the input spectrum.

- specify a sea state,
- generate the waves,
- measure the surface height at fixed points,
- estimate the spectrum from those measurements, and
- show it is statistically consistent with the spectrum specified.

Sea states 0, 1, 3, 5 and 7.

The work is in two phases. Phase 1 does this for the Pierson-Moskowitz (PM) spectrum, and we review the results together. Phase 2 repeats it for TMA, the default spectrum, once PM is working.

This covers ehukai issues [#16](https://github.com/HonuRobotics/ehukai/issues/16) (spectrum round trip) and [#4](https://github.com/HonuRobotics/ehukai/issues/4) (amplitude scaling).

## Decisions

1. **Spectrum:** PM first (`<spectrum>pms</spectrum>`). `<sea_state>` sets Hs and Tp from the PM relations, so the specified spectrum is unambiguous. TMA waits for Phase 2.
2. **Grid:** the main comparison uses a tile scaled to the waves, because the shipped 200 m, 128-point tile cannot represent every sea state. The shipped tile is reported separately.
3. **Consistency:** there is no numerical threshold. The measured and specified spectra are plotted together with the measurement's uncertainty, and we judge them by eye.
4. **Problems found:** reported, and discussed when we get to them.

## What reading the code already shows

These come from the source and from evaluating the published formulas. None has been measured yet. The TMA column matters for Phase 2.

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

Write PM independently in Python, from the published formula, and compare it with Ehukai's function point by point. Check Hs and Tp from the integrated spectrum against the sea-state table.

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
| Seeds | 32 per case | Brings the noisiest part of the spectrum, just below the peak, to about ±5% |
| Gauges | 16 fixed points, on grid nodes | Waves of equal frequency interfere, so one point is not representative |
| Record | 200 Tp, after the startup ramp | |
| Sampling | 16 samples per Tp | Well above the highest frequency on the grid |

Then, for each case:

1. Record η(t) at each gauge with `Elevation`.
2. Estimate S(ω) by Welch's method, with Hann windows of 40 Tp and 50% overlap.
3. Average over gauges, then over seeds.
4. Plot the measured spectrum against the specified one, and tabulate Hs, Tp and the mean period of each.

**Seeds matter more than record length.** Each seed fixes the wave amplitudes for the whole run. A longer record measures that one sea more precisely, but does not bring it closer to the specified spectrum. The uncertainty therefore comes from the spread between seeds.

**The comparison is visual.** Each sea state gets one figure with two panels:

- S(ω) against ω: the specified spectrum as a line, the measured mean over it, and a shaded 90% confidence band from the spread between seeds. Individual seeds are drawn faintly behind, to show how much one sea varies.
- The ratio of measured to specified against ω, with the same band and a line at 1. A scale error shows as an offset, and a shape error as a slope or bump.

The two are consistent where the band covers the specified spectrum with no systematic offset. The specified spectrum is also drawn as the grid represents it, summed over the same waves, so an effect of the finite tile is not mistaken for an error in the processing.

**Sea state 0** is the trivial case, and is run like the others. The height should be exactly zero at every gauge and time.

### Step 4: the same waves in Gazebo

Run a headless world with the `gz-sim-waves-fft-system` plugin and record the same gauges through `SurfaceElevation`. The engine is deterministic, so for the same seed the heights should equal those of step 3 at each engine update. That carries the step 3 result into the simulator without repeating its statistics. One seed per sea state is enough.

Also record `SurfaceHeight`, the surface vehicles float on. It includes the horizontal displacement that sharpens the crests, so its spectrum should differ from the linear one. Both are plotted.

## Phases

### Phase 1: Pierson-Moskowitz

| Set | Tile | Question it answers |
|---|---|---|
| A | Scaled to the waves | Does the processing reproduce the specified spectrum? |
| B | Shipped, 200 m and 128 | What do users of the shipped grid get with this spectrum? |

Each set covers sea states 1, 3, 5 and 7. Sea state 0 is run once, on the shipped tile.

The analysis is first run on a synthetic record with a known spectrum, and on one with a deliberate 20% error in Hs. The figure should show agreement for the first and an obvious offset for the second. A pilot at sea state 3 then checks the seed count and run time.

**Review.** Phase 1 ends with the results in front of you. Phase 2 starts when we agree that PM is working.

Write the approach and resutls as a reference page, under pluings.  New page, after Waves, named Wavefield verification.


### Phase 2: TMA

Repeat the four steps and both sets with `tma`, reusing the recorder and analysis. Two things differ:

- The reference needs JONSWAP and TMA written independently as well. Ehukai draws the JONSWAP peak sharpening at random from the seed, so each seed has its own reference.
- There are two comparisons: with the TMA formula, which checks the processing, and with the sea state's Hs and Tp, which checks that the default sea is the one the user asked for. The table above predicts that the second will disagree, most of all at sea state 1.

## Deliverables

All on branch `bsb/wave-verification`, in `gz_waves_provider_fft/verification/`:

- the C++ recorder and the headless world
- the Python analysis (host Python, since the container has no SciPy)
- `RESULTS.md`, with the figure for each sea state and a table of Hs, Tp and mean period, extended in Phase 2
- a short `README.md` with the commands to repeat the verification

This is a semi-manual check, to be repeated when the wave generation changes. It is not added to CI.

## Order of work

Phase 1:

1. Steps 1 and 2 for PM. Report, since a scale error in Ehukai affects how the rest is read.
2. The analysis self-check and the sea state 3 pilot.
3. Sea state 0, then sets A and B.
4. Step 4 in Gazebo.
5. `RESULTS.md`, and the review with you.

Phase 2, after that review: the same order for TMA.

The worktree is built into its own build and install directories, so your workspace build is untouched.

## Not covered

- Direction: whether the waves spread around the wind as specified. It needs a gauge array or the full height grid. #16 asks for it, and it would come next.
- The rendered surface, which `drawn_surface_test` compares with the wave field.
- The Gerstner engine.
- Whether PM or TMA is the right model for a given site.
