# Wavefield verification

The FFT wave model generates a random sea from a wave spectrum. This verification measures the sea and checks that it has the spectrum that was specified. It covers sea states 0, 1, 3, 5 and 7, for the Pierson-Moskowitz spectrum that `<sea_state>` uses, and for TMA, the default in a world without `<sea_state>`.

- In a world that sets only `<sea_state>`, the measured spectrum follows the specified one at every sea state.
- On a fixed 200 m tile, it does so only at sea state 3.
- With the TMA spectrum, the measured spectrum also follows the specified one, but the wave period is not the one asked for.

## Approach

```{mermaid}
%%{init: {"flowchart": {"wrappingWidth": 420, "rankSpacing": 26, "padding": 8}}}%%
flowchart TB
  A["Sea state<br/><i>wave height and peak period</i>"] --> S["<b>Specified spectrum</b><br/><i>Pierson-Moskowitz or TMA</i>"]
  S --> G["Generate the waves<br/><i>FFT wave model, 32 random seeds</i>"]
  G --> R["Record the surface height<br/><i>16 fixed points, 200 peak periods</i>"]
  R --> E["Estimate the spectrum<br/><i>Welch's method, averaged</i>"]
  E --> M["<b>Measured spectrum</b>"]
  S --> C(["<b>Compare</b>, spectrum to spectrum"])
  M --> C
  classDef spectrum fill:#cce3fd,stroke:#257de0,color:#191919
  classDef compare fill:#fde3d3,stroke:#f47230,color:#191919
  class S,M spectrum
  class C compare
```

1. A sea state sets the significant wave height and the peak period, and with them the spectrum.
2. The wave model generates the sea on a square, repeating tile.
3. The surface height is recorded at 16 fixed points for 200 peak periods.
4. The spectrum is estimated from those records by Welch's method, and averaged over the points and over 32 random seeds.
5. The measured spectrum is compared with the specified one, by plotting them together.

Many seeds are needed because each one fixes the waves of its sea for the whole run. A longer record of one seed does not bring it closer to the specified spectrum.

The records come from the wave model run on its own. In Gazebo, the same seed gives exactly the same heights at each wave update.

## Results

`<sea_state>` picks a tile 8 peak wavelengths wide, with 256 points a side.

```{figure} images/wavefield-verification-chosen.png
:alt: Four panels, sea states 1, 3, 5 and 7. In each, the measured spectrum follows the specified one, with a ripple near the peak.

Measured and specified spectra. The band is the 90% confidence interval of the mean over seeds. The dashed line is what the specified spectrum should give on this tile. A repeating tile holds only the waves that fit it a whole number of times. Near the peak those are few, which gives the ripple.
```

| Sea state | Tile (m) | Significant wave height (m), measured / specified | Mean period (s), measured / specified |
|---|---|---|---|
| 1 | 15.5 | 0.049 / 0.049 | 0.85 / 0.86 |
| 3 | 271 | 0.866 / 0.863 | 3.60 / 3.59 |
| 5 | 1007 | 3.21 / 3.21 | 6.93 / 6.91 |
| 7 | 2323 | 7.43 / 7.40 | 10.47 / 10.50 |

The numbers cover the frequencies from 0.5 to 2.8 times the peak, so the specified heights are slightly below those of the sea-state code. The significant wave height of a single seed varies by about 4%. At sea state 0 the water is exactly flat.

## Choosing the tile

A world can set `<tile_size>` and `<grid_size>` itself. The tile has to be several times longer than the waves at the peak, and the grid spacing several times shorter. A tile of 200 m with 128 points, which can hold waves between about 3 m and 200 m long, shows what happens otherwise.

```{figure} images/wavefield-verification-fixed.png
:alt: Four panels, sea states 1, 3, 5 and 7. The measured spectrum follows the specified one at sea state 3, breaks into separate spikes at 5, and misses most of it at 1 and 7.

Measured and specified spectra on a 200 m tile with 128 points a side.
```

| Sea state | Peak wavelength (m) | Wave height (m), measured / specified | Peak waves |
|---|---|---|---|
| 1 | 1.9 | 0.014 / 0.049 | Too short for the grid |
| 3 | 34 | 0.846 / 0.863 | Held well |
| 5 | 126 | 3.11 / 3.21 | Only a few held |
| 7 | 290 | 6.03 / 7.40 | Longer than the tile |

## TMA

A world can ask for the TMA spectrum with `<spectrum>tma</spectrum>`. A world without `<sea_state>` uses it by default.

```{figure} images/wavefield-verification-tma.png
:alt: Four panels, sea states 1, 3, 5 and 7. In each, the measured spectrum follows the TMA spectrum, which has a sharper peak than Pierson-Moskowitz.

Measured and specified TMA spectra, on the tile picked for the sea state.
```

The generated sea has the TMA spectrum and the wave height of the sea state. Its period differs, because TMA takes the period from the wind and from `<fetch>`, which is 300 km by default.

| World sets | Peak period asked for (s) | Peak period of TMA (s) |
|---|---|---|
| Sea state 1 | 1.1 | 4.6 |
| Sea state 3 | 4.7 | 7.5 |
| Sea state 5 | 9.0 | 9.3 |
| Sea state 7 | 13.6 | 10.8 |
| Nothing (`<period>` is 5 s) | 5.0 | 7.6 |

```{figure} images/wavefield-verification-tma-period.png
:alt: Four panels, sea states 1, 3, 5 and 7. The TMA peak is at a much lower frequency than the sea state's at 1 and 3, close to it at 5, and higher at 7.

The measured TMA sea and the one the sea state asks for.
```

To get the period asked for, use `<spectrum>pms</spectrum>`.

## Limits

- The `jonswap` spectrum is not covered.
- The direction of the waves is not covered.
- The heights are those of the wave model before its crests are sharpened. On the surface as drawn, the significant wave height is about 1% lower.
- The heights are read at the points of the wave grid. Between them the surface is interpolated, and the significant wave height is about 1 to 2% lower.

## Repeating it

The tools, the commands and the full results are in [`gz_waves_provider_fft/verification`](https://github.com/HonuRobotics/gz-maritime/tree/lyrical/gz_waves_provider_fft/verification). The verification is run by hand when the wave generation changes.
