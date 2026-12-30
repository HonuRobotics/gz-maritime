# Wavefield verification

The FFT wave model generates a random sea from a wave spectrum. This verification measures the sea and checks that it has the spectrum that was specified. It covers the Pierson-Moskowitz spectrum, `<spectrum>pms</spectrum>`, at sea states 0, 1, 3, 5 and 7.

- With a wave tile sized for the sea state, the measured spectrum matches the specified one at every sea state.
- With the default tile, it matches at sea state 3. The wave height is right at the others, but the wave periods are not.

## Approach

1. A sea state sets the significant wave height and the peak period, and with them the Pierson-Moskowitz spectrum.
2. The wave model generates the sea on a square, repeating tile.
3. The surface height is recorded at 16 fixed points for 200 peak periods.
4. The spectrum is estimated from those records by Welch's method, and averaged over the points and over 32 random seeds.
5. The measured and specified spectra are plotted together.

Many seeds are needed because each one fixes the waves of its sea for the whole run. A longer record of one seed does not bring it closer to the specified spectrum.

The records come from the wave model run on its own. In Gazebo, the same seed gives exactly the same heights at each wave update.

## Results

```{figure} images/wavefield-verification-scaled.png
:alt: Four panels, sea states 1, 3, 5 and 7. In each, the measured spectrum lies on the specified one.

Measured and specified spectra, on a tile of 16 peak wavelengths with 256 points a side. The band is the 90% confidence interval of the mean over seeds.
```

| Sea state | `<tile_size>` (m) | Significant wave height (m), measured / specified | Mean period (s), measured / specified |
|---|---|---|---|
| 1 | 31 | 0.050 / 0.049 | 0.86 / 0.86 |
| 3 | 542 | 0.872 / 0.863 | 3.59 / 3.59 |
| 5 | 2014 | 3.24 / 3.21 | 6.94 / 6.91 |
| 7 | 4647 | 7.46 / 7.40 | 10.47 / 10.50 |

Both columns cover the frequencies from 0.5 to 2.8 times the peak, so the specified heights are slightly below those of the sea-state code. At sea state 0 the water is exactly flat.

## The default tile

The default is a `<tile_size>` of 200 m with a `<grid_size>` of 128. It can hold waves between about 3 m and 200 m long.

```{figure} images/wavefield-verification-default.png
:alt: Four panels, sea states 1, 3, 5 and 7. The measured spectrum follows the specified one at sea state 3, breaks into separate spikes at 5, and misses the peak at 1 and 7.

Measured and specified spectra on the default tile. The dashed line is the part of the specified spectrum that the grid can hold.
```

| Sea state | Peak wavelength (m) | Mean period (s), measured / specified | On the default tile |
|---|---|---|---|
| 1 | 1.9 | 1.41 / 0.86 | The peak waves are too short for the grid, so the sea is made of longer ones |
| 3 | 34 | 3.59 / 3.59 | The sea matches the specified spectrum |
| 5 | 126 | 6.68 / 6.91 | The sea is made of a few separate waves |
| 7 | 290 | 8.91 / 10.50 | The peak waves are longer than the tile, so the sea is made of shorter ones |

The significant wave height is right in all four, because the model scales each sea to it.

## Limits

- The default spectrum, `tma`, is not covered.
- The direction of the waves is not covered.
- The heights are those of the wave model before its crests are sharpened. On the surface as drawn, the significant wave height is about 2% lower.

## Repeating it

The tools, the commands and the full results are in [`gz_waves_provider_fft/verification`](https://github.com/HonuRobotics/gz-maritime/tree/lyrical/gz_waves_provider_fft/verification). The verification is run by hand when the wave generation changes.
