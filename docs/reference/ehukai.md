# ehukai

[ehukai](https://github.com/HonuRobotics/ehukai) is a C++ library that synthesizes a random sea from a directional wave spectrum. It has no dependency on Gazebo or ROS, and is based on Christopher Horvath's [EncinoWaves](https://github.com/blackencino/EncinoWaves).

## What it computes

From a wind speed, a fetch, a depth and a seed, ehukai draws random wave amplitudes on a square grid of wavenumbers. For any time, an inverse FFT then gives, over a square tile of sea:

- the surface height
- the horizontal displacement that sharpens the crests
- a measure of where the surface folds, used for foam

| Option | Choices | Source |
|---|---|---|
| Spectrum | Pierson-Moskowitz, JONSWAP, TMA | [`Spectra.h`](https://github.com/HonuRobotics/ehukai/blob/main/include/ehukai/Spectra.h) |
| Directional spreading | positive cosine squared, Mitsuyasu, Hasselmann, Donelan-Banner, each with a swell setting | [`DirectionalSpreading.h`](https://github.com/HonuRobotics/ehukai/blob/main/include/ehukai/DirectionalSpreading.h) |
| Dispersion | deep water, finite depth, capillary | [`Dispersion.h`](https://github.com/HonuRobotics/ehukai/blob/main/include/ehukai/Dispersion.h) |

[`Parameters.h`](https://github.com/HonuRobotics/ehukai/blob/main/include/ehukai/Parameters.h) documents every input, with its unit and default.

The library implements Horvath's [Empirical directional wave spectra for computer graphics](https://doi.org/10.1145/2791261.2791267) (DigiPro 2015). The [README](https://github.com/HonuRobotics/ehukai#readme) cites the work behind it, by Tessendorf, Stam and Ochi, and lists [what changed from EncinoWaves](https://github.com/HonuRobotics/ehukai#what-this-library-changes).

## How gz-maritime uses it

`gz_waves_provider_fft` wraps ehukai as the [FFT wave model](plugins/waves.md), the one the worlds here run. The options above are tags in the world's `<wave>` block, listed in [`FftWavesSystem.cc`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_waves_provider_fft/src/FftWavesSystem.cc).

The wrapper rescales the height to the significant wave height of a fully developed Pierson-Moskowitz sea. In gz-maritime the spectrum, fetch and depth therefore shape the sea, and `<sea_state>`, or `<period>` and `<gain>`, set its height. The default is a TMA spectrum with Hasselmann spreading and capillary dispersion, a fetch of 300 km and a depth of 100 m, and its peak period is [longer than the one set](plugins/waves.md#the-period-of-the-fft-sea). [Waves design](../design/waves.md#fft-engine-gz_waves_provider_fft) has the details.

## Limits

- The sea is one square tile, repeated: 200 m on a side by default (`<tile_size>`). No wave is longer than the tile, or shorter than about two grid cells.
- The depth is one number for the whole tile. The waves do not shoal, refract, or reflect from a shore or a hull.
- The wind blows along +x.
- It has no analytic water velocity; gz-maritime takes the difference between two times.

The limits of the sea as gz-maritime runs it are in [Waves](../explanation/waves.md#limits).

## Build

ehukai is a plain CMake package that depends on Eigen, TBB and Imath. It is cloned into the workspace next to gz-maritime, and colcon builds it first ([Set up the workspace](../tutorials/setup.md#clone-the-source-repositories)). gz-maritime needs version 0.0.4 or later.

## In its source

- [README](https://github.com/HonuRobotics/ehukai#readme): the origin of the library, a standalone build, the tests.
- [`include/ehukai/`](https://github.com/HonuRobotics/ehukai/tree/main/include/ehukai): the headers, which are the API documentation. [`InitialState.h`](https://github.com/HonuRobotics/ehukai/blob/main/include/ehukai/InitialState.h) draws the sea and [`Propagation.h`](https://github.com/HonuRobotics/ehukai/blob/main/include/ehukai/Propagation.h) moves it in time.
- [`benchmark/`](https://github.com/HonuRobotics/ehukai/tree/main/benchmark): the speed of the inverse FFT, serial and parallel, by grid size.
- [CHANGELOG](https://github.com/HonuRobotics/ehukai/blob/main/CHANGELOG.rst): what changed in each version.
