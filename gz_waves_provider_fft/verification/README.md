# Wave field verification

A semi-manual check that the FFT wave field reproduces the spectrum it is given. Repeat it when the wave generation changes. [PLAN.md](PLAN.md) has the method and [RESULTS.md](RESULTS.md) the last results.

It needs Ehukai 0.0.5 or later, the workspace built, and on the host NumPy, SciPy and Matplotlib. The recordings go to `build_wv/data` in the repository, or to `$WAVE_VERIFICATION_DATA`.

## Record, inside the ROS environment

From the root of the repository, with the workspace's `install/setup.bash` sourced:

```bash
colcon --log-base build_wv/log build --merge-install \
  --base-paths gz_waves gz_waves_provider_fft \
  --build-base build_wv/build --install-base build_wv/install
source build_wv/install/local_setup.bash
cd gz_waves_provider_fft/verification
cmake -S . -B ../../build_wv/verification
cmake --build ../../build_wv/verification
for spectrum in pms tma; do
  for what in bins chosen fixed gazebo; do
    python3 record.py ../../build_wv/verification $spectrum $what
  done
done
```

## Analyze

From `gz_waves_provider_fft/verification`, on the host:

```bash
python3 analyze.py figures check       # the analysis, on known records
python3 check_bins.py pms              # the spectrum inside Ehukai
python3 analyze.py figures chosen pms  # the tile the engine chooses
python3 analyze.py figures fixed pms   # a fixed 200 m tile
python3 analyze.py figures gazebo pms  # Gazebo against the engine
```

Then the last four again with `tma`. For `jonswap`, the last results have only `bins`, `chosen` and `gazebo`.

`check` should show agreement in its first figure and an offset in its second. If it does not, the analysis is broken and the other figures mean nothing.
