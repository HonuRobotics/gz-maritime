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
python3 record.py ../../build_wv/verification bins
python3 record.py ../../build_wv/verification chosen
python3 record.py ../../build_wv/verification fixed 0 1 3 5 7
python3 record.py ../../build_wv/verification gazebo
```

## Analyze

From `gz_waves_provider_fft/verification`, on the host:

```bash
python3 check_bins.py              # the spectrum inside Ehukai
python3 analyze.py figures check   # the analysis, on known records
python3 analyze.py figures chosen  # the tile the engine chooses
python3 analyze.py figures fixed   # a fixed 200 m tile
python3 analyze.py figures gazebo  # Gazebo against the engine
```

`check` should show agreement in its first figure and an offset in its second. If it does not, the analysis is broken and the other figures mean nothing.
