/*
 * Copyright (C) 2026 Honu Robotics
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 */

// Records what the FFT wave field generates, without Gazebo. Three modes:
//
//   wave_recorder bins WIND TILE GRID SEED0 SEEDS OUT
//     Ehukai alone: its PM function and, per seed, the amplitudes of every
//     spectral bin and the variance of the height grid they give.
//   wave_recorder gauges SEASTATE TILE GRID SEED T0 DT STEPS GAUGES OUT
//     The engine Gazebo uses: height at fixed points over time.
//   wave_recorder replay SEASTATE TILE GRID SEED TIMES GAUGES OUT
//     The same at the times listed in a file.
//
// The spectrum is Pierson-Moskowitz, which a sea state picks by itself. TILE
// and GRID may be 0, for the engine to choose. Files are raw little-endian arrays,
// read by analyze.py.

#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "ehukai/All.h"
#include "gz/sim/waves/Eval.hh"
#include "gz/sim/waves/FFTWaveSimulation.hh"
#include "gz/sim/waves/Wavefield.hh"

namespace waves = gz::sim::waves;

namespace
{
/// \brief Append an array to a file.
template <typename T>
void Write(std::ofstream &_out, const T *_data, std::size_t _count)
{
  _out.write(reinterpret_cast<const char *>(_data),
             static_cast<std::streamsize>(_count * sizeof(T)));
}

/// \brief Read whitespace-separated numbers.
std::vector<double> ReadNumbers(const std::string &_path)
{
  std::ifstream in(_path);
  std::vector<double> values;
  for (double v; in >> v;)
    values.push_back(v);
  return values;
}

/// \brief Ehukai's spectral bins and height variance, for several seeds.
int Bins(char **_argv)
{
  ehukai::Parametersf p;
  p.windSpeed = std::stof(_argv[2]);
  p.domain = std::stof(_argv[3]);
  const int grid = std::stoi(_argv[4]);
  p.resolutionPowerOfTwo = static_cast<int>(std::lround(std::log2(grid)));
  // Gravity as Gazebo's worlds have it by default, not Ehukai's own 9.81.
  p.gravity = static_cast<float>(waves::WaveParameters().gravity);
  p.spectrum.type = ehukai::kPiersonMoskowitzSpectrum;
  const int seed0 = std::stoi(_argv[5]);
  const int seeds = std::stoi(_argv[6]);
  std::ofstream out(_argv[7], std::ios::binary);

  ehukai::Propagationf propagation(p);
  ehukai::PropagatedStatef state(p);
  for (int s = 0; s < seeds; ++s)
  {
    p.random.seed = seed0 + s;
    const ehukai::InitialStatef initial(p);
    if (s == 0)
    {
      const ehukai::PiersonMoskowitzSpectrum<float> spectrum(p);
      std::vector<float> density(initial.Omega.size(), 0.0f);
      for (std::size_t i = 1; i < density.size(); ++i)
        density[i] = spectrum(initial.Omega.cdata()[i]);
      Write(out, initial.Omega.cdata(), initial.Omega.size());
      Write(out, density.data(), density.size());
    }
    Write(out, initial.HSpectralPos.cdata(), initial.HSpectralPos.size());
    Write(out, initial.HSpectralNeg.cdata(), initial.HSpectralNeg.size());

    // Averaged over a few times, as the two directions of each bin beat.
    double sum = 0.0;
    constexpr int kTimes = 8;
    for (int k = 0; k < kTimes; ++k)
    {
      propagation.propagate(p, initial, state, 37.0f * k, false);
      for (int y = 0; y < grid; ++y)
      {
        for (int x = 0; x < grid; ++x)
          sum += std::pow(state.Height(x, y), 2);
      }
    }
    const double variance = sum / (1.0 * kTimes * grid * grid);
    Write(out, &variance, 1);
  }
  return out ? 0 : 1;
}

/// \brief Height at the gauges at each time. The file holds, per time, the
/// elevation at every gauge, then the height of the drawn surface there.
int Gauges(int _seaState, double _tile, std::size_t _grid,
           std::uint32_t _seed, const std::vector<double> &_times,
           const std::string &_gauges, const std::string &_outPath)
{
  waves::WaveParameters p;
  p.seaState = _seaState;
  waves::WavefieldData field;
  field.params = p;
  field.simulation =
      std::make_shared<waves::FFTWaveSimulation>(p, _tile, _grid, _seed);

  const std::vector<double> at = ReadNumbers(_gauges);
  std::ofstream out(_outPath, std::ios::binary);
  std::vector<double> row(at.size());
  const std::size_t count = at.size() / 2;
  for (const double t : _times)
  {
    waves::Advance(field, t);
    for (std::size_t i = 0; i < count; ++i)
    {
      const double x = at[2 * i];
      const double y = at[2 * i + 1];
      row[i] = waves::SurfaceElevation(field, x, y, t);
      row[count + i] = waves::SurfaceHeight(field, x, y, t);
    }
    Write(out, row.data(), row.size());
  }
  return out ? 0 : 1;
}
}  // namespace

int main(int _argc, char **_argv)
{
  const std::string mode = _argc > 1 ? _argv[1] : "";
  if (mode == "bins" && _argc == 8)
    return Bins(_argv);
  if ((mode == "gauges" && _argc == 11) || (mode == "replay" && _argc == 9))
  {
    std::vector<double> times;
    if (mode == "gauges")
    {
      const double t0 = std::stod(_argv[6]);
      const double dt = std::stod(_argv[7]);
      for (int i = 0; i < std::stoi(_argv[8]); ++i)
        times.push_back(t0 + i * dt);
    }
    else
    {
      times = ReadNumbers(_argv[6]);
    }
    return Gauges(std::stoi(_argv[2]), std::stod(_argv[3]),
                  std::stoul(_argv[4]),
                  static_cast<std::uint32_t>(std::stoul(_argv[5])), times,
                  _argv[_argc - 2], _argv[_argc - 1]);
  }
  std::cerr << "See the comment at the top of wave_recorder.cc for usage.\n";
  return 1;
}
