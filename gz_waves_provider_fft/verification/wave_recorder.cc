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
//   wave_recorder gammas SEED0 SEEDS OUT
//     The JONSWAP peak sharpening Ehukai draws for each seed.
//   wave_recorder bins SPECTRUM WIND FETCH TILE GRID SEED0 SEEDS OUT
//     Ehukai alone: its spectrum for the first seed and, per seed, the
//     amplitudes of every spectral bin and the variance of the height grid
//     they give.
//   wave_recorder gauges SPECTRUM SEASTATE TILE GRID SEED T0 DT STEPS
//     GAUGES OUT
//     The engine Gazebo uses: height at fixed points over time.
//   wave_recorder replay SPECTRUM SEASTATE TILE GRID SEED TIMES GAUGES OUT
//     The same at the times listed in a file.
//
// SPECTRUM is pms, tma or jonswap, and for the engine also auto, to choose by
// itself. TILE and GRID may be 0, for the engine to choose. SEASTATE -1 is a world
// without a sea state. Files are raw little-endian arrays, read by analyze.py.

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

/// \brief Ehukai's peak sharpening per seed: the value at the peak.
int Gammas(char **_argv)
{
  ehukai::Parametersf p;
  const int seed0 = std::stoi(_argv[2]);
  std::ofstream out(_argv[4]);
  for (int s = 0; s < std::stoi(_argv[3]); ++s)
  {
    p.random.seed = seed0 + s;
    out << ehukai::JONSWAPSpectrum<float>(p).peakSharpening(
        ehukai::modalAngularFrequencyJONSWAP<float>(
            p.gravity, p.windSpeed, p.fetch)) << "\n";
  }
  return out ? 0 : 1;
}

/// \brief Ehukai's spectral bins and height variance, for several seeds.
int Bins(char **_argv)
{
  const std::string name = _argv[2];
  ehukai::Parametersf p;
  p.windSpeed = std::stof(_argv[3]);
  p.fetch = std::stof(_argv[4]);
  p.domain = std::stof(_argv[5]);
  const int grid = std::stoi(_argv[6]);
  p.resolutionPowerOfTwo = static_cast<int>(std::lround(std::log2(grid)));
  // Gravity as Gazebo's worlds have it by default, not Ehukai's own 9.81.
  p.gravity = static_cast<float>(waves::WaveParameters().gravity);
  p.spectrum.type = name == "tma" ? ehukai::kTMASpectrum :
      name == "jonswap" ? ehukai::kJONSWAPSpectrum :
      ehukai::kPiersonMoskowitzSpectrum;
  const int seed0 = std::stoi(_argv[7]);
  const int seeds = std::stoi(_argv[8]);
  std::ofstream out(_argv[9], std::ios::binary);

  ehukai::Propagationf propagation(p);
  ehukai::PropagatedStatef state(p);
  for (int s = 0; s < seeds; ++s)
  {
    p.random.seed = seed0 + s;
    const ehukai::InitialStatef initial(p);
    if (s == 0)
    {
      const ehukai::PiersonMoskowitzSpectrum<float> pms(p);
      const ehukai::TMASpectrum<float> shallow(p);
      const ehukai::JONSWAPSpectrum<float> deep(p);
      std::vector<float> density(initial.Omega.size(), 0.0f);
      for (std::size_t i = 1; i < density.size(); ++i)
      {
        const float omega = initial.Omega.cdata()[i];
        density[i] = name == "tma" ? shallow(omega) :
            name == "jonswap" ? deep(omega) : pms(omega);
      }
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
int Gauges(const std::string &_spectrum, int _seaState, double _tile,
           std::size_t _grid,
           std::uint32_t _seed, const std::vector<double> &_times,
           const std::string &_gauges, const std::string &_outPath)
{
  waves::WaveParameters p;
  p.seaState = _seaState;
  p.spectrum = _spectrum == "auto" ? "" : _spectrum;
  waves::WavefieldData field;
  field.params = p;
  const auto engine =
      std::make_shared<waves::FFTWaveSimulation>(p, _tile, _grid, _seed);
  field.simulation = engine;

  // Between grid points the engine interpolates, which smooths the short
  // waves, so a gauge off the grid would measure less than there is.
  const std::vector<double> at = ReadNumbers(_gauges);
  const double spacing = engine->TileSizeMeters() / engine->GridSize();
  for (const double x : at)
  {
    if (std::abs(x / spacing - std::round(x / spacing)) > 1e-3)
    {
      std::cerr << "Gauge at " << x << " m is off the grid of the engine, "
                << spacing << " m\n";
      return 1;
    }
  }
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
  if (mode == "gammas" && _argc == 5)
    return Gammas(_argv);
  if (mode == "bins" && _argc == 10)
    return Bins(_argv);
  if ((mode == "gauges" && _argc == 12) || (mode == "replay" && _argc == 10))
  {
    std::vector<double> times;
    if (mode == "gauges")
    {
      const double t0 = std::stod(_argv[7]);
      const double dt = std::stod(_argv[8]);
      for (int i = 0; i < std::stoi(_argv[9]); ++i)
        times.push_back(t0 + i * dt);
    }
    else
    {
      times = ReadNumbers(_argv[7]);
    }
    return Gauges(_argv[2], std::stoi(_argv[3]), std::stod(_argv[4]),
                  std::stoul(_argv[5]),
                  static_cast<std::uint32_t>(std::stoul(_argv[6])), times,
                  _argv[_argc - 2], _argv[_argc - 1]);
  }
  std::cerr << "See the comment at the top of wave_recorder.cc for usage.\n";
  return 1;
}
