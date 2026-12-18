/*
 * Copyright (C) 2026 Honu Robotics
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 */
#include "gz/sim/water_optics/Sunlight.hh"

#include <algorithm>
#include <cmath>
#include <mutex>

namespace gz::sim::water_optics
{
namespace
{
/// \brief The sine of the sun's elevation from which all of it gets into
/// the water: about 6 degrees.
constexpr double kFullSun = 0.1;

/// \brief Guards drawnShafts.
std::mutex drawnMutex;

/// \brief What SetDrawnShafts last said.
DrawnShafts drawnShafts;
}  // namespace

//////////////////////////////////////////////////
Sunlight SunlightInWater(const math::Vector3d &_toSun, double _index)
{
  Sunlight out;
  const double length = _toSun.Length();
  if (!std::isfinite(length) || length < 1e-9 || !(_index >= 1.0))
    return out;
  const math::Vector3d to = _toSun / length;
  if (to.Z() <= 0.0)
    return out;
  out.strength = std::clamp(to.Z() / kFullSun, 0.0, 1.0);
  // sin in the water = sin in the air / index, about the vertical
  const double flat = std::hypot(to.X(), to.Y());
  if (flat < 1e-9)
    return out;
  const double sinWater = flat / _index;
  out.from.Set(to.X() / flat * sinWater, to.Y() / flat * sinWater,
               std::sqrt(1.0 - sinWater * sinWater));
  return out;
}

//////////////////////////////////////////////////
std::array<float, 4> CausticPhases(double _time)
{
  constexpr double kTwoPi = 6.283185307179586;
  constexpr double kRates[4] = {0.8, 1.0, 0.9, 1.1};
  std::array<float, 4> out{};
  for (int i = 0; i < 4; ++i)
  {
    double phase = std::fmod(kRates[i] * _time, kTwoPi);
    if (phase < 0.0)
      phase += kTwoPi;
    out[i] = static_cast<float>(phase);
    // A double just under 2 pi can round up to it as a float
    if (!(out[i] < static_cast<float>(kTwoPi)))
      out[i] = 0.0f;
  }
  return out;
}

//////////////////////////////////////////////////
double WaveFocus(double _waveHeight)
{
  return std::isnan(_waveHeight) ? 0.0
                                 : std::clamp(_waveHeight / 0.5, 0.0, 1.0);
}

//////////////////////////////////////////////////
void SetDrawnShafts(const DrawnShafts &_shafts)
{
  const std::lock_guard<std::mutex> lock(drawnMutex);
  drawnShafts = _shafts;
}

//////////////////////////////////////////////////
DrawnShafts GetDrawnShafts()
{
  const std::lock_guard<std::mutex> lock(drawnMutex);
  return drawnShafts;
}
}  // namespace gz::sim::water_optics
