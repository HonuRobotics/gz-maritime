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
#include "gz/sim/atmosphere/Atmosphere.hh"

#include <algorithm>
#include <cmath>

namespace gz::sim::atmosphere
{
//////////////////////////////////////////////////
double FogExtinction(double _visibility)
{
  if (!std::isfinite(_visibility) || _visibility <= 0.0)
    return 0.0;
  return kKoschmieder / _visibility;
}

//////////////////////////////////////////////////
double RainExtinction(double _rainRate)
{
  if (!std::isfinite(_rainRate) || _rainRate <= 0.0)
    return 0.0;
  return 0.312e-3 * std::pow(_rainRate, 0.67);
}

//////////////////////////////////////////////////
double StreakChance(double _rainRate)
{
  if (!std::isfinite(_rainRate) || _rainRate <= 0.0)
    return 0.0;
  return std::min(0.05 * std::sqrt(_rainRate), 0.5);
}

//////////////////////////////////////////////////
double VisibilityOf(double _extinction)
{
  if (!(_extinction > 0.0))
    return std::numeric_limits<double>::infinity();
  return kKoschmieder / _extinction;
}

//////////////////////////////////////////////////
double Transmittance(const AtmosphereData &_data, double _range)
{
  return std::exp(-_data.extinction * std::max(_range, 0.0));
}

//////////////////////////////////////////////////
bool Resolve(const AtmosphereSpec &_spec, AtmosphereData &_out,
             std::string &_error, std::string &_warning)
{
  _error.clear();
  _warning.clear();
  if (!std::isfinite(_spec.visibility) || _spec.visibility < 0.0)
  {
    _error = "<visibility> must be a number of metres, 0 (no fog) or more";
    return false;
  }
  if (!std::isfinite(_spec.rainRate) || _spec.rainRate < 0.0)
  {
    _error = "<rain_rate> must be a number of mm/h, 0 or more";
    return false;
  }
  if (!_spec.fogColour.IsFinite())
  {
    _error = "<fog_colour> must be three numbers, 0 to 1";
    return false;
  }
  AtmosphereData out;
  out.generation = _out.generation;
  out.visibility = _spec.visibility;
  out.rainRate = _spec.rainRate;
  if (out.rainRate > kMaxRainRate)
  {
    out.rainRate = kMaxRainRate;
    _warning = "<rain_rate> held to 1000 mm/h";
  }
  out.fogColour.Set(std::clamp(_spec.fogColour.X(), 0.0, 1.0),
                    std::clamp(_spec.fogColour.Y(), 0.0, 1.0),
                    std::clamp(_spec.fogColour.Z(), 0.0, 1.0));
  if (out.fogColour != _spec.fogColour)
  {
    if (!_warning.empty())
      _warning += "; ";
    _warning += "<fog_colour> held to 0 to 1";
  }
  out.extinction =
      FogExtinction(out.visibility) + RainExtinction(out.rainRate);
  _out = out;
  return true;
}

//////////////////////////////////////////////////
bool SameAir(const AtmosphereData &_a, const AtmosphereData &_b)
{
  return _a.visibility == _b.visibility && _a.rainRate == _b.rainRate &&
         _a.extinction == _b.extinction && _a.fogColour == _b.fogColour;
}
}  // namespace gz::sim::atmosphere
