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
#ifndef GZ_SIM_ATMOSPHERE_ATMOSPHERE_HH_
#define GZ_SIM_ATMOSPHERE_ATMOSPHERE_HH_

#include <cstdint>
#include <istream>
#include <limits>
#include <ostream>
#include <string>

#include <gz/math/Vector3.hh>

namespace gz::sim::atmosphere
{
/// \brief What a world asks of its air.
struct AtmosphereSpec
{
  /// \brief How far a black target can be told from the horizon in the
  /// fog or haze, m (the meteorological range). 0: clear air, no limit.
  double visibility{0.0};

  /// \brief The colour far things fade to, R G B, 0 to 1: the light the
  /// fog itself sends to the eye.
  math::Vector3d fogColour{0.78, 0.80, 0.82};

  /// \brief The rain, mm/h. 0: none. It hides far things too, on top of
  /// the fog.
  double rainRate{0.0};
};

/// \brief The air's optics, resolved: what every consumer reads.
struct AtmosphereData
{
  /// \brief The visibility asked for, m; 0 for no fog.
  double visibility{0.0};

  /// \brief The colour far things fade to.
  math::Vector3d fogColour{0.78, 0.80, 0.82};

  /// \brief The rain, mm/h.
  double rainRate{0.0};

  /// \brief How fast light is lost with range, 1/m: the fog's and the
  /// rain's together. 0 in clear, dry air.
  double extinction{0.0};

  /// \brief Goes up on every change, so a consumer knows to re-read.
  std::uint64_t generation{0};
};

/// \brief Contrast left at the visibility, by its definition: 2 %.
/// Extinction times visibility is -ln(0.02).
constexpr double kKoschmieder = 3.912023005428146;

/// \brief The most rain taken, mm/h: more is held to it.
constexpr double kMaxRainRate = 1000.0;

/// \brief How fast fog of a visibility loses light, by Koschmieder's law.
/// \param[in] _visibility The visibility, m.
/// \return 3.912 / visibility, 1/m; 0 for a visibility that is not
/// positive.
double FogExtinction(double _visibility);

/// \brief How fast rain loses light: 0.312 R^0.67 per km, R in mm/h
/// (Atlas, 1953, as it is usually quoted; not checked against the paper).
/// \param[in] _rainRate The rain, mm/h.
/// \return The extinction, 1/m; 0 without rain.
double RainExtinction(double _rainRate);

/// \brief How thick the rain is drawn: the chance that a cell of the
/// renderers' grid of streaks holds one. It grows as the square root of
/// the rain, to 0.5 at 100 mm/h and no more. A look, not a measurement.
/// \param[in] _rainRate The rain, mm/h.
/// \return 0 without rain, up to 0.5.
double StreakChance(double _rainRate);

/// \brief How far one can see through air of an extinction.
/// \param[in] _extinction 1/m.
/// \return 3.912 / extinction, m; infinity in clear air.
double VisibilityOf(double _extinction);

/// \brief What is left of a thing's light after a range of the air.
/// \param[in] _data The air.
/// \param[in] _range m; negative counts as 0.
/// \return exp(-extinction range), 1 down to 0. The rest of what is seen
/// is the fog's colour.
double Transmittance(const AtmosphereData &_data, double _range);

/// \brief Turn what a world asks for into the air's optics.
/// \param[in] _spec What the world asks for.
/// \param[out] _out The optics, when the spec is valid; its generation is
/// left as it was.
/// \param[out] _error Why not, when it is invalid: a visibility or rain
/// that is negative or not a number, a colour that is not three numbers.
/// \param[out] _warning Set when the spec is valid but was changed: a
/// colour held to 0 to 1, rain held to kMaxRainRate.
/// \return True if the spec is valid.
bool Resolve(const AtmosphereSpec &_spec, AtmosphereData &_out,
             std::string &_error, std::string &_warning);

/// \brief Whether two are the same air, their generation aside.
/// \param[in] _a One.
/// \param[in] _b The other.
/// \return True if they are.
bool SameAir(const AtmosphereData &_a, const AtmosphereData &_b);

/// \brief Whether two are equal, generation and all (for the component).
inline bool operator==(const AtmosphereData &_a, const AtmosphereData &_b)
{
  return SameAir(_a, _b) && _a.generation == _b.generation;
}

/// \brief Whether two differ.
inline bool operator!=(const AtmosphereData &_a, const AtmosphereData &_b)
{
  return !(_a == _b);
}

/// \brief Write the air at full precision.
/// \param[in] _os Stream.
/// \param[in] _d The air.
/// \return The stream.
inline std::ostream &operator<<(std::ostream &_os, const AtmosphereData &_d)
{
  const auto old = _os.precision(std::numeric_limits<double>::max_digits10);
  _os << _d.generation << ' ' << _d.visibility << ' ' << _d.rainRate << ' '
      << _d.extinction << ' ' << _d.fogColour.X() << ' ' << _d.fogColour.Y()
      << ' ' << _d.fogColour.Z();
  _os.precision(old);
  return _os;
}

/// \brief Read air written by operator<<.
/// \param[in] _is Stream.
/// \param[out] _d The air.
/// \return The stream.
inline std::istream &operator>>(std::istream &_is, AtmosphereData &_d)
{
  double r{0}, g{0}, b{0};
  _is >> _d.generation >> _d.visibility >> _d.rainRate >> _d.extinction
      >> r >> g >> b;
  _d.fogColour.Set(r, g, b);
  return _is;
}
}  // namespace gz::sim::atmosphere

#endif  // GZ_SIM_ATMOSPHERE_ATMOSPHERE_HH_
