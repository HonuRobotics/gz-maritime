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

#ifndef GZ_SIM_WATER_OPTICS_SILT_HH_
#define GZ_SIM_WATER_OPTICS_SILT_HH_

#include <cstddef>
#include <iomanip>
#include <istream>
#include <limits>
#include <ostream>
#include <vector>

#include <gz/math/Vector3.hh>

namespace gz::sim::water_optics
{
/// \brief One cloud of stirred sediment: a Gaussian ball of murk,
/// extinction(d) = Density() exp(-d^2 / radius^2), d from its centre.
struct SiltPuff
{
  /// \brief Its centre, world frame, m.
  math::Vector3d centre;

  /// \brief Its radius, m: where the murk is 1/e of the centre's.
  double radius{0.25};

  /// \brief How much sediment it holds: the extinction integrated over
  /// its volume, m^2. Settling takes it away; spreading does not.
  double amount{0.0};

  /// \brief Seconds since it was stirred up.
  double age{0.0};

  /// \brief The extinction at its centre, 1/m: amount / (pi^1.5 radius^3).
  /// \return The extinction, 0 for a puff with no radius.
  public: double Density() const;
};

/// \brief How silt behaves once it is in the water.
struct SiltBehaviour
{
  /// \brief Seconds for the sediment in the water to fall to 1/e.
  double settleTime{30.0};

  /// \brief How fast a cloud spreads, m^2/s: radius^2 grows by four times
  /// this every second, as a diffusing cloud's does.
  double spread{0.02};

  /// \brief How fast a fresh cloud rises, m/s, thrown up by what stirred
  /// it; the rise dies away over a few seconds.
  double rise{0.05};

  /// \brief The radius of a fresh puff, m.
  double startRadius{0.25};

  /// \brief The most clouds kept; the renderer draws this many.
  std::size_t max{8};

  /// \brief A cloud whose centre is thinner than this, 1/m, is gone.
  double minDensity{0.005};
};

/// \brief The silt in a world's water: a few clouds, stirred up at points,
/// that spread, rise a little, and settle. No Gazebo in it.
class SiltClouds
{
  /// \brief Set how the silt behaves. Values that are not positive numbers
  /// keep the defaults, but for the rise, which can be 0; max is held to 1
  /// to 8.
  /// \param[in] _behaviour The behaviour.
  public: void SetBehaviour(const SiltBehaviour &_behaviour);

  /// \brief How the silt behaves.
  /// \return The behaviour in use.
  public: const SiltBehaviour &Behaviour() const;

  /// \brief Stir sediment up at a point. It joins the cloud it lands in, if
  /// that one is young (under 3 s) and the point is within 0.75 of its
  /// radius; otherwise it is a new cloud, and with the clouds full it
  /// takes the place of the thinnest one if it holds more than that one,
  /// or else joins the nearest. Not a positive finite amount, or a point
  /// that is not finite: nothing.
  /// \param[in] _where The point, world frame, m.
  /// \param[in] _amount Sediment, m^2 (see SiltPuff::amount).
  /// \return True if it was taken.
  public: bool Emit(const math::Vector3d &_where, double _amount);

  /// \brief Move time on: clouds spread, rise, settle, and go.
  /// \param[in] _dt Seconds; not positive or not finite does nothing.
  public: void Step(double _dt);

  /// \brief Take every cloud away.
  public: void Clear();

  /// \brief The clouds.
  /// \return At most Behaviour().max of them.
  public: const std::vector<SiltPuff> &Puffs() const;

  /// \brief How it behaves.
  private: SiltBehaviour behaviour;

  /// \brief The clouds.
  private: std::vector<SiltPuff> puffs;
};

/// \brief The silt as the world carries it: its clouds and its colour.
struct SiltData
{
  /// \brief The clouds, at most 8.
  std::vector<SiltPuff> puffs;

  /// \brief The sediment's colour: what fraction of the light on it comes
  /// back, per R G B.
  math::Vector3d colour{0.55, 0.48, 0.36};

  /// \brief Whether two are the same silt.
  /// \param[in] _other The other.
  /// \return True if every cloud and the colour are equal.
  public: bool operator==(const SiltData &_other) const;

  /// \brief Whether two differ.
  /// \param[in] _other The other.
  /// \return True if they do.
  public: bool operator!=(const SiltData &_other) const
  { return !(*this == _other); }
};

/// \brief Sediment stirred up at a point this step, on the entity that
/// stirs it (a thruster's link).
struct SiltEmissionData
{
  /// \brief Where, world frame, m.
  math::Vector3d where;

  /// \brief Sediment per second, m^2/s; 0 for none.
  double rate{0.0};

  /// \brief Whether two are the same.
  /// \param[in] _other The other.
  /// \return True if they are.
  public: bool operator==(const SiltEmissionData &_other) const
  { return this->where == _other.where && this->rate == _other.rate; }

  /// \brief Whether two differ.
  /// \param[in] _other The other.
  /// \return True if they do.
  public: bool operator!=(const SiltEmissionData &_other) const
  { return !(*this == _other); }
};

/// \brief Write the silt at full precision.
/// \param[in] _os Stream.
/// \param[in] _d Silt.
/// \return The stream.
inline std::ostream &operator<<(std::ostream &_os, const SiltData &_d)
{
  const auto old = _os.precision(std::numeric_limits<double>::max_digits10);
  _os << _d.colour.X() << ' ' << _d.colour.Y() << ' ' << _d.colour.Z() << ' '
      << _d.puffs.size();
  for (const auto &p : _d.puffs)
  {
    _os << ' ' << p.centre.X() << ' ' << p.centre.Y() << ' ' << p.centre.Z()
        << ' ' << p.radius << ' ' << p.amount << ' ' << p.age;
  }
  _os.precision(old);
  return _os;
}

/// \brief Read silt written by operator<<. More than 8 clouds fails the
/// stream.
/// \param[in] _is Stream.
/// \param[out] _d Silt.
/// \return The stream.
inline std::istream &operator>>(std::istream &_is, SiltData &_d)
{
  double r{0}, g{0}, b{0};
  std::size_t n{0};
  _is >> r >> g >> b >> n;
  if (!_is || n > 8)
  {
    _is.setstate(std::ios::failbit);
    return _is;
  }
  _d.colour.Set(r, g, b);
  _d.puffs.assign(n, SiltPuff());
  for (auto &p : _d.puffs)
  {
    double x{0}, y{0}, z{0};
    _is >> x >> y >> z >> p.radius >> p.amount >> p.age;
    p.centre.Set(x, y, z);
  }
  return _is;
}

/// \brief Write an emission at full precision.
/// \param[in] _os Stream.
/// \param[in] _d Emission.
/// \return The stream.
inline std::ostream &operator<<(std::ostream &_os,
                                const SiltEmissionData &_d)
{
  const auto old = _os.precision(std::numeric_limits<double>::max_digits10);
  _os << _d.where.X() << ' ' << _d.where.Y() << ' ' << _d.where.Z() << ' '
      << _d.rate;
  _os.precision(old);
  return _os;
}

/// \brief Read an emission written by operator<<.
/// \param[in] _is Stream.
/// \param[out] _d Emission.
/// \return The stream.
inline std::istream &operator>>(std::istream &_is, SiltEmissionData &_d)
{
  double x{0}, y{0}, z{0};
  _is >> x >> y >> z >> _d.rate;
  _d.where.Set(x, y, z);
  return _is;
}

/// \brief What a thruster's wash stirs up from a flat seabed.
/// \param[in] _nozzle Where the wash leaves the thruster, world frame, m.
/// \param[in] _wash The direction the water is thrown, world frame, unit.
/// \param[in] _speed How hard, 0 (still) to 1 (full speed).
/// \param[in] _seabedZ World z of the seabed, m.
/// \param[in] _reach How far the wash still moves sediment, m.
/// \param[in] _fullRate Sediment per second at full speed with the nozzle
/// on the seabed, m^2/s.
/// \return Where the wash meets the seabed and how much it stirs up: the
/// speed squared, falling to nothing at the reach. A rate of 0 when the
/// wash does not point down, misses within the reach, or an input is not
/// finite.
SiltEmissionData WashOnSeabed(const math::Vector3d &_nozzle,
                              const math::Vector3d &_wash, double _speed,
                              double _seabedZ, double _reach,
                              double _fullRate);
}  // namespace gz::sim::water_optics

#endif  // GZ_SIM_WATER_OPTICS_SILT_HH_
