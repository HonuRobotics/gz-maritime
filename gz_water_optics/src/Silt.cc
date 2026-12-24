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

#include "gz/sim/water_optics/Silt.hh"

#include <algorithm>
#include <cmath>

namespace gz::sim::water_optics
{
namespace
{
/// \brief pi^1.5: the volume of exp(-d^2 / r^2) is this times r^3.
constexpr double kPi15 = 5.568327996831708;

/// \brief Whether a number can be used as a positive quantity.
bool Positive(double _v)
{
  return std::isfinite(_v) && _v > 0.0;
}

/// \brief Whether a point is finite.
bool Finite(const math::Vector3d &_v)
{
  return std::isfinite(_v.X()) && std::isfinite(_v.Y()) &&
         std::isfinite(_v.Z());
}

/// \brief Add sediment to a cloud: the centre moves towards it by its
/// share, and the cloud is young again by that share.
void Join(SiltPuff &_puff, const math::Vector3d &_where, double _amount)
{
  const double total = _puff.amount + _amount;
  const double share = _amount / total;
  _puff.centre += (_where - _puff.centre) * share;
  _puff.age *= 1.0 - share;
  _puff.amount = total;
}
}  // namespace

//////////////////////////////////////////////////
double SiltPuff::Density() const
{
  if (!(this->radius > 0.0))
    return 0.0;
  return this->amount / (kPi15 * this->radius * this->radius * this->radius);
}

//////////////////////////////////////////////////
void SiltClouds::SetBehaviour(const SiltBehaviour &_behaviour)
{
  const SiltBehaviour defaults;
  this->behaviour.settleTime = Positive(_behaviour.settleTime) ?
      _behaviour.settleTime : defaults.settleTime;
  this->behaviour.spread = Positive(_behaviour.spread) ?
      _behaviour.spread : defaults.spread;
  this->behaviour.rise = std::isfinite(_behaviour.rise) &&
      _behaviour.rise >= 0.0 ? _behaviour.rise : defaults.rise;
  this->behaviour.startRadius = Positive(_behaviour.startRadius) ?
      _behaviour.startRadius : defaults.startRadius;
  this->behaviour.minDensity = Positive(_behaviour.minDensity) ?
      _behaviour.minDensity : defaults.minDensity;
  this->behaviour.max =
      std::clamp<std::size_t>(_behaviour.max, 1, defaults.max);
  if (this->puffs.size() > this->behaviour.max)
    this->puffs.resize(this->behaviour.max);
}

//////////////////////////////////////////////////
const SiltBehaviour &SiltClouds::Behaviour() const
{
  return this->behaviour;
}

//////////////////////////////////////////////////
bool SiltClouds::Emit(const math::Vector3d &_where, double _amount)
{
  if (!Positive(_amount) || !Finite(_where))
    return false;
  // The young cloud it lands in, the nearest cloud, and the thinnest
  SiltPuff *inside = nullptr;
  SiltPuff *nearest = nullptr;
  SiltPuff *thinnest = nullptr;
  double best = 0.0;
  for (auto &p : this->puffs)
  {
    const double d = p.centre.Distance(_where);
    if (!nearest || d < best)
    {
      nearest = &p;
      best = d;
    }
    if (!thinnest || p.amount < thinnest->amount)
      thinnest = &p;
    if (p.age < 3.0 && d < 0.75 * p.radius &&
        (!inside || d < inside->centre.Distance(_where)))
    {
      inside = &p;
    }
  }
  if (inside)
  {
    Join(*inside, _where, _amount);
    return true;
  }
  SiltPuff fresh;
  fresh.centre = _where;
  fresh.radius = this->behaviour.startRadius;
  fresh.amount = _amount;
  if (this->puffs.size() < this->behaviour.max)
  {
    this->puffs.push_back(fresh);
    return true;
  }
  if (_amount > thinnest->amount)
    *thinnest = fresh;
  else
    Join(*nearest, _where, _amount);
  return true;
}

//////////////////////////////////////////////////
void SiltClouds::Step(double _dt)
{
  if (!Positive(_dt))
    return;
  const auto &b = this->behaviour;
  for (auto &p : this->puffs)
  {
    // The rise dies away over 5 s: the integral of rise exp(-age / 5)
    p.centre.Z() += b.rise * 5.0 *
        (std::exp(-p.age / 5.0) - std::exp(-(p.age + _dt) / 5.0));
    p.radius = std::sqrt(p.radius * p.radius + 4.0 * b.spread * _dt);
    p.amount *= std::exp(-_dt / b.settleTime);
    p.age += _dt;
  }
  this->puffs.erase(
      std::remove_if(this->puffs.begin(), this->puffs.end(),
                     [&b](const SiltPuff &_p)
                     { return _p.Density() < b.minDensity; }),
      this->puffs.end());
}

//////////////////////////////////////////////////
void SiltClouds::Clear()
{
  this->puffs.clear();
}

//////////////////////////////////////////////////
const std::vector<SiltPuff> &SiltClouds::Puffs() const
{
  return this->puffs;
}

//////////////////////////////////////////////////
bool SiltData::operator==(const SiltData &_other) const
{
  if (this->colour != _other.colour ||
      this->puffs.size() != _other.puffs.size())
  {
    return false;
  }
  for (std::size_t i = 0; i < this->puffs.size(); ++i)
  {
    const auto &a = this->puffs[i];
    const auto &b = _other.puffs[i];
    if (a.centre != b.centre || a.radius != b.radius ||
        a.amount != b.amount || a.age != b.age)
    {
      return false;
    }
  }
  return true;
}

//////////////////////////////////////////////////
SiltEmissionData WashOnSeabed(const math::Vector3d &_nozzle,
                              const math::Vector3d &_wash, double _speed,
                              double _seabedZ, double _reach,
                              double _fullRate)
{
  SiltEmissionData out;
  if (!Finite(_nozzle) || !Finite(_wash) || !std::isfinite(_speed) ||
      !std::isfinite(_seabedZ) || !Positive(_reach) || !Positive(_fullRate))
  {
    return out;
  }
  // Not pointing down, or the nozzle under the seabed
  if (_wash.Z() > -0.05 || _nozzle.Z() < _seabedZ)
    return out;
  const double along = (_nozzle.Z() - _seabedZ) / -_wash.Z();
  if (along > _reach)
    return out;
  const double speed = std::clamp(std::abs(_speed), 0.0, 1.0);
  out.where = _nozzle + _wash * along;
  out.where.Z() = _seabedZ;
  out.rate = _fullRate * speed * speed * (1.0 - along / _reach);
  return out;
}
}  // namespace gz::sim::water_optics
