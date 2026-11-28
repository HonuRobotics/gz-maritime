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
#include "gz/sim/lens_drops/Sea.hh"

#include <algorithm>
#include <cmath>

namespace gz::sim::lens_drops
{
//////////////////////////////////////////////////
SeaParams Sanitize(const SeaParams &_params)
{
  const SeaParams defaults;
  SeaParams p;
  p.sprayHeight = std::isfinite(_params.sprayHeight) ?
      std::clamp(_params.sprayHeight, 0.0, 10.0) : defaults.sprayHeight;
  p.spraySpeed = std::isfinite(_params.spraySpeed) ?
      std::clamp(_params.spraySpeed, 0.1, 20.0) : defaults.spraySpeed;
  p.salinity = std::isfinite(_params.salinity) ?
      std::clamp(_params.salinity, 0.0, 1.0) : defaults.salinity;
  return p;
}

//////////////////////////////////////////////////
SeaWatch::SeaWatch(const SeaParams &_params) : params(Sanitize(_params))
{
}

//////////////////////////////////////////////////
const SeaParams &SeaWatch::Parameters() const
{
  return this->params;
}

//////////////////////////////////////////////////
bool SeaWatch::Watching() const
{
  return this->params.sprayHeight > 0.0;
}

//////////////////////////////////////////////////
SeaEvent SeaWatch::Step(double _dt, double _height)
{
  SeaEvent event;
  if (!std::isfinite(_dt) || _dt <= 0.0 || !std::isfinite(_height))
  {
    this->Forget();
    return event;
  }
  this->sinceSplash += _dt;
  if (!this->known)
  {
    this->known = true;
    this->height = _height;
    this->closing = 0.0;
    return event;
  }
  // Out of the water again: the wave that was over the lens runs off it
  if (this->height < 0.0 && _height >= 0.0)
    event.flood = true;
  // The closing speed, smoothed over kClosingSmooth whatever the step
  const double now = (this->height - _height) / _dt;
  this->closing += (now - this->closing) *
      (1.0 - std::exp(-_dt / kClosingSmooth));
  this->height = _height;
  const double start = kSprayStart * this->params.spraySpeed;
  // Once the closing has fallen away, the next approach can throw again
  if (this->thrown && this->closing < 0.5 * start)
    this->thrown = false;
  // Under the water, or out of its reach: no approach to follow
  if (_height < 0.0 || _height >= this->params.sprayHeight)
  {
    this->peak = 0.0;
    return event;
  }
  if (!this->thrown && this->closing > start)
    this->peak = std::max(this->peak, this->closing);
  // The approach ends at the water, or short of it as the closing eases
  const bool ended =
      _height < kSprayImpact * this->params.sprayHeight ||
      this->closing < kSprayEase * this->peak;
  if (this->peak > 0.0 && ended && this->sinceSplash >= kSprayPause)
  {
    const double ratio = this->peak / this->params.spraySpeed;
    event.splash = std::min(1.0, ratio * ratio);
    this->sinceSplash = 0.0;
    this->peak = 0.0;
    this->thrown = true;
  }
  return event;
}

//////////////////////////////////////////////////
void SeaWatch::Forget()
{
  this->known = false;
  this->closing = 0.0;
  this->peak = 0.0;
  this->thrown = false;
}

//////////////////////////////////////////////////
bool SeaWatch::Under() const
{
  return this->known && this->height < 0.0;
}
}  // namespace gz::sim::lens_drops
