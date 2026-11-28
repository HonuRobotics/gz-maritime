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
#include "gz/sim/lens_drops/Film.hh"

#include <algorithm>
#include <cmath>

namespace gz::sim::lens_drops
{
//////////////////////////////////////////////////
FilmParams Sanitize(const FilmParams &_params)
{
  const FilmParams defaults;
  FilmParams p;
  p.fog = std::isfinite(_params.fog) ?
      std::clamp(_params.fog, 0.0, 1.0) : defaults.fog;
  p.fogTime = std::isfinite(_params.fogTime) ?
      std::clamp(_params.fogTime, 0.1, 3600.0) : defaults.fogTime;
  p.foulingRate = std::isfinite(_params.foulingRate) ?
      std::clamp(_params.foulingRate, 0.0, 3600.0) : defaults.foulingRate;
  return p;
}

//////////////////////////////////////////////////
LensFilm::LensFilm(const FilmParams &_params) : params(Sanitize(_params))
{
}

//////////////////////////////////////////////////
void LensFilm::SetParams(const FilmParams &_params)
{
  this->params = Sanitize(_params);
}

//////////////////////////////////////////////////
const FilmParams &LensFilm::Parameters() const
{
  return this->params;
}

//////////////////////////////////////////////////
void LensFilm::Step(double _dt)
{
  if (!std::isfinite(_dt) || _dt <= 0.0)
    return;
  // Towards where the fog ends up: the exact relaxation over the step
  this->fog += (this->params.fog - this->fog) *
      (1.0 - std::exp(-_dt / this->params.fogTime));
  // All but there is there: a port that clears ends up clear
  if (std::abs(this->params.fog - this->fog) < 0.1 * kFilmGone)
    this->fog = this->params.fog;
  this->fouling = std::min(
      1.0, this->fouling + this->params.foulingRate * _dt / 3600.0);
}

//////////////////////////////////////////////////
double LensFilm::Fog() const
{
  return this->fog;
}

//////////////////////////////////////////////////
double LensFilm::Fouling() const
{
  return this->fouling;
}

//////////////////////////////////////////////////
void LensFilm::SetFouling(double _level)
{
  if (std::isfinite(_level))
    this->fouling = std::clamp(_level, 0.0, 1.0);
}

//////////////////////////////////////////////////
bool LensFilm::Clear() const
{
  return this->fog < kFilmGone && this->fouling < kFilmGone;
}

//////////////////////////////////////////////////
void LensFilm::Reset()
{
  this->fog = 0.0;
  this->fouling = 0.0;
}
}  // namespace gz::sim::lens_drops
