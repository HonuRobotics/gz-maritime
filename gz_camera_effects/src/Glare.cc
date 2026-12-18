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
#include "gz/sim/camera_effects/Glare.hh"

#include <algorithm>
#include <cmath>

namespace gz::sim::camera_effects
{
//////////////////////////////////////////////////
GlareParams Sanitize(const GlareParams &_params)
{
  const GlareParams defaults;
  const auto unit = [](double _v, double _default)
  {
    return std::isfinite(_v) ? std::clamp(_v, 0.0, 1.0) : _default;
  };
  GlareParams p;
  p.veil = unit(_params.veil, defaults.veil);
  p.bloom = unit(_params.bloom, defaults.bloom);
  p.flare = unit(_params.flare, defaults.flare);
  p.threshold = std::isfinite(_params.threshold) ?
      std::clamp(_params.threshold, 0.1, 1.0) : defaults.threshold;
  return p;
}

//////////////////////////////////////////////////
SunInImage ProjectSun(const math::Quaterniond &_camera,
                      const math::Vector3d &_towardsSun, double _hfov,
                      double _aspect)
{
  SunInImage out;
  if (!_towardsSun.IsFinite() || _towardsSun.Length() < 1e-9 ||
      !std::isfinite(_hfov) || _hfov <= 0.0 || _hfov >= M_PI ||
      !std::isfinite(_aspect) || _aspect <= 0.0)
  {
    return out;
  }
  // The sun in the camera's frame: x ahead, y to the image's left, z up it
  const math::Vector3d s =
      _camera.RotateVectorReverse(_towardsSun.Normalized());
  out.facing = s.X();
  if (s.X() <= 1e-6)
    return out;
  const double tanH = std::tan(_hfov / 2.0);
  const double tanV = tanH / _aspect;
  out.u = 0.5 - s.Y() / s.X() / (2.0 * tanH);
  out.v = 0.5 - s.Z() / s.X() / (2.0 * tanV);
  out.inFrame = out.u >= 0.0 && out.u <= 1.0 && out.v >= 0.0 && out.v <= 1.0;
  return out;
}

//////////////////////////////////////////////////
bool GlareDraws(const GlareParams &_params, const SunInImage &_sun,
                double _sunBrightness)
{
  if (_params.bloom > 0.0)
    return true;
  return (_params.veil > 0.0 || _params.flare > 0.0) && _sun.facing > 0.0 &&
         _sunBrightness > 0.0;
}
}  // namespace gz::sim::camera_effects
