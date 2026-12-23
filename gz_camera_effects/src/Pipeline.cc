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
#include "gz/sim/camera_effects/Pipeline.hh"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

namespace gz::sim::camera_effects
{
//////////////////////////////////////////////////
PipelineParams Sanitize(const PipelineParams &_params)
{
  const PipelineParams defaults;
  const auto in = [](double _v, double _lo, double _hi, double _default)
  {
    return std::isfinite(_v) ? std::clamp(_v, _lo, _hi) : _default;
  };
  PipelineParams p;
  p.whiteBalance.Set(
      in(_params.whiteBalance.X(), 0.0, 8.0, defaults.whiteBalance.X()),
      in(_params.whiteBalance.Y(), 0.0, 8.0, defaults.whiteBalance.Y()),
      in(_params.whiteBalance.Z(), 0.0, 8.0, defaults.whiteBalance.Z()));
  p.exposure = in(_params.exposure, -6.0, 6.0, defaults.exposure);
  p.vignette = in(_params.vignette, 0.0, 1.0, defaults.vignette);
  p.noise = in(_params.noise, 0.0, 1.0, defaults.noise);
  p.readoutTime = in(_params.readoutTime, 0.0, 0.1, defaults.readoutTime);
  p.compression = in(_params.compression, 0.0, 1.0, defaults.compression);
  return p;
}

//////////////////////////////////////////////////
CameraRates RatesInCamera(const math::Vector3d &_angularVelocity,
                          const math::Quaterniond &_camera)
{
  CameraRates rates;
  if (!_angularVelocity.IsFinite())
    return rates;
  const math::Vector3d w = _camera.RotateVectorReverse(_angularVelocity);
  rates.yaw = w.Z();
  rates.pitch = -w.Y();
  rates.roll = w.X();
  return rates;
}

//////////////////////////////////////////////////
ShutterSkew RollingShutter(const CameraRates &_rates, double _readoutTime,
                           double _hfov, double _aspect)
{
  ShutterSkew skew;
  if (!std::isfinite(_readoutTime) || _readoutTime <= 0.0 ||
      !std::isfinite(_hfov) || _hfov <= 0.0 || _hfov >= M_PI ||
      !std::isfinite(_aspect) || _aspect <= 0.0)
  {
    return skew;
  }
  const double tanH = std::tan(_hfov / 2.0);
  const double tanV = tanH / _aspect;
  skew.across = _rates.yaw * _readoutTime / (2.0 * tanH);
  skew.down = _rates.pitch * _readoutTime / (2.0 * tanV);
  skew.turn = _rates.roll * _readoutTime;
  return skew;
}

//////////////////////////////////////////////////
bool PipelineDraws(const PipelineParams &_params, const ShutterSkew &_skew)
{
  return _params.whiteBalance != math::Vector3d::One ||
         _params.exposure != 0.0 || _params.vignette > 0.0 ||
         _params.noise > 0.0 || _params.compression > 0.0 ||
         std::abs(_skew.across) > 1e-5 || std::abs(_skew.down) > 1e-5 ||
         std::abs(_skew.turn) > 1e-5;
}
//////////////////////////////////////////////////
std::uint32_t Mix32(std::uint32_t _x)
{
  _x ^= _x >> 16;
  _x *= 0x7feb352du;
  _x ^= _x >> 15;
  _x *= 0x846ca68bu;
  _x ^= _x >> 16;
  return _x;
}

//////////////////////////////////////////////////
std::uint32_t NoiseKey(const std::string &_sensorName, std::uint32_t _seed)
{
  // FNV-1a of the name: the same on every platform and run
  std::uint32_t name = 2166136261u;
  for (const unsigned char c : _sensorName)
  {
    name ^= c;
    name *= 16777619u;
  }
  return Mix32(Mix32(name) ^ Mix32(_seed ^ 0x9e3779b9u));
}

//////////////////////////////////////////////////
std::uint32_t NoiseFrame(double _stamp)
{
  if (!std::isfinite(_stamp) || _stamp < 0.0)
    return 0u;
  return static_cast<std::uint32_t>(
      static_cast<std::uint64_t>(std::llround(_stamp * 1000.0)) &
      0xffffffffu);
}

}  // namespace gz::sim::camera_effects
