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
#ifndef GZ_MARITIME_WAVERAY_HH_
#define GZ_MARITIME_WAVERAY_HH_

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>

#include <gz/math/Vector3.hh>

namespace gz::sim::maritime::waves_buoyancy
{
  /// \brief Where a ray first meets the water surface.
  ///
  /// The surface is z = _heightAt(x, y), with every point of it between
  /// _minZ and _maxZ. Only the part of the ray inside that band is searched:
  /// it is walked in steps of at most _step metres for the first point under
  /// the surface, then the crossing is narrowed by bisection to well under
  /// a millimetre.
  ///
  /// \param[in] _start Start of the ray, world frame.
  /// \param[in] _end End of the ray, world frame.
  /// \param[in] _heightAt World z of the surface over (x, y).
  /// \param[in] _minZ Lowest the surface can be.
  /// \param[in] _maxZ Highest the surface can be.
  /// \param[in] _step Longest step of the walk [m].
  /// \return Fraction of the way from _start to _end of the first crossing
  /// from above the surface to below it; +infinity if the ray never goes
  /// under it, or if it starts under it.
  inline double WaveRayFraction(const gz::math::Vector3d &_start,
      const gz::math::Vector3d &_end,
      const std::function<double(double, double)> &_heightAt,
      double _minZ, double _maxZ, double _step = 0.05)
  {
    constexpr double kMiss = std::numeric_limits<double>::infinity();
    const gz::math::Vector3d d = _end - _start;
    const double length = d.Length();
    if (!(length > 0.0))
      return kMiss;

    // The part of the ray inside the band [minZ, maxZ].
    double s0 = 0.0;
    double s1 = 1.0;
    if (std::abs(d.Z()) < 1e-12)
    {
      if (_start.Z() < _minZ || _start.Z() > _maxZ)
        return kMiss;
    }
    else
    {
      double a = (_minZ - _start.Z()) / d.Z();
      double b = (_maxZ - _start.Z()) / d.Z();
      if (a > b)
        std::swap(a, b);
      s0 = std::max(s0, a);
      s1 = std::min(s1, b);
      if (s0 > s1)
        return kMiss;
    }

    auto above = [&](double _s)
    {
      const gz::math::Vector3d p = _start + d * _s;
      return p.Z() - _heightAt(p.X(), p.Y());
    };

    // A ray that starts under the water sees no surface from above.
    if (above(0.0) <= 0.0)
      return kMiss;

    const int steps = std::max(1,
        static_cast<int>(std::ceil((s1 - s0) * length / _step)));
    const double ds = (s1 - s0) / steps;
    double lo = s0;
    if (above(lo) <= 0.0)
      return lo;
    for (int i = 1; i <= steps; ++i)
    {
      const double hi = s0 + i * ds;
      if (above(hi) <= 0.0)
      {
        double l = lo;
        double h = hi;
        for (int k = 0; k < 30 && (h - l) * length > 1e-4; ++k)
        {
          const double m = 0.5 * (l + h);
          if (above(m) > 0.0)
            l = m;
          else
            h = m;
        }
        return h;
      }
      lo = hi;
    }
    return kMiss;
  }
}

#endif
