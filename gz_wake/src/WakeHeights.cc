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
#include "gz/sim/wake/WakeHeights.hh"

#include <cmath>
#include <map>
#include <mutex>
#include <utility>

namespace gz::sim::wake
{
namespace
{
std::mutex &Mutex()
{
  static std::mutex m;
  return m;
}

std::map<std::string, std::shared_ptr<const WakeHeights>> &Shared()
{
  static std::map<std::string, std::shared_ptr<const WakeHeights>> s;
  return s;
}

int Wrap(std::int64_t _i, int _n)
{
  const std::int64_t m = _i % _n;
  return static_cast<int>(m < 0 ? m + _n : m);
}
}  // namespace

//////////////////////////////////////////////////
WakeHeights::WakeHeights(const Wakes &_wakes)
  : time(_wakes.Time())
{
  for (const auto key : _wakes.WithFields())
  {
    const WakeField *f = _wakes.Field(key);
    if (!f)
      continue;
    Field out;
    out.key = key;
    out.origin = f->Origin();
    out.cell = f->Settings().cell;
    out.cells = f->Settings().cells;
    f->Heights(out.height);
    this->fields.push_back(std::move(out));
  }
}

//////////////////////////////////////////////////
double WakeHeights::Height(const math::Vector2d &_point,
                           std::uint64_t _except) const
{
  double h = 0.0;
  for (const auto &f : this->fields)
  {
    if (f.key == _except || f.cells <= 0)
      continue;
    // Bilinear between cell centres, as WakeField samples
    const std::int64_t i0 = std::llround(f.origin.X() / f.cell);
    const std::int64_t j0 = std::llround(f.origin.Y() / f.cell);
    const double fx = _point.X() / f.cell - 0.5;
    const double fy = _point.Y() / f.cell - 0.5;
    const auto ci = static_cast<std::int64_t>(std::floor(fx));
    const auto cj = static_cast<std::int64_t>(std::floor(fy));
    const double tx = fx - ci;
    const double ty = fy - cj;
    for (int dj = 0; dj < 2; ++dj)
    {
      for (int di = 0; di < 2; ++di)
      {
        const std::int64_t i = ci + di, j = cj + dj;
        if (i < i0 || i >= i0 + f.cells || j < j0 || j >= j0 + f.cells)
          continue;
        const double w = (di ? tx : 1.0 - tx) * (dj ? ty : 1.0 - ty);
        h += w * f.height[static_cast<std::size_t>(Wrap(j, f.cells)) *
                          f.cells + Wrap(i, f.cells)];
      }
    }
  }
  return h;
}

//////////////////////////////////////////////////
void PublishWakeHeights(const std::string &_world,
                        std::shared_ptr<const WakeHeights> _heights)
{
  const std::lock_guard<std::mutex> lock(Mutex());
  if (_heights)
    Shared()[_world] = std::move(_heights);
  else
    Shared().erase(_world);
}

//////////////////////////////////////////////////
std::shared_ptr<const WakeHeights> LatestWakeHeights(const std::string &_world)
{
  const std::lock_guard<std::mutex> lock(Mutex());
  const auto it = Shared().find(_world);
  return it == Shared().end() ? nullptr : it->second;
}
}  // namespace gz::sim::wake
