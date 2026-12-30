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
#ifndef GZ_SIM_WAKE_WAKEHEIGHTS_HH_
#define GZ_SIM_WAKE_WAKEHEIGHTS_HH_

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <gz/math/Vector2.hh>

#include "gz/sim/wake/Wake.hh"

namespace gz::sim::wake
{
/// \brief The heights of a world's wakes at one time, as the physics feels
/// them: what each vehicle feels of the others' wakes. A copy, so it can be
/// read while the wakes step on.
class WakeHeights
{
  /// \brief One vehicle's field: its window and its heights as stored.
  public: struct Field
  {
    /// \brief The vehicle's key (its entity).
    std::uint64_t key{0};

    /// \brief The window's south west corner, m, the side of a cell, m, and
    /// the cells per side.
    math::Vector2d origin;
    double cell{0.15};
    int cells{0};

    /// \brief Heights as stored: the world cell (I, J) at
    /// (I mod N) + (J mod N) N.
    std::vector<float> height;
  };

  /// \brief No wakes.
  public: WakeHeights() = default;

  /// \brief Every field of a world's wakes, as they are now.
  public: explicit WakeHeights(const Wakes &_wakes);

  /// \brief The height of every field that covers a point but one
  /// vehicle's, m: as Wakes::Height.
  /// \param[in] _point The point, in the world.
  /// \param[in] _except The vehicle left out.
  public: double Height(const math::Vector2d &_point,
                        std::uint64_t _except) const;

  /// \brief The simulation time the wakes were stepped to, s.
  public: double Time() const { return this->time; }

  /// \brief The fields.
  public: const std::vector<Field> &Fields() const { return this->fields; }

  private: std::vector<Field> fields;
  private: double time{-1.0};
};

/// \brief Share a world's latest wake heights within the process: a world's
/// wake system publishes them, the physics of the same server reads them.
/// \param[in] _world The world's name.
/// \param[in] _heights The heights; null takes them away.
void PublishWakeHeights(const std::string &_world,
                        std::shared_ptr<const WakeHeights> _heights);

/// \brief A world's latest wake heights, or null when no wake system steps
/// them.
std::shared_ptr<const WakeHeights> LatestWakeHeights(
    const std::string &_world);
}  // namespace gz::sim::wake

#endif  // GZ_SIM_WAKE_WAKEHEIGHTS_HH_
