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
#ifndef GZ_SIM_WAKE_WAKE_HH_
#define GZ_SIM_WAKE_WAKE_HH_

#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <vector>

#include <gz/math/Pose3.hh>
#include <gz/math/Vector2.hh>
#include <gz/math/Vector3.hh>

#include "gz/sim/wake/WakeField.hh"

namespace gz::sim::wake
{
/// \brief One hull of a vehicle at its waterline: an ellipse.
struct Hull
{
  /// \brief The ellipse's centre at the waterline, in the model's frame;
  /// its length along the pose's x. Only x, y, z and the yaw count.
  math::Pose3d pose;

  /// \brief Length, beam and draft, m, all positive.
  double length{1.0};
  double beam{0.5};
  double draft{0.1};

  public: bool operator==(const Hull &_other) const;
};

/// \brief What makes a vehicle leave a wake: its hulls, one or a few (a
/// catamaran has two).
struct WakeSourceData
{
  /// \brief At most this many hulls.
  static constexpr std::size_t kMaxHulls = 4;

  std::vector<Hull> hulls;

  /// \brief Set every hull's draft, the depth of its hollow, so that the
  /// hollows hold a vehicle's weight, as the water under a hull does at
  /// rest (Havelock's model of a ship as a pressure on the water): the same
  /// depth for every hull, the weight shared by their areas.
  /// \param[in] _mass The vehicle's mass, kg.
  /// \param[in] _density The water's, kg/m^3.
  /// \return False, the hulls unchanged, if either is not positive or
  /// there is no hull.
  public: bool Carry(double _mass, double _density);

  public: bool operator==(const WakeSourceData &_other) const;
  public: bool operator!=(const WakeSourceData &_other) const
  { return !(*this == _other); }
};

/// \brief Text form, for the component: the number of hulls, then each as
/// x y z yaw length beam draft. A read that is not that, or has more than
/// kMaxHulls hulls or a size that is not positive, fails and leaves the
/// data as it was.
std::ostream &operator<<(std::ostream &_out, const WakeSourceData &_data);
std::istream &operator>>(std::istream &_in, WakeSourceData &_data);

/// \brief Where a vehicle went, for the foam it leaves beyond its field.
struct TrailPoint
{
  /// \brief Where, in the world, m.
  math::Vector2d position;

  /// \brief When, simulation time, s.
  double time{0.0};

  /// \brief Its speed then, m/s.
  double speed{0.0};

  /// \brief The width of its hulls together, m.
  double width{0.0};
};

/// \brief The wakes of every vehicle in a world, stepped together.
///
/// Fed the vehicles where they are at each update, it steps every field to
/// that time in fixed steps of WakeSettings::step, the vehicles in between
/// where a straight line between the last two updates puts them; so the
/// wake is the same however often it is fed. Time going back (a reset)
/// clears everything; time standing still (a pause) steps nothing. A vehicle
/// that comes to the water, or leaves it, presses on it over a second.
///
/// Fields are few and costly: the vehicles nearest a focus point have one,
/// up to a number; the others leave only a trail. A field whose vehicle is
/// still and whose waves have died is not stepped.
class Wakes
{
  /// \brief A vehicle as seen at one update.
  public: struct Source
  {
    /// \brief Its model's pose in the world.
    math::Pose3d pose;

    /// \brief Its hulls.
    WakeSourceData data;
  };

  /// \brief The surface's height at a point, m: a hull far above or below
  /// it presses on nothing.
  public: using Surface = std::function<double(double, double)>;

  /// \brief At most this many trail points a vehicle, one every
  /// kTrailPeriod seconds while it goes faster than the foam's speed.
  public: static constexpr std::size_t kTrailPoints = 64;
  public: static constexpr double kTrailPeriod = 0.5;

  /// \param[in] _settings How each field is computed.
  /// \param[in] _fields At most this many fields.
  public: explicit Wakes(const WakeSettings &_settings = WakeSettings(),
                         std::size_t _fields = 4);

  public: ~Wakes();

  public: Wakes(Wakes &&) noexcept;

  public: Wakes &operator=(Wakes &&) noexcept;

  /// \brief The settings, validated.
  public: const WakeSettings &Settings() const;

  /// \brief Step every wake to a time.
  /// \param[in] _time Simulation time, s.
  /// \param[in] _sources Every vehicle, by a key of the caller's (its
  /// entity); one missing since the last update is gone.
  /// \param[in] _focus Fields go to the vehicles nearest it (a camera).
  /// \param[in] _surface The surface's height; null for a flat sea at 0.
  public: void Update(double _time,
                      const std::map<std::uint64_t, Source> &_sources,
                      const math::Vector3d &_focus,
                      const Surface &_surface = nullptr);

  /// \brief Forget every wake.
  public: void Clear();

  /// \brief The vehicles with a field, nearest the focus first.
  public: std::vector<std::uint64_t> WithFields() const;

  /// \brief A vehicle's field, or null.
  public: const WakeField *Field(std::uint64_t _key) const;

  /// \brief A vehicle's trail, oldest first, or null if it is not known.
  public: const std::deque<TrailPoint> *Trail(std::uint64_t _key) const;

  /// \brief A vehicle's velocity in the world, m/s, as last stepped.
  public: math::Vector2d Velocity(std::uint64_t _key) const;

  /// \brief The height of every field that covers a point but one
  /// vehicle's, m: what that vehicle would feel of the others' wakes.
  /// \param[in] _point The point, in the world.
  /// \param[in] _except The vehicle left out; one not known leaves none out.
  public: double Height(const math::Vector2d &_point,
                        std::uint64_t _except) const;

  /// \brief The simulation time stepped to.
  public: double Time() const;

  private: class Implementation;
  private: std::unique_ptr<Implementation> impl;
};
}  // namespace gz::sim::wake

#endif  // GZ_SIM_WAKE_WAKE_HH_
