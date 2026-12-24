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
#ifndef GZ_SIM_MARITIME_SYSTEMS_SILT_HH_
#define GZ_SIM_MARITIME_SYSTEMS_SILT_HH_

#include <memory>

#include <gz/sim/System.hh>

namespace gz::sim::maritime
{
  class SiltPrivate;
  class SiltWashPrivate;

  /// \brief The silt in the world's water: clouds of sediment, stirred up
  /// at points, that spread, rise a little and settle.
  ///
  /// A world system that owns the clouds as the Silt component on the
  /// world entity, which the underwater rendering draws. Sediment is
  /// stirred up by any entity carrying a SiltEmission component (a
  /// thruster's link, written by the silt wash system) and by the emit
  /// topic.
  ///
  /// World plugin parameters, all optional:
  ///
  /// * `<settle_time>`: seconds for the sediment in the water to fall to
  ///   1/e, default 30.
  /// * `<spread>`: how fast a cloud spreads, m^2/s, default 0.02.
  /// * `<rise>`: how fast a fresh cloud rises, m/s, default 0.05.
  /// * `<start_radius>`: the radius of a fresh puff, m, default 0.25.
  /// * `<colour>`: the sediment's colour, R G B, 0 to 1, default
  ///   0.55 0.48 0.36 (sand).
  ///
  /// Topics, on the world's name:
  ///
  /// * `/world/<world>/silt/emit` (gz.msgs.Param): stir sediment up at
  ///   `x`, `y`, `z` (world, m), `amount` of it (m^2; 1 is a puff that
  ///   hides what is behind it for a few seconds). `clear` (any value)
  ///   takes every cloud away. A message applies whole or not at all.
  /// * `/world/<world>/silt/state` (gz.msgs.Param): `count`, the clouds,
  ///   and `amount`, the sediment in the water, twice a simulated second
  ///   while either changes.
  class Silt
    : public System,
      public ISystemConfigure,
      public ISystemPreUpdate,
      public ISystemReset
  {
    /// \brief Constructor.
    public: Silt();

    /// \brief Destructor.
    public: ~Silt() override;

    // Documentation inherited.
    public: void Configure(const Entity &_entity,
                           const std::shared_ptr<const sdf::Element> &_sdf,
                           EntityComponentManager &_ecm,
                           EventManager &_eventMgr) override;

    // Documentation inherited.
    public: void PreUpdate(const UpdateInfo &_info,
                           EntityComponentManager &_ecm) override;

    // Documentation inherited.
    public: void Reset(const UpdateInfo &_info,
                       EntityComponentManager &_ecm) override;

    /// \brief Private data.
    private: std::unique_ptr<SiltPrivate> dataPtr;
  };

  /// \brief A vehicle's thrusters stirring up the seabed: a model plugin
  /// that, for each nozzle, writes what its wash stirs up as a
  /// SiltEmission component on the nozzle's link. The world's silt system
  /// turns it into clouds; without one in the world, nothing shows.
  ///
  /// The seabed is a flat plane at `<seabed_z>`: on a sloping bed, give the
  /// depth where the vehicle works.
  ///
  /// Model plugin parameters:
  ///
  /// * `<seabed_z>`: world z of the seabed, m. Required.
  /// * `<reach>`: how far a wash still moves sediment, m, default 1.5.
  /// * `<rate>`: sediment per second at full speed with the nozzle on the
  ///   seabed, m^2/s, default 2.
  /// * `<nozzle>`, one per thruster:
  ///   * `<link>`: the link the wash leaves from. Required.
  ///   * `<joint>`: the propeller's joint; its speed says how hard and
  ///     which way. Required.
  ///   * `<axis>`: the direction the water is thrown when the joint turns
  ///     the positive way, in the link's frame. Default `0 0 -1`.
  ///   * `<full_speed>`: the joint speed of full thrust, rad/s, default
  ///     100.
  class SiltWash
    : public System,
      public ISystemConfigure,
      public ISystemPreUpdate
  {
    /// \brief Constructor.
    public: SiltWash();

    /// \brief Destructor.
    public: ~SiltWash() override;

    // Documentation inherited.
    public: void Configure(const Entity &_entity,
                           const std::shared_ptr<const sdf::Element> &_sdf,
                           EntityComponentManager &_ecm,
                           EventManager &_eventMgr) override;

    // Documentation inherited.
    public: void PreUpdate(const UpdateInfo &_info,
                           EntityComponentManager &_ecm) override;

    /// \brief Private data.
    private: std::unique_ptr<SiltWashPrivate> dataPtr;
  };
}  // namespace gz::sim::maritime

#endif  // GZ_SIM_MARITIME_SYSTEMS_SILT_HH_
