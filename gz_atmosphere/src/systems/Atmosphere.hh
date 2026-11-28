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
#ifndef GZ_SIM_MARITIME_SYSTEMS_ATMOSPHERE_HH_
#define GZ_SIM_MARITIME_SYSTEMS_ATMOSPHERE_HH_

#include <memory>

#include <gz/sim/System.hh>

namespace gz::sim::maritime
{
  class AtmospherePrivate;

  /// \brief The optics of the world's air: its fog and its rain.
  ///
  /// A world system that owns the air as a recipe, the Atmosphere
  /// component on the world entity, so every camera in the world sees the
  /// same weather. Without it, the world has clear, dry air.
  ///
  /// World plugin parameters, all optional:
  ///
  /// * `<visibility>`: how far a black target can be told from the horizon,
  ///   m. Default 0: no fog.
  /// * `<fog_colour>`: the colour far things fade to, R G B, 0 to 1.
  ///   Default 0.78 0.80 0.82.
  /// * `<rain_rate>`: the rain, mm/h, default 0, up to 1000. It hides far
  ///   things too.
  ///
  /// Topics, on the world's name:
  ///
  /// * `/world/<world>/atmosphere/set` (gz.msgs.Param): change it while
  ///   running. Keys as the tags; the numbers as numbers or strings, the
  ///   colour as a string ("0.7 0.7 0.75"). A message applies whole or not
  ///   at all.
  /// * `/world/<world>/atmosphere_info` (gz.msgs.Param): the resolved air,
  ///   as ground truth, with `extinction` (1/m) and `generation`: on every
  ///   change, and once a second of wall time.
  class Atmosphere
    : public System,
      public ISystemConfigure,
      public ISystemPreUpdate,
      public ISystemPostUpdate,
      public ISystemReset
  {
    /// \brief Constructor.
    public: Atmosphere();

    /// \brief Destructor.
    public: ~Atmosphere() override;

    // Documentation inherited.
    public: void Configure(const Entity &_entity,
                           const std::shared_ptr<const sdf::Element> &_sdf,
                           EntityComponentManager &_ecm,
                           EventManager &_eventMgr) override;

    // Documentation inherited.
    public: void PreUpdate(const UpdateInfo &_info,
                           EntityComponentManager &_ecm) override;

    // Documentation inherited.
    public: void PostUpdate(const UpdateInfo &_info,
                            const EntityComponentManager &_ecm) override;

    // Documentation inherited.
    public: void Reset(const UpdateInfo &_info,
                       EntityComponentManager &_ecm) override;

    /// \brief Private data.
    private: std::unique_ptr<AtmospherePrivate> dataPtr;
  };
}  // namespace gz::sim::maritime

#endif  // GZ_SIM_MARITIME_SYSTEMS_ATMOSPHERE_HH_
