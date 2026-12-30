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
#ifndef GZ_MARITIME_WATERPRESSURE_HH_
#define GZ_MARITIME_WATERPRESSURE_HH_

#include <memory>

#include <gz/sim/System.hh>

namespace gz::sim::maritime
{
  class WaterPressurePrivate;

  /// \brief The pressure of the water of a world, read by sensors.
  ///
  /// A world system that serves a custom sensor,
  /// `<sensor type="custom" gz:type="water_pressure">` on any link: a depth
  /// sensor such as a Blue Robotics Bar30. It finds the sensors on every
  /// model, nested or spawned later under any name included, and each reads
  /// the absolute pressure at its depth,
  /// surface_pressure + density * g * depth, in pascals, where depth is how
  /// far the sensor is below `<surface_z>` and g is the magnitude of the
  /// world's gravity. Above the water it reads the surface pressure. The
  /// water is still: the level is flat and waves are ignored.
  ///
  /// A reading is published as gz.msgs.FluidPressure: the pressure, its
  /// variance and a header with the simulation time and the frame id. A
  /// sensor nobody listens to publishes nothing and costs nothing; a new
  /// subscriber gets a reading at the next step, then at the sensor's rate.
  ///
  /// This comment is the reference for the parameters: the docs and the
  /// package README link here.
  ///
  /// The sensor's elements:
  ///
  /// * `<topic>`: default the sensor's scoped name with `/water_pressure`
  ///   after it.
  /// * `<frame_id>`: default `model::link::sensor`.
  /// * `<update_rate>`: Hz of simulation time; 0, the default, is a reading
  ///   every step.
  /// * `<gz:water_pressure><noise>`: the same `<noise>` every Gazebo sensor
  ///   takes, applied to the pressure in pascals. Its standard deviation
  ///   squared is the variance, 0 without noise. It draws from the generator
  ///   `gz sim --seed` seeds. A sensor whose block is not valid is not
  ///   created, with an error.
  /// * `<always_on>` changes nothing.
  ///
  /// World plugin parameters:
  ///
  /// * `<density>`: kg/m^3 of the water, default 1000. Sea water is about
  ///   1025.
  /// * `<surface_z>`: world z of the water surface, m, default 0.
  /// * `<surface_pressure>`: Pa, the pressure of the air on the surface,
  ///   default 101325.
  ///
  /// A value that is not a finite number, or a density not above zero, is
  /// an error that names it, and the default stays. The system belongs once
  /// in a world; a second copy publishes every reading again, on the same
  /// topic, and is warned about.
  class WaterPressure
    : public System,
      public ISystemConfigure,
      public ISystemPostUpdate,
      public ISystemReset
  {
    /// \brief Constructor.
    public: WaterPressure();

    /// \brief Destructor.
    public: ~WaterPressure() override;

    // Documentation inherited.
    public: void Configure(const Entity &_entity,
                           const std::shared_ptr<const sdf::Element> &_sdf,
                           EntityComponentManager &_ecm,
                           EventManager &_eventMgr) override;

    // Documentation inherited.
    public: void PostUpdate(const UpdateInfo &_info,
                            const EntityComponentManager &_ecm) override;

    // Documentation inherited.
    public: void Reset(const UpdateInfo &_info,
                       EntityComponentManager &_ecm) override;

    /// \brief Private data pointer.
    private: std::unique_ptr<WaterPressurePrivate> dataPtr;
  };
}

#endif
