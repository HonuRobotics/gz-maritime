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
#ifndef GZ_MARITIME_WAVERAYCAST_HH_
#define GZ_MARITIME_WAVERAYCAST_HH_

#include <memory>

#include <gz/sim/System.hh>

namespace gz::sim::maritime
{
  class WaveRaycastPrivate;

  /// \brief Physics rays that also hit the water surface.
  ///
  /// The physics engine casts the rays of the CPU lidars (`type="lidar"`
  /// sensors, gz-sim-cpu-lidar-system) against collision shapes, and the
  /// sea has none: a CPU lidar sees the seabed, or nothing, through the
  /// water. This world system runs after the physics, takes every ray the
  /// physics has just cast, and where the ray meets the water surface before
  /// the collision it hit (or when it hit nothing), puts the surface's hit
  /// in its place. The surface is the one drawn and floated on:
  /// `water_level` plus `waves::SurfaceHeight` of the world's wave field, or
  /// flat water at `water_level` with no wave system.
  ///
  /// Parameters:
  ///   <water_level>      World z of the still water [m]. Default 0.
  ///   <max_wave_height>  The highest a crest rises above, and the lowest a
  ///                      trough falls below, the still water [m]: only that
  ///                      band of each ray is searched. Default 5.
  ///
  /// The sensors are unchanged: same topic, same message, same noise.
  class WaveRaycast
      : public System,
        public ISystemConfigure,
        public ISystemConfigurePriority,
        public ISystemPreUpdate,
        public ISystemUpdate
  {
    public: WaveRaycast();

    public: ~WaveRaycast() override;

    public: void Configure(const Entity &_entity,
                           const std::shared_ptr<const sdf::Element> &_sdf,
                           EntityComponentManager &_ecm,
                           EventManager &_eventMgr) override;

    public: System::PriorityType ConfigurePriority() override;

    public: void PreUpdate(const UpdateInfo &_info,
                           EntityComponentManager &_ecm) override;

    public: void Update(const UpdateInfo &_info,
                        EntityComponentManager &_ecm) override;

    private: std::unique_ptr<WaveRaycastPrivate> dataPtr;
  };
}

#endif
