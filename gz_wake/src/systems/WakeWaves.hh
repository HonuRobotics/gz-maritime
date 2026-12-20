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
#ifndef GZ_SIM_MARITIME_WAKEWAVES_SYSTEM_HH_
#define GZ_SIM_MARITIME_WAKEWAVES_SYSTEM_HH_

#include <memory>

#include <gz/sim/System.hh>

namespace gz::sim::maritime
{
class WakeWavesPrivate;

/// \brief Steps the wakes of a world's vehicles on the server, for the
/// physics: a vehicle afloat on gz_waves_buoyancy feels the others' wakes
/// as it feels the waves. Its own it does not feel: its wave making is in
/// its drag already.
///
/// A world plugin. At every step of the wakes (1/30 s of simulation) it
/// takes the heights stepped to the last one and starts the next in a
/// thread of its own, so the physics reads wakes at most a step old and the
/// simulation does not wait for them at real time; the same run gives the
/// same wakes however fast it runs.
///
///   - `<cells>` (power of two, 256), `<cell>` (m, 0.3): each vehicle's
///     window, 77 m by default, wider and coarser than the one drawn, so a
///     wake reaches boats a good way off. Waves shorter than two cells,
///     0.6 m, the wake of a boat slower than 1 m/s, are not carried.
///   - `<vehicles>` (1 to 8, 4): how many vehicles' wakes are stepped, the
///     nearest the middle of the fleet.
///   - `<water_level>` (m, 0): a hull more than half a metre and its draft
///     above or below it makes no wake.
///
/// \verbatim
/// <plugin filename="gz-maritime-wake-system"
///         name="gz::sim::maritime::WakeWaves"/>
/// \endverbatim
class WakeWaves
  : public System,
    public ISystemConfigure,
    public ISystemPreUpdate,
    public ISystemReset
{
  public: WakeWaves();
  public: ~WakeWaves() override;

  public: void Configure(const Entity &_entity,
                         const std::shared_ptr<const sdf::Element> &_sdf,
                         EntityComponentManager &_ecm,
                         EventManager &_eventMgr) override;

  public: void PreUpdate(const UpdateInfo &_info,
                         EntityComponentManager &_ecm) override;

  public: void Reset(const UpdateInfo &_info,
                     EntityComponentManager &_ecm) override;

  private: std::unique_ptr<WakeWavesPrivate> dataPtr;
};
}  // namespace gz::sim::maritime

#endif  // GZ_SIM_MARITIME_WAKEWAVES_SYSTEM_HH_
