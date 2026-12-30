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
#ifndef GZ_SIM_MARITIME_WAKE_SYSTEM_HH_
#define GZ_SIM_MARITIME_WAKE_SYSTEM_HH_

#include <memory>

#include <gz/sim/System.hh>

namespace gz::sim::maritime
{
class WakePrivate;

/// \brief Makes a vehicle leave a wake: puts its hulls on its model as a
/// WakeSource component, for whatever draws the wakes (the water visual of
/// gz_waves_rendering) or feels them.
///
/// A model plugin. Each `<hull>` is an ellipse at the waterline, up to
/// four (a catamaran has two):
///
///   - `<pose>` (pose, 0): the ellipse's centre at the waterline in the
///     model's frame, its length along x. Only x, y, z and the yaw count.
///   - `<length>`, `<beam>` (m, required): its axes.
///   - `<draft>` (m, required): how deep the hull sits.
///
/// A hull with a size that is not positive is reported and left out; with
/// no hull left the vehicle leaves no wake.
///
/// \verbatim
/// <plugin filename="gz-maritime-wake-system"
///         name="gz::sim::maritime::Wake">
///   <hull>
///     <length>1.2</length><beam>0.55</beam><draft>0.08</draft>
///   </hull>
/// </plugin>
/// \endverbatim
class Wake
  : public System,
    public ISystemConfigure
{
  public: Wake();
  public: ~Wake() override;

  public: void Configure(const Entity &_entity,
                         const std::shared_ptr<const sdf::Element> &_sdf,
                         EntityComponentManager &_ecm,
                         EventManager &_eventMgr) override;

  private: std::unique_ptr<WakePrivate> dataPtr;
};
}  // namespace gz::sim::maritime

#endif  // GZ_SIM_MARITIME_WAKE_SYSTEM_HH_
