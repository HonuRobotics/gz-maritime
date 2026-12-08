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
#ifndef GZ_SIM_COMPONENTS_WAKESOURCE_HH_
#define GZ_SIM_COMPONENTS_WAKESOURCE_HH_

#include <gz/sim/components/Component.hh>
#include <gz/sim/components/Factory.hh>
#include <gz/sim/config.hh>

#include "gz/sim/wake/Wake.hh"

namespace gz::sim
{
inline namespace GZ_SIM_VERSION_NAMESPACE {
namespace components
{
  /// \brief The hulls of a vehicle that leaves a wake, on its model. Put
  /// there by the Wake system; read by whatever draws or feels the wakes.
  /// Serialized, so a GUI gets it in the scene state.
  using WakeSource = Component<wake::WakeSourceData, class WakeSourceTag>;

  GZ_SIM_REGISTER_COMPONENT("gz_maritime_components.WakeSource", WakeSource)
}
}
}  // namespace gz::sim

#endif  // GZ_SIM_COMPONENTS_WAKESOURCE_HH_
