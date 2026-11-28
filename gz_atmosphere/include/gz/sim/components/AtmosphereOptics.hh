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
#ifndef GZ_SIM_COMPONENTS_ATMOSPHEREOPTICS_HH_
#define GZ_SIM_COMPONENTS_ATMOSPHEREOPTICS_HH_

#include <gz/sim/components/Component.hh>
#include <gz/sim/components/Factory.hh>
#include <gz/sim/config.hh>

#include "gz/sim/atmosphere/Atmosphere.hh"

namespace gz::sim
{
inline namespace GZ_SIM_VERSION_NAMESPACE {
namespace components
{
  /// \brief The optics of the world's air, on the world entity: its fog
  /// and its rain. Written by the atmosphere system; read by whatever
  /// draws the air or is rained on.
  using AtmosphereOptics =
      Component<atmosphere::AtmosphereData, class AtmosphereOpticsTag>;

  GZ_SIM_REGISTER_COMPONENT("gz_maritime_components.AtmosphereOptics",
                            AtmosphereOptics)
}
}
}  // namespace gz::sim

#endif  // GZ_SIM_COMPONENTS_ATMOSPHEREOPTICS_HH_
