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
#ifndef GZ_SIM_COMPONENTS_UNDERWATERRENDERING_HH_
#define GZ_SIM_COMPONENTS_UNDERWATERRENDERING_HH_

#include <gz/sim/components/Component.hh>
#include <gz/sim/components/Factory.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/config.hh>

namespace gz::sim
{
inline namespace GZ_SIM_VERSION_NAMESPACE {
namespace components
{
  /// \brief On the world entity when the renderer itself draws the water
  /// (gz_underwater_rendering): every camera's colour image is then already
  /// seen through the water, and a per-sensor underwater camera must not
  /// apply it a second time. It holds the entity whose plugin draws it: once
  /// that entity is gone (its model removed), the mark no longer holds,
  /// even though no plugin was left to take it off.
  using UnderwaterRendering =
      Component<Entity, class UnderwaterRenderingTag>;

  GZ_SIM_REGISTER_COMPONENT("gz_maritime_components.UnderwaterRendering",
                            UnderwaterRendering)

  /// \brief On the world entity beside UnderwaterRendering: the radius, m,
  /// of the port every camera is drawn behind, 0 for none. A camera at the
  /// surface then sees a waterline: under water below it, air above. The
  /// water surface's own renderer reads it to leave the port open.
  using UnderwaterPort = Component<double, class UnderwaterPortTag>;

  GZ_SIM_REGISTER_COMPONENT("gz_maritime_components.UnderwaterPort",
                            UnderwaterPort)
}
}
}  // namespace gz::sim

#endif  // GZ_SIM_COMPONENTS_UNDERWATERRENDERING_HH_
