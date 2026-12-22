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
#ifndef GZ_SIM_WATER_OPTICS_SUNINSCENE_HH_
#define GZ_SIM_WATER_OPTICS_SUNINSCENE_HH_

#include <memory>

#include <gz/math/Vector3.hh>

namespace gz::sim::water_optics
{
/// \brief Where the sun is in a render scene, by the rule everything that
/// draws it here follows (the underwater rendering's light shafts, the
/// water surface's glint): the scene's first directional light that is
/// on, Gazebo turning a light off by its intensity. Header only, so that
/// this package needs no gz-rendering: call it with gz-rendering's types,
/// `TowardsSun<rendering::DirectionalLight>(scene)`.
/// \param[in] _scene The scene (a rendering::ScenePtr); may be null.
/// \return Towards the sun, world frame, not normalized; zero without such
/// a light.
template <typename DirectionalLight, typename ScenePtr>
math::Vector3d TowardsSun(const ScenePtr &_scene)
{
  for (unsigned int i = 0; _scene && i < _scene->LightCount(); ++i)
  {
    const auto light =
        std::dynamic_pointer_cast<DirectionalLight>(_scene->LightByIndex(i));
    if (!light || !(light->Intensity() > 0.0))
      continue;
    return -(light->WorldRotation() * light->Direction());
  }
  return math::Vector3d::Zero;
}
}  // namespace gz::sim::water_optics

#endif  // GZ_SIM_WATER_OPTICS_SUNINSCENE_HH_
