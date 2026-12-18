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
#ifndef GZ_SIM_CAMERA_EFFECTS_GLARE_HH_
#define GZ_SIM_CAMERA_EFFECTS_GLARE_HH_

#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>

namespace gz::sim::camera_effects
{
/// \brief How a camera's lens takes the sun and other bright things.
struct GlareParams
{
  /// \brief Veiling glare: the haze the sun throws over the image as it
  /// nears the lens's axis, 0 (none) to 1.
  double veil{0.35};

  /// \brief Bloom: how much the brightest parts of the image bleed into
  /// what is next to them, 0 to 1.
  double bloom{0.5};

  /// \brief Flare: the ghosts and the streak of the sun, reflected between
  /// the lens's elements, 0 to 1.
  double flare{0.4};

  /// \brief What counts as bright for the bloom: a pixel brighter than
  /// this, 0.1 to 1 of full white, bleeds.
  double threshold{0.8};
};

/// \brief Parameters made safe: a non-finite field takes its default, then
/// each is clamped to the range its member documents.
/// \param[in] _params The parameters.
/// \return The safe parameters.
GlareParams Sanitize(const GlareParams &_params);

/// \brief Where the sun is for a camera.
struct SunInImage
{
  /// \brief Across the image, 0 at its left edge to 1 at its right; it
  /// can be outside. 0.5 when the sun is not in front.
  double u{0.5};

  /// \brief Down the image, 0 at its top to 1 at its bottom.
  double v{0.5};

  /// \brief The cosine of the angle between the camera's axis and the
  /// sun: 1 looking straight at it, 0 or less with the sun beside or
  /// behind.
  double facing{0.0};

  /// \brief Whether the sun is inside the image.
  bool inFrame{false};
};

/// \brief Where the sun falls in a camera's image. A Gazebo camera looks
/// along its +x; its image's right is -y and its down is -z.
/// \param[in] _camera The camera's orientation in the world.
/// \param[in] _towardsSun From the camera towards the sun, world frame;
/// any length. Zero or not finite: no sun.
/// \param[in] _hfov The camera's horizontal field of view, rad, in
/// (0, pi).
/// \param[in] _aspect Image width over height, positive.
/// \return Where it is. With no sun, or a field of view or aspect that is
/// not one, facing is 0.
SunInImage ProjectSun(const math::Quaterniond &_camera,
                      const math::Vector3d &_towardsSun, double _hfov,
                      double _aspect);

/// \brief Whether a glare pass has anything to draw.
/// \param[in] _params The parameters, sanitized.
/// \param[in] _sun Where the sun is.
/// \param[in] _sunBrightness How bright the sun is, 0 for none.
/// \return True with bloom, which needs no sun, or with veil or flare and
/// a sun in front of the camera.
bool GlareDraws(const GlareParams &_params, const SunInImage &_sun,
                double _sunBrightness);
}  // namespace gz::sim::camera_effects

#endif  // GZ_SIM_CAMERA_EFFECTS_GLARE_HH_
