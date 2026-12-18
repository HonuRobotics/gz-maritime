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
#ifndef GZ_SIM_WATER_OPTICS_SUNLIGHT_HH_
#define GZ_SIM_WATER_OPTICS_SUNLIGHT_HH_

#include <array>

#include <gz/math/Vector3.hh>

namespace gz::sim::water_optics
{
/// \brief The sunlight under the water.
struct Sunlight
{
  /// \brief Where it comes from, world frame: a unit vector, z up and
  /// positive. Straight up when there is none.
  math::Vector3d from{0.0, 0.0, 1.0};

  /// \brief How much of the sun gets into the water, 0 to 1: none with the
  /// sun at the horizon or below it, all from about 6 degrees above it.
  double strength{0.0};
};

/// \brief The sunlight under still water, from where the sun is in the air:
/// bent at the surface by Snell's law, so never more than asin(1 / index)
/// from the vertical (48.6 degrees in water).
/// \param[in] _toSun Towards the sun, world frame, of any length.
/// \param[in] _index The water's refractive index, 1 or more.
/// \return The sunlight; of strength 0 for a sun that is not above the
/// horizon, or a direction that is not a direction.
Sunlight SunlightInWater(const math::Vector3d &_toSun,
                         double _index = 1.333);

/// \brief The phases of the four waves of the pattern the waves' focusing
/// draws, the caustics and the light shafts alike, at a time: each wave's
/// rate (0.8, 1.0, 0.9 and 1.1 rad/s) times the time, wrapped to [0, 2 pi)
/// in double before it becomes a float, so a shader's float keeps its
/// precision however long the world runs.
/// \param[in] _time The time, s.
/// \return The four phases, rad.
std::array<float, 4> CausticPhases(double _time);

/// \brief How much of the caustics and of the light shafts a sea shows:
/// they need waves, so none on flat water and all from a 0.5 m sea.
/// \param[in] _waveHeight The waves' significant height, m.
/// \return 0 to 1.
double WaveFocus(double _waveHeight);

/// \brief The light shafts as the renderer draws them (the
/// gz_underwater_rendering plugin) in this process's scene.
struct DrawnShafts
{
  /// \brief Where the sunlight comes from under the water, as Sunlight's.
  math::Vector3d from{0.0, 0.0, 1.0};

  /// \brief Their strength, 0 to 1: what the water asks for, by the waves
  /// and by the sun. 0 for none.
  float strength{0.0f};

  /// \brief The steps of their march along a view ray.
  float steps{0.0f};
};

/// \brief Say what light shafts the renderer draws from now on, for
/// whatever else draws the water in the same scene (the water surface seen
/// from below, gz_waves_rendering) to draw the same ones. One per process,
/// as the scene is. Any thread.
/// \param[in] _shafts The shafts; a default one for none.
void SetDrawnShafts(const DrawnShafts &_shafts);

/// \brief The light shafts the renderer draws. Any thread.
/// \return What was last set; none if nothing was.
DrawnShafts GetDrawnShafts();
}  // namespace gz::sim::water_optics

#endif  // GZ_SIM_WATER_OPTICS_SUNLIGHT_HH_
