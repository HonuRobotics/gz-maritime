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
#ifndef GZ_SIM_MARITIME_SYSTEMS_WATEROPTICS_HH_
#define GZ_SIM_MARITIME_SYSTEMS_WATEROPTICS_HH_

#include <memory>

#include <gz/sim/System.hh>

namespace gz::sim::maritime
{
  class WaterOpticsPrivate;

  /// \brief The optics of the world's water: what it does to light.
  ///
  /// A world system that owns the water's optics as a recipe, the
  /// WaterOptics component on the world entity, so every camera in the
  /// world sees the same water and any system can read it through
  /// water_optics::WaterOpticsSampler.
  ///
  /// This comment is the reference for the parameters: the docs and the
  /// package README link here.
  ///
  /// World plugin parameters, all optional. Each but `<publish_rate>` is
  /// also a key of the `water_optics/set` topic. Any other element is
  /// ignored, with a warning:
  ///
  /// * `<jerlov>`: Jerlov water type, I, IA, IB, II, III (open ocean,
  ///   clearest first), 1C, 3C, 5C, 7C, 9C (coastal, clearest first), in any
  ///   case. Default 1C. What each type holds is in
  ///   water_optics::JerlovType, and the values, with their sources, in
  ///   src/Jerlov.cc.
  /// * `<visibility>`: horizontal visibility of a black target, m; without
  ///   it, what the type gives. It scales what the type's absorption,
  ///   scattering and diffuse attenuation have above pure water's (type I),
  ///   every channel by the same factor, so that 4.8 / c in the green comes
  ///   out at this distance (Zaneveld and Pegau 2003): clearer water turns
  ///   bluer. Below 0.1 m, beyond about 100 m (clearer than pure water), or
  ///   with type I, it is an error.
  /// * `<attenuation>`: beta^D, how fast an object's light fades with range,
  ///   1/m, as `r g b`. Replaces c = a + b.
  /// * `<backscatter>`: beta^B, how fast the veil builds up with range, 1/m,
  ///   as `r g b`. Replaces c = a + b.
  /// * `<veil>`: B-infinity, the veil just below the surface as a fraction of
  ///   the daylight there, as `r g b`. Replaces b / c.
  /// * `<diffuse_attenuation>`: K_d, how fast the daylight fades with depth,
  ///   1/m, as `r g b`. Replaces the type's K_d.
  /// * `<water_level>`: world z of the still water, m, default 0. Under a
  ///   wave field, depth is below the local wave surface.
  /// * `<daylight>`: how strong the daylight is against the renderer's sun, 0
  ///   or more, default 1; 0 at night, when only lamps light the water. It
  ///   scales the veil.
  /// * `<caustics>`: strength of the caustics the waves cast on what faces
  ///   up, 0 to 1, default 0 (off); scaled by the wave height (none on flat
  ///   water).
  /// * `<marine_snow>`: fraction of 25 cm cells near the camera holding a
  ///   speck, 0 to 1, default 0 (none). Lit by the lamps and faintly by the
  ///   daylight.
  /// * `<light_shafts>`: strength of the light shafts the waves cast
  ///   through the water, 0 to 1, default 0 (off); scaled by the wave height
  ///   like the caustics (none on flat water), and none without a sun above
  ///   the horizon.
  /// * `<publish_rate>`: ground truth rate, Hz of wall time (it keeps coming
  ///   while paused), default 1; 0 for on a change only. A change is always
  ///   published. Negative: 1, with a warning.
  ///
  /// The caustics, the marine snow and the light shafts need
  /// gz_underwater_rendering, which draws them.
  ///
  /// With all four per-channel values given, `<jerlov>` and `<visibility>`
  /// are ignored, with a warning. With `<attenuation>` alone, it wins over
  /// `<visibility>`, with a warning, and the visibility still scales the
  /// values not given.
  ///
  /// An unknown type, a visibility out of range, a negative per-channel value
  /// or daylight, or a number that is not one, is an error, and the world has
  /// clear water until a good message comes on the set topic. Caustics,
  /// marine snow or light shafts outside 0 to 1 are clamped to it, with a
  /// warning.
  ///
  /// Topics, on the world's name:
  ///
  /// * `/world/<world>/water_optics/set` (gz.msgs.Param): change it while
  ///   running. Keys as the tags; a type and the vectors as strings
  ///   ("3C", "0.4 0.1 0.08"), the numbers as numbers or strings. An empty
  ///   string removes a visibility or an explicit per-channel value, going
  ///   back to what the type gives. A message applies whole or not at all:
  ///   one unknown key or bad value and nothing changes, with a warning.
  /// * `/world/<world>/water_optics_info` (gz.msgs.Param): the resolved
  ///   optics, as ground truth, under the set topic's keys: `jerlov` (empty
  ///   if every per-channel value is given) and the four per-channel values
  ///   as strings, the rest as numbers, `visibility` being 4.8 / attenuation
  ///   in the green; and `generation`, which goes up on every change. Nothing
  ///   is published while a bad world file leaves the world in clear water.
  ///
  /// A reset brings back the water of the world file.
  class WaterOptics
    : public System,
      public ISystemConfigure,
      public ISystemPreUpdate,
      public ISystemPostUpdate,
      public ISystemReset
  {
    /// \brief Constructor.
    public: WaterOptics();

    /// \brief Destructor.
    public: ~WaterOptics() override;

    // Documentation inherited.
    public: void Configure(const Entity &_entity,
                           const std::shared_ptr<const sdf::Element> &_sdf,
                           EntityComponentManager &_ecm,
                           EventManager &_eventMgr) override;

    // Documentation inherited.
    public: void PreUpdate(const UpdateInfo &_info,
                           EntityComponentManager &_ecm) override;

    // Documentation inherited.
    public: void PostUpdate(const UpdateInfo &_info,
                            const EntityComponentManager &_ecm) override;

    // Documentation inherited.
    public: void Reset(const UpdateInfo &_info,
                       EntityComponentManager &_ecm) override;

    /// \brief Private data.
    private: std::unique_ptr<WaterOpticsPrivate> dataPtr;
  };
}  // namespace gz::sim::maritime

#endif  // GZ_SIM_MARITIME_SYSTEMS_WATEROPTICS_HH_
