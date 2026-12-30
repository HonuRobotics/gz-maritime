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
#ifndef GZ_SIM_MARITIME_SYSTEMS_CAMERAGLARE_HH_
#define GZ_SIM_MARITIME_SYSTEMS_CAMERAGLARE_HH_

#include <memory>

#include <gz/sim/System.hh>

namespace gz::sim::maritime
{
  class CameraGlarePrivate;

  /// \brief What a camera's lens does with the sun and with bright things:
  /// veiling glare, bloom and flare, as a full screen pass on the camera,
  /// before its noise.
  ///
  /// A plugin inside a `<sensor type="camera">`. Each step it finds the
  /// sun, the world's first directional light that is on (or the one
  /// named), and where it falls in the camera's image; the pass draws
  /// from that. With no sun in front of the camera only the bloom is
  /// drawn, and with no bloom either the pass is off.
  ///
  /// This comment is the reference for the parameters: the docs and the
  /// package README link here.
  ///
  /// Parameters, all optional. A value out of range is clamped, and one that
  /// is not finite takes its default:
  ///
  /// * `<veil>`: veiling glare, the haze the sun throws over the whole image,
  ///   most around the sun, and more the nearer the sun is to the lens's
  ///   axis; 0 to 1, default 0.35.
  /// * `<bloom>`: how much the brightest parts of the image bleed into what
  ///   is next to them; 0 to 1, default 0.5. A wide bright area keeps its
  ///   level: its edge glows. It needs no sun.
  /// * `<flare>`: the sun's glow, the streak across it, and the ghosts on the
  ///   line through the middle of the image; 0 to 1, default 0.4.
  /// * `<threshold>`: what counts as bright for the bloom, of full white; 0.1
  ///   to 1, default 0.8.
  /// * `<sun>`: the name of the light that is the sun, a directional light.
  ///   Default: the world's first directional light that is on. A sun that is
  ///   off, or under the horizon, its light pointing up, gives no veil and no
  ///   flare.
  /// * `<enabled>`: whether to draw it, default true.
  ///
  /// Topics, on the sensor's scoped name, such as
  /// `/world/<w>/model/<m>/link/<l>/sensor/<s>`:
  ///
  /// * `<sensor>/glare/set` (gz.msgs.Param): `veil`, `bloom`, `flare`,
  ///   `threshold`, `enabled`, each a number (a double, an integer or a
  ///   boolean). An unknown key, or a value that is not a finite number, is
  ///   skipped with a warning; the rest applies.
  /// * `<sensor>/glare/state` (gz.msgs.Param), every 0.2 s of simulation
  ///   time: `veil`, `bloom`, `flare`, `threshold` and `enabled`; `sun_u` and
  ///   `sun_v` (where the sun is in the image, across and down, 0 to 1 when
  ///   inside); `sun_angle` (rad off the camera's axis; -1 with no sun);
  ///   `sun_in_frame`; `sun_brightness` (the light's intensity times its
  ///   brightest diffuse channel, at most 4; 0 with no sun); `attached` (the
  ///   pass is on the camera); `drawing` (it was on for the last frame); and
  ///   `plugin_cameras` (how many cameras of gz_sensors_rosidl_buffer have
  ///   the pass too).
  class CameraGlare
    : public System,
      public ISystemConfigure,
      public ISystemPostUpdate
  {
    /// \brief Constructor.
    public: CameraGlare();

    /// \brief Destructor.
    public: ~CameraGlare() override;

    // Documentation inherited.
    public: void Configure(const Entity &_entity,
                           const std::shared_ptr<const sdf::Element> &_sdf,
                           EntityComponentManager &_ecm,
                           EventManager &_eventMgr) override;

    // Documentation inherited.
    public: void PostUpdate(const UpdateInfo &_info,
                            const EntityComponentManager &_ecm) override;

    /// \brief Private data.
    private: std::unique_ptr<CameraGlarePrivate> dataPtr;
  };
}  // namespace gz::sim::maritime

#endif  // GZ_SIM_MARITIME_SYSTEMS_CAMERAGLARE_HH_
