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
#ifndef GZ_SIM_MARITIME_LENSDROPS_HH_
#define GZ_SIM_MARITIME_LENSDROPS_HH_

#include <memory>

#include <gz/sim/System.hh>

namespace gz::sim::maritime
{
// Forward declaration
class LensDropsPrivate;

/// \brief Water drops on a camera's lens. Put it inside a
/// `<sensor type="camera">`:
///
/// ```xml
/// <plugin filename="gz-maritime-lens-drops-system"
///         name="gz::sim::maritime::LensDrops">
///   <rain_rate>10</rain_rate>
///   <focus>0.5</focus>
/// </plugin>
/// ```
///
/// This comment is the reference for the parameters: the docs and the
/// package README link here.
///
/// Parameters, all optional. A value out of range is clamped, and one that is
/// not finite takes its default:
///
/// * `<rain_rate>`: rain, mm/h, 0 to 1000, default 0: 2 is light rain, 10
///   moderate, 50 a downpour.
/// * `<exposure>`: how open the lens is to the rain, from 0 behind a deep hood
///   to 1, the default.
/// * `<focus>`: 0 for drops on the lens itself, out of focus, to 1 for drops on
///   a window some way ahead, sharp; default 0.5.
/// * `<dry_time>`: seconds a drop lasts, 0.1 to 3600, default 20; a trail lasts
///   half that.
/// * `<contact_angle>`: how water sits on the lens, rad, 0.17 to pi/2, default
///   0.96 (55 degrees), plain glass; higher on a hydrophobic coating, which
///   beads water. A height map cannot hold a drop past 90 degrees, so a larger
///   value is clamped to pi/2, with a warning.
/// * `<slide_radius>`: radius, in image heights, of a drop that gravity alone
///   along the lens just moves, 0.005 to 0.2, default 0.03; smaller on a
///   hydrophobic coating, which sheds water sooner.
/// * `<map_scale>`: size of the drop map over the image's size, 0.125 to 1,
///   default 0.5.
/// * `<wind>`: take the world's wind (gz_wind) for the rain's drift and the
///   push on the drops, default true.
/// * `<mask>`: publish the drop mask, default false.
/// * `<enabled>`: draw the drops, default true; false keeps the drops but
///   leaves the image clear.
/// * `<seed>`: the same seed gives the same drops on every run, default 1; 0
///   draws one and logs it. Two cameras with one seed differ: the seed is mixed
///   with the camera's name.
///
/// The drops are stepped on simulation time, at a fixed rate, with gravity
/// from the world, the sensor's motion and the world's wind (gz_wind). Right
/// before the sensor's camera draws a frame, a render pass on it (ogre2,
/// OpenGL) asks for them: they are drawn into a drop map, the height of
/// water per texel, only when they changed, and the pass refracts the image
/// through it. The pass is off while the lens is dry or `<enabled>` is
/// false. Only the sensor's images show the drops.
///
/// Topics, with `<sensor>` the sensor's scoped name, as
/// `/world/<w>/model/<m>/link/<l>/sensor/<s>`:
///
/// * `<sensor>/lens_drops/set`, `gz.msgs.Param`: `enabled`, `rain_rate`,
///   `exposure`, `focus`, `dry_time`, `contact_angle`, `slide_radius`,
///   `clear` (non-zero wipes the lens, trails included), and `add_x`, `add_y`,
///   `add_radius` together to put one still drop on the lens (x and y from
///   the image's top left, in [0, 1] of its width and height, radius in
///   (0, 0.12] image heights). Each is a number: a double, an integer or a
///   boolean. An unknown key, or a value that is not a finite number, is
///   skipped with a warning; the rest applies. A drop out of range, or on a
///   full lens, is refused; the 1st, 10th, 100th... refusal warns, with the
///   count so far.
/// * `<sensor>/lens_drops/state`, `gz.msgs.Param`, every 0.2 s of
///   simulation time: `enabled`, `rain_rate`, `exposure`, `focus`, `dry_time`,
///   `contact_angle` and `slide_radius`; `count` (drops on the lens) and
///   `sliding` (how many of them slide); `covered` (share of the map with
///   water); `flux` (the rain into the lens: 1 is a lens facing up in still
///   air); `gravity_x` and `gravity_y` (gravity along the lens, in g, to the
///   image's right and down it); `draws` (maps drawn so far); `attached`
///   (true once the render pass is on the camera, even if its shader then
///   fails, which the log says); `drawing` (whether the pass was on for the
///   last frame: off with a dry lens or the drops disabled); and
///   `plugin_cameras` (how many cameras of gz_sensors_rosidl_buffer have the
///   pass too).
/// * `<sensor>/lens_drops/mask`, `gz.msgs.Image`, `L_INT8` at the map's
///   size, 255 where a drop is and 0 elsewhere, with `<mask>true</mask>`
///   only: once per frame the camera draws the drops, stamped as that frame,
///   while subscribed; none with a dry lens or the drops disabled.
///
/// A world reset wipes the lens and starts the seed again.
class LensDrops
    : public System,
      public ISystemConfigure,
      public ISystemPostUpdate,
      public ISystemReset
{
  /// \brief Constructor.
  public: LensDrops();

  /// \brief Destructor.
  public: ~LensDrops() override;

  // Documentation inherited
  public: void Configure(const Entity &_entity,
                         const std::shared_ptr<const sdf::Element> &_sdf,
                         EntityComponentManager &_ecm,
                         EventManager &_eventMgr) override;

  // Documentation inherited
  public: void PostUpdate(const UpdateInfo &_info,
                          const EntityComponentManager &_ecm) override;

  // Documentation inherited
  public: void Reset(const UpdateInfo &_info,
                     EntityComponentManager &_ecm) override;

  /// \brief Private data.
  private: std::unique_ptr<LensDropsPrivate> dataPtr;
};
}  // namespace gz::sim::maritime

#endif  // GZ_SIM_MARITIME_LENSDROPS_HH_
