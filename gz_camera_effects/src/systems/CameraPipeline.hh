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
#ifndef GZ_SIM_MARITIME_SYSTEMS_CAMERAPIPELINE_HH_
#define GZ_SIM_MARITIME_SYSTEMS_CAMERAPIPELINE_HH_

#include <memory>

#include <gz/sim/System.hh>

namespace gz::sim::maritime
{
  class CameraPipelinePrivate;

  /// \brief What a camera's sensor and electronics do to the image: a
  /// rolling shutter, vignetting, exposure and white balance, sensor noise
  /// and compression, as a full screen pass on the camera, after its
  /// other passes.
  ///
  /// A plugin inside a `<sensor type="camera">`. With every parameter at
  /// its default the image comes out as it went in, and the pass is off.
  ///
  /// This comment is the reference for the parameters: the docs and the
  /// package README link here.
  ///
  /// Parameters, all optional. A value out of range is clamped, and one that
  /// is not finite takes its default:
  ///
  /// * `<readout_time>`: a rolling shutter: the time from reading the first
  ///   row to the last, s, 0 to 0.1, default 0 (a global shutter); 0.01 to
  ///   0.03 for most small cameras. The skew comes from how fast the sensor's
  ///   link turns.
  /// * `<vignette>`: how much darker the corners are than the middle, 0 to 1,
  ///   default 0.
  /// * `<exposure>`: stops, -6 to 6, default 0. Each stop doubles the light.
  /// * `<white_balance>`: gains on red, green and blue, each 0 to 8, default
  ///   `1 1 1`. A balance set for another light gives a cast.
  /// * `<noise>`: sensor noise, 0 to 1, default 0: grain that grows with the
  ///   square root of the light, as photon noise does, on a floor of read
  ///   noise; each channel its own, new every frame.
  /// * `<compression>`: how a video link short of bit rate looks, 0 to 1,
  ///   default 0: colour kept per block of 8 pixels, detail quantized inside
  ///   the block, and banding.
  /// * `<seed>`: of the noise, with the sensor's name; default 1. The same
  ///   camera, seed and frame times give the same noise, and two cameras
  ///   never draw the same grain, whatever their seeds.
  /// * `<enabled>`: whether to draw it, default true.
  ///
  /// Topics, on the sensor's scoped name, such as
  /// `/world/<w>/model/<m>/link/<l>/sensor/<s>`:
  ///
  /// * `<sensor>/pipeline/set` (gz.msgs.Param): `exposure`, `vignette`,
  ///   `noise`, `readout_time`, `compression`, `enabled`, and
  ///   `white_balance_r`, `white_balance_g`, `white_balance_b`; and
  ///   `yaw_rate`, `pitch_rate`, `roll_rate`, rad/s, within 50 either way,
  ///   added to the link's own rates: for a camera on a mount the simulation
  ///   does not move. Each is a number (a double, an integer or a boolean).
  ///   An unknown key, or a value that is not a finite number, is skipped
  ///   with a warning; the rest applies.
  /// * `<sensor>/pipeline/state` (gz.msgs.Param), every 0.2 s of
  ///   simulation time: the parameters but the seed, the white balance as
  ///   three keys as on the set topic; the camera's `yaw_rate`, `pitch_rate`
  ///   and `roll_rate` as used (the link's own only with a readout time);
  ///   `attached` (the pass is on the camera); `drawing` (it was on for the
  ///   last frame); and `plugin_cameras` (how many cameras of
  ///   gz_sensors_rosidl_buffer have the pass too).
  class CameraPipeline
    : public System,
      public ISystemConfigure,
      public ISystemPostUpdate
  {
    /// \brief Constructor.
    public: CameraPipeline();

    /// \brief Destructor.
    public: ~CameraPipeline() override;

    // Documentation inherited.
    public: void Configure(const Entity &_entity,
                           const std::shared_ptr<const sdf::Element> &_sdf,
                           EntityComponentManager &_ecm,
                           EventManager &_eventMgr) override;

    // Documentation inherited.
    public: void PostUpdate(const UpdateInfo &_info,
                            const EntityComponentManager &_ecm) override;

    /// \brief Private data.
    private: std::unique_ptr<CameraPipelinePrivate> dataPtr;
  };
}  // namespace gz::sim::maritime

#endif  // GZ_SIM_MARITIME_SYSTEMS_CAMERAPIPELINE_HH_
