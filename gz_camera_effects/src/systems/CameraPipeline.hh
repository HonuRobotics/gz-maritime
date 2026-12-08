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
  /// Parameters, all optional:
  ///
  /// * `<white_balance>`: gains on red, green and blue, each 0 to 8,
  ///   default `1 1 1`.
  /// * `<exposure>`: stops, -6 to 6, default 0.
  /// * `<vignette>`: how much darker the corners are, 0 to 1, default 0.
  /// * `<noise>`: sensor noise, 0 to 1, default 0.
  /// * `<readout_time>`: the rolling shutter's time from the first row to
  ///   the last, s, 0 to 0.1, default 0 (a global shutter). The skew
  ///   comes from how fast the sensor's link turns.
  /// * `<compression>`: 0 to 1, default 0.
  /// * `<seed>`: of the noise; default 1.
  /// * `<enabled>`: default true.
  ///
  /// Topics, on the sensor's scoped name:
  ///
  /// * `<sensor>/pipeline/set` (gz.msgs.Param): `exposure`, `vignette`,
  ///   `noise`, `readout_time`, `compression`, `enabled`, and
  ///   `white_balance_r`, `_g`, `_b`, each a number; and `yaw_rate`,
  ///   `pitch_rate`, `roll_rate`, rad/s, added to the link's own rates:
  ///   for a camera on a mount the simulation does not move.
  /// * `<sensor>/pipeline/state` (gz.msgs.Param), every 0.2 s of
  ///   simulation time: the parameters, the camera's `yaw_rate`,
  ///   `pitch_rate` and `roll_rate` as used, `attached` and `drawing`.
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
