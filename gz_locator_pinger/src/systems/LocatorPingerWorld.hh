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
#ifndef GZ_MARITIME_LOCATORPINGERWORLD_HH_
#define GZ_MARITIME_LOCATORPINGERWORLD_HH_

#include <memory>

#include <gz/sim/System.hh>

namespace gz::sim::maritime
{
  class LocatorPingerWorldPrivate;

  /// \brief The world's locator pingers, as behaviour: pingers ping,
  /// receivers hear them. The propagation model is a straight ray in an
  /// infinite, anechoic field, with a delay, spherical spreading and a few
  /// rules.
  ///
  /// A world system. It finds the pingers (the LocatorPinger component the
  /// `gz-maritime-locator-pinger-system` model plugin writes on a link) and
  /// the receivers (`<sensor type="custom" gz:type="acoustic_receiver">` on
  /// any link) on every model, spawned later under any name included; the
  /// world names nobody.
  ///
  /// Each active pinger pings at its offset and then every period, on
  /// simulation time, from where it is at that moment. The ping spreads at
  /// the speed of sound and reaches each receiver after the distance over
  /// that speed, at the receiver's position then. A receiver hears it when:
  ///
  /// * both ends are below the water level, a flat plane and not the waves,
  /// * the receiver is within the pinger's max range,
  /// * the frequency is inside the receiver's band,
  /// * it comes from inside the receiver's field of view,
  /// * and it is not lost to the receiver's dropout near the max range.
  ///
  /// It then reports the direction the ping came from in its own frame,
  /// with its noise and outliers. When a ping in the receiver's band arrives
  /// while an earlier one still sounds, within the earlier one's pulse
  /// length, both are reported invalid. A reading waits one pulse length
  /// before it is published, for that check.
  ///
  /// The receiver's own elements, and the keys of its readings, are documented
  /// in AcousticReceiver.hh, and the pinger's in LocatorPinger.hh.
  ///
  /// It publishes every pinger's state, as ground truth, on
  /// `/world/<world>/locator_pinger/pingers`: a gz.msgs.Param with one child
  /// per pinger, keys `name`, `x`, `y`, `z` (world frame, m), `frequency`,
  /// `period`, `offset`, `max_range`, `pulse_length` and `active`.
  ///
  /// At the same rate it publishes the receivers on
  /// `/world/<world>/locator_pinger/receivers`, one child per receiver, keys
  /// `name` (scoped, from the world), `topic`, `frame_id`, `frequency`,
  /// `bandwidth`, `dropout_start`, `min_elevation` and `max_elevation`. The
  /// GUI's copy of a custom sensor loses its `gz:type`, so this is how a GUI
  /// knows which custom sensors are receivers and where they publish.
  ///
  /// Bridged to ros_gz_interfaces/msg/ParamVec, the keys of both lists arrive
  /// as `child_<i>/<key>`. While the world is paused both still go out, at the
  /// same rate on wall time.
  ///
  /// This comment is the reference for the parameters: the docs and the
  /// package README link here.
  ///
  /// World plugin parameters:
  ///
  /// * `<speed_of_sound>`: m/s, default 1500; 0, or a negative value,
  ///   delivers every ping at once.
  /// * `<water_level>`: world z of the water, default 0.
  /// * `<underwater_only>`: whether both ends must be below the water,
  ///   default true.
  /// * `<seed>`: seed of the dropouts and outliers, mixed with each
  ///   receiver's scoped name; 0 (default) draws a new one each run. The noise
  ///   blocks draw from gz-math's generator, which this seed does not touch;
  ///   `gz sim --seed` sets that one.
  /// * `<publish_rate>`: Hz of simulation time for the ground truth and the
  ///   list of receivers, default 1, which a value not above zero leaves.
  class LocatorPingerWorld
    : public System,
      public ISystemConfigure,
      public ISystemPostUpdate,
      public ISystemReset
  {
    /// \brief Constructor.
    public: LocatorPingerWorld();

    /// \brief Destructor.
    public: ~LocatorPingerWorld() override;

    // Documentation inherited.
    public: void Configure(const Entity &_entity,
                           const std::shared_ptr<const sdf::Element> &_sdf,
                           EntityComponentManager &_ecm,
                           EventManager &_eventMgr) override;

    // Documentation inherited.
    public: void PostUpdate(const UpdateInfo &_info,
                            const EntityComponentManager &_ecm) override;

    // Documentation inherited.
    public: void Reset(const UpdateInfo &_info,
                       EntityComponentManager &_ecm) override;

    /// \brief Private data pointer.
    private: std::unique_ptr<LocatorPingerWorldPrivate> dataPtr;
  };
}

#endif
