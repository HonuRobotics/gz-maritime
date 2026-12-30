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
#ifndef GZ_MARITIME_LOCATORPINGER_HH_
#define GZ_MARITIME_LOCATORPINGER_HH_

#include <memory>

#include <gz/sim/System.hh>

namespace gz::sim::maritime
{
  class LocatorPingerPrivate;

  /// \brief An acoustic pinger: a model plugin that puts a pinger on one of
  /// the model's links, so it moves with whatever carries it, a buoy, a
  /// mooring or a vehicle.
  ///
  /// It writes the LocatorPinger component on that link; the
  /// world system, `gz-maritime-locator-pinger-world-system`, makes it ping and
  /// decides who hears it. Without that system in the world the pinger is
  /// silent.
  ///
  /// The pinger is a component on its link, so there is one per link: a buoy
  /// with two frequencies carries each on a link of its own.
  ///
  /// It changes while the world runs, on the topic
  /// `/world/<world>/locator_pinger/<name>/set`: a gz.msgs.Param whose keys are
  /// `frequency`, `period`, `offset`, `max_range`, `pulse_length` and `active`,
  /// as the parameters below (ROS reaches it through ros_gz_bridge as
  /// ros_gz_interfaces/msg/ParamVec). Each takes a double, an integer or a
  /// boolean; for `active` a number that is not zero is on. A key that is
  /// unknown or out of range is ignored, with a warning, and the others are
  /// applied. A reset puts back what the SDF set.
  ///
  /// This comment is the reference for the parameters: the docs and the
  /// package README link here.
  ///
  /// Model plugin parameters:
  ///
  /// * `<name>`: unique in the world, since it scopes the `set` topic, default
  ///   the model's name. A pinger that takes the name of another is refused,
  ///   with an error.
  /// * `<link_name>`: the link that carries it, default the canonical link.
  /// * `<pose>`: where it sits in that link's frame, default the origin.
  /// * `<frequency>`: Hz, default 30000.
  /// * `<period>`: s between pings, default 1.
  /// * `<offset>`: s into the period of the first ping, default 0. Pingers
  ///   that share a period and differ in offset ping in turn.
  /// * `<max_range>`: m, the farthest a receiver hears it; 0 (default) is no
  ///   limit.
  /// * `<pulse_length>`: s, how long a ping sounds at a receiver, default
  ///   0.004. A ping that reaches a receiver in its band while an earlier one
  ///   still sounds makes both readings invalid. 0 turns the overlap off.
  /// * `<active>`: whether it pings, default true.
  ///
  /// The frequency and the period must be above zero, the offset, the max range
  /// and the pulse length not negative. A value out of range is warned about
  /// and the default kept. Any other element is ignored, with a warning.
  class LocatorPinger
    : public System,
      public ISystemConfigure,
      public ISystemPreUpdate,
      public ISystemReset
  {
    /// \brief Constructor.
    public: LocatorPinger();

    /// \brief Destructor.
    public: ~LocatorPinger() override;

    // Documentation inherited.
    public: void Configure(const Entity &_entity,
                           const std::shared_ptr<const sdf::Element> &_sdf,
                           EntityComponentManager &_ecm,
                           EventManager &_eventMgr) override;

    // Documentation inherited.
    public: void PreUpdate(const UpdateInfo &_info,
                           EntityComponentManager &_ecm) override;

    // Documentation inherited.
    public: void Reset(const UpdateInfo &_info,
                       EntityComponentManager &_ecm) override;

    /// \brief Private data pointer.
    private: std::unique_ptr<LocatorPingerPrivate> dataPtr;
  };
}

#endif
