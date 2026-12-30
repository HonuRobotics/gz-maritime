/*
 * Copyright (C) 2021 Open Source Robotics Foundation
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
#ifndef GZ_SIM_MARITIME_THRUSTER_HH_
#define GZ_SIM_MARITIME_THRUSTER_HH_

#include <gz/sim/System.hh>

#include <memory>

namespace gz
{
namespace sim
{
// Inline bracket to help doxygen filtering.
inline namespace GZ_SIM_VERSION_NAMESPACE {
// Leaf namespace renamed from `systems` so this plugin's registered alias
// does not collide with gz-sim's own Thruster when both libraries are on
// GZ_SIM_SYSTEM_PLUGIN_PATH. Still nested inside gz::sim, so every gz-sim
// type the body uses unqualified still resolves. The class is unmodified.
namespace maritime
{
  // Forward declaration
  class ThrusterPrivateData;

  /// \brief This plugin simulates a maritime thruster for
  /// boats and underwater vehicles. It uses the equations described in Fossen's
  /// "Guidance and Control of Ocean Vehicles" in page 246. This plugin has
  /// three modes of operation. In the default mode it takes in a
  /// force in Newtons and applies it to the thruster. It also calculates the
  /// theoretical angular velocity of the blades and spins them accordingly.
  /// Alternatively, one may send angular velocity commands to calculate the
  /// force to be applied using the said equation, or a normalized command in
  /// [-1, 1] which is scaled onto the thrust limits. In the default mode the
  /// plugin will publish angular velocity in radians per second on
  /// `/model/{ns}/joint/{joint_name}/ang_vel` as a gz.msgs.double. If
  /// `<use_angvel_cmd>` is set to true it publishes force in Newtons instead to
  /// `/model/{ns}/joint/{joint_name}/force`. Normalized mode publishes angular
  /// velocity, as the default mode does. Commands are gz.msgs.Double, and the
  /// last one holds until the next. A command of NaN is 0. The thruster stops
  /// pushing while a battery on its model is empty.
  ///
  /// ## System Parameters
  ///
  /// This comment is the reference for the parameters: the docs link
  /// here.
  ///
  /// - `<namespace>`: The namespace in which the robot exists. The plugin will
  ///   listen on the topic `/model/{namespace}/joint/{joint_name}/cmd_thrust`,
  ///   `/model/{namespace}/joint/{joint_name}/cmd_vel` or
  ///   `/model/{namespace}/joint/{joint_name}/cmd_normalized` depending on the
  ///   mode of operation. If {topic} is set then the plugin will listen on
  ///   {namespace}/{topic}, whatever the mode, and publish its feedback on
  ///   {namespace}/{topic}/ang_vel, or {namespace}/{topic}/force with
  ///   `<use_angvel_cmd>`.
  ///   [Optional, defaults to the model's name]
  /// - `<topic>`: The topic for receiving thrust commands. [Optional]
  /// - `<joint_name>`: This is the joint in the model which corresponds to the
  ///   propeller. Without it, or if the model has no such joint, the plugin
  ///   is not initialized, with an error. [Required]
  /// - `<use_angvel_cmd>`: If set to true will make the thruster
  ///   plugin accept commands in angular velocity in radians per second
  ///   instead of newtons. [Optional, Boolean, defaults to false]
  /// - `<use_normalized_cmd>`: If set to true the thruster accepts a
  ///   normalized command in [-1, 1] instead of a force, and scales it onto
  ///   the thrust limits: +1 gives `<max_thrust_cmd>`, -1 gives
  ///   `<min_thrust_cmd>`, 0 is stop. The two directions are scaled
  ///   independently, so +1 and -1 are full command rather than equal force -
  ///   a real thruster makes appreciably less astern than ahead.
  ///   A command outside [-1, 1] is clamped to it. Thrust limits that do not
  ///   straddle zero are warned about.
  ///   The topic is `/model/{ns}/joint/{joint_name}/cmd_normalized`, and
  ///   feedback is angular velocity as in the default mode.
  ///   This is how thrusters are actually driven: an autopilot scales every
  ///   output to a normalized range and an ESC maps it onto its own band.
  ///   Thrust in newtons is not something a driver can honor, since it
  ///   depends on battery voltage and propeller state. Takes precedence over
  ///   `<use_angvel_cmd>` if both are set.
  ///   [Optional, Boolean, defaults to false]
  /// - `<fluid_density>`: The fluid density of the liquid in which the thruster
  ///   is operating in. [Optional, kg/m^3, defaults to 1000 kg/m^3]
  /// - `<propeller_diameter>`: The diameter of the propeller in meters.
  ///   [Optional, m, defaults to 0.02m]
  /// - `<thrust_coefficient>`: This is the coefficient which relates the
  ///   angular velocity to thrust. A positive coefficient corresponds to a
  ///   clockwise propeller, which is a propeller that spins clockwise under
  ///   positive thrust when viewed along the parent link from stern (-x) to
  ///   bow (+x). If it is set, `<alpha_1>` and `<alpha_2>` are ignored.
  ///   [Optional, no units, defaults to 1.0]
  ///   ```
  ///   omega = sqrt(thrust /
  ///       (fluid_density * thrust_coefficient * propeller_diameter ^ 4))
  ///   ```
  ///   where omega is the propeller's angular velocity in rad/s.
  /// - `<velocity_control>`: If true, use joint velocity commands to rotate the
  ///   propeller. If false, use a PID controller to apply wrenches directly to
  ///   the propeller link instead. [Optional, defaults to false].
  /// - `<p_gain>`: Proportional gain for joint PID controller. [Optional,
  ///               no units, defaults to 0.1]
  /// - `<i_gain>`: Integral gain for joint PID controller. [Optional,
  ///               no units, defaults to 0.0]
  /// - `<d_gain>`: Derivative gain for joint PID controller. [Optional,
  ///               no units, defaults to 0.0]
  /// - `<max_thrust_cmd>`: Maximum input thrust or angular velocity command.
  ///                       A command beyond a limit is clamped to it. If the
  ///                       maximum is below the minimum, both defaults are
  ///                       used, with an error.
  ///                       [Optional, defaults to 1000N or 1000rad/s]
  /// - `<min_thrust_cmd>`: Minimum input thrust or angular velocity command.
  ///                       [Optional, defaults to -1000N or -1000rad/s]
  /// - `<deadband>`: Deadband of the thruster. Absolute value below which the
  ///                 thruster won't spin nor generate thrust. It can be
  ///                 turned on and off at runtime, but its value not changed,
  ///                 with a gz.msgs.Boolean on a topic. The topic is either
  ///                 `/model/{ns}/joint/{jointName}/enable_deadband` or
  ///                 `{ns}/{topic}/enable_deadband` depending on other params
  ///                 [Optional, N in every mode, defaults to no deadband]
  /// - `<wake_fraction>`: Relative speed reduction between the water
  ///                      at the propeller (Va) vs behind the vessel.
  ///                      [Optional, defaults to 0.2]
  ///
  ///   See Thor I Fossen's  "Guidance and Control of ocean vehicles" p. 95:
  ///   ```
  ///   Va = (1 - wake_fraction) * advance_speed
  ///   ```
  ///
  /// - `<alpha_1>`: Constant given by the open water propeller diagram. Used
  ///                in the calculation of the thrust coefficient (Kt).
  ///                [Optional, defaults to 1]
  /// - `<alpha_2>`: Constant given by the open water propeller diagram. Used
  ///                in the calculation of the thrust coefficient (Kt).
  ///                [Optional, defaults to 0]
  ///
  ///   See Thor I Fossen's  "Guidance and Control of ocean vehicles" p. 95:
  ///   ```
  ///   Kt = alpha_1 + alpha_2 *
  ///       (Va / (propeller_revolution * propeller_diameter))
  ///   ```
  ///   where propeller_revolution is the propeller's angular velocity in
  ///   rad/s.
  ///
  /// - `<power_load>`: Power the thruster draws from the battery named in
  ///                   `<battery_name>`, which must be set too.
  ///                   [Optional, W, defaults to no load]
  /// - `<battery_name>`: Name of that battery, unique in the world.
  ///                     [Optional, required with `<power_load>`]
  ///
  /// ## Example
  ///
  /// An example configuration is installed with Gazebo. The example
  /// uses the LiftDrag plugin to apply steering controls. It also uses the
  /// thruster plugin to propell the craft and the buoyancy plugin for buoyant
  /// force. To run the example:
  /// ```
  /// gz sim auv_controls.sdf
  /// ```
  /// To control the rudder of the craft run the following:
  /** \code{.sh}
      gz topic -t /model/tethys/joint/vertical_fins_joint/0/cmd_pos \
         -m gz.msgs.Double -p 'data: -0.17'
      \endcode
  */
  /// To apply a thrust you may run the following command:
  /** \code{.sh}
      gz topic -t /model/tethys/joint/propeller_joint/cmd_thrust \
         -m gz.msgs.Double -p 'data: -31'
      \endcode
  */
  /// The vehicle should move in a circle.
  class Thruster:
    public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate,
    public gz::sim::ISystemPostUpdate
  {
    /// \brief Constructor
    public: Thruster();

    /// Documentation inherited
    public: void Configure(
        const gz::sim::Entity &_entity,
        const std::shared_ptr<const sdf::Element> &_sdf,
        gz::sim::EntityComponentManager &_ecm,
        gz::sim::EventManager &/*_eventMgr*/) override;

    /// Documentation inherited
    public: void PreUpdate(
        const gz::sim::UpdateInfo &_info,
        gz::sim::EntityComponentManager &_ecm) override;

    /// Documentation inherited
    public: void PostUpdate(const UpdateInfo &_info,
        const EntityComponentManager &_ecm) override;

    /// \brief Private data pointer
    private: std::unique_ptr<ThrusterPrivateData> dataPtr;
  };
}
}
}
}

#endif
