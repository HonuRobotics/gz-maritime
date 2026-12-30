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
#ifndef GZ_MARITIME_SONAR_SYSTEMS_SONAR_HH_
#define GZ_MARITIME_SONAR_SYSTEMS_SONAR_HH_

#include <memory>

#include <gz/sim/System.hh>

namespace gz::sim::maritime
{
class SonarPrivate;

/// \brief The world's sonars: the world system that drives every
/// <sensor type="custom"> whose gz:type is imaging_sonar, sidescan_sonar or
/// profiling_sonar in the world, including those on models spawned while it
/// runs.
///
/// It owns the water and the scene's acoustic defaults:
///
///   <plugin filename="gz-maritime-sonar-system"
///           name="gz::sim::maritime::Sonar">
///     <temperature>29</temperature>       <!-- C -->
///     <salinity>30</salinity>             <!-- PSU -->
///     <sound_speed>1540</sound_speed>     <!-- m/s, the truth -->
///     <seed>0</seed>                      <!-- mixed with each sonar's name -->
///     <seabed>
///       <model>marina_bay</model>         <!-- one or more -->
///       <lambert>-27</lambert>
///     </seabed>
///     <default><lambert>-20</lambert></default>
///   </plugin>
///
/// This comment is the reference for the world's parameters, and the docs
/// link here. A sensor's are on LoadSonarConfig in SonarSdf.hh, and the
/// scale of the acoustic values is on AcousticProperties in Config.hh.
///
/// * <temperature>, <salinity>: the water's properties that set absorption
///   at each sonar's frequency (Francois and Garrison 1982). -2 to 40 C,
///   default 10; 0 to 45 PSU, default 35. Singapore harbor is around 29 to
///   30 C; fresh water is 0 PSU, open ocean 35, harbors and estuaries often
///   20 to 32. At 10 C and 35 PSU absorption is roughly 0.03 dB/m at 100 kHz,
///   0.1 at 450 kHz and 0.3 at 900 kHz, rising steeply above 1 MHz.
/// * <sound_speed>: one value for the whole water column, which sets range
///   from travel time. 1300 to 1700 m/s, default 1500: about 1400 in cold
///   fresh water, 1550 in warm salt water, 1540 in a warm tropical harbor.
///   It is not derived from the temperature and salinity, which set only
///   absorption.
/// * <seed>: where every sonar's random draws start, mixed with each
///   sensor's name and the ping number, so two sonars draw differently and a
///   run repeats. A whole number, default 0, a seed like any other.
///
///   A bad temperature, salinity, sound speed or seed is an error, and no
///   sonar in the world runs.
///
/// * <seabed>: the seabed models, one or more <model> names, with their
///   <lambert>, <specular> and <specular_width>.
/// * <default>: the same three values for any surface not otherwise set;
///   -20 dB Lambert if the world sets nothing.
///
/// Attributes on a <visual>, or on a <model> for all its visuals:
///
/// * gz:acoustic_lambert, dB: diffuse backscatter strength.
/// * gz:acoustic_specular, dB: strength of the glint; off unless set.
/// * gz:acoustic_specular_width, rad: angular width of the glint.
/// * gz:acoustic_transparent, true or false: no sonar sees the surface.
///
/// An acoustic value that does not parse, here or in <seabed> or <default>,
/// is logged as an error and ignored.
///
/// Services of each sonar, on its topic: <topic>/enable (gz.msgs.Boolean)
/// turns it off and on; <topic>/set_rate (gz.msgs.Double) changes its rate,
/// keeping to the rate grid, so ping numbers stay tied to simulation time. A
/// sonar pings only while something subscribes to its data, labels or water
/// column, unless it sets <always_ping>.
///
/// On the simulation thread it finds the sonars and resolves every
/// visual's acoustic properties (visual, then model, then the seabed entry,
/// then the default, then -20 dB Lambert) into a table of label ids, one per
/// model and property set. On the rendering thread, which gz-sim's Sensors
/// system owns and which must be in the world, it draws each sonar's depth
/// and segmentation cameras when a ping is due, with the labels set and the
/// water surface, gz:acoustic_transparent visuals and the sonar's own model
/// hidden, and hands the images to the sensor. It joins the rendering
/// events only once a world has a sonar, so a world without one pays
/// nothing.
class Sonar
    : public System,
      public ISystemConfigure,
      public ISystemPreUpdate,
      public ISystemPostUpdate,
      public ISystemReset
{
  /// \brief Constructor.
  public: Sonar();

  /// \brief Destructor.
  public: ~Sonar() override;

  // Documentation inherited
  public: void Configure(const Entity &_entity,
              const std::shared_ptr<const sdf::Element> &_sdf,
              EntityComponentManager &_ecm,
              EventManager &_eventMgr) override;

  // Documentation inherited
  public: void PreUpdate(const UpdateInfo &_info,
              EntityComponentManager &_ecm) override;

  // Documentation inherited
  public: void PostUpdate(const UpdateInfo &_info,
              const EntityComponentManager &_ecm) override;

  // Documentation inherited
  public: void Reset(const UpdateInfo &_info,
              EntityComponentManager &_ecm) override;

  /// \brief Private data.
  private: std::unique_ptr<SonarPrivate> dataPtr;
};
}  // namespace gz::sim::maritime

#endif  // GZ_MARITIME_SONAR_SYSTEMS_SONAR_HH_
