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
#ifndef GZ_MARITIME_SONAR_SYSTEMS_SONARSDF_HH_
#define GZ_MARITIME_SONAR_SYSTEMS_SONARSDF_HH_

#include <cstdint>
#include <optional>
#include <string>

#include <sdf/Element.hh>

#include "gz/maritime/sonar/Config.hh"
#include "gz/maritime/sonar/Water.hh"

namespace gz::sim::maritime
{
/// \brief The custom sensor types the sonar system drives. What each type
/// of sonar is, and how this project uses the terms (imaging, profiling,
/// sidescan, multibeam and their synonyms), is in the design's Glossary:
/// docs/design/sonar.md, section "Sonars in scope", "Glossary".

inline constexpr const char *kImagingSonar = "imaging_sonar";
inline constexpr const char *kSidescanSonar = "sidescan_sonar";
inline constexpr const char *kProfilingSonar = "profiling_sonar";

/// \brief Whether a gz:type is one of the sonars.
/// \param[in] _type The gz:type.
/// \return True for a sonar's type.
bool IsSonarType(const std::string &_type);

/// \brief A sonar's configuration, read from its <gz:sonar> block.
///
/// This comment is the reference for the parameters of a sonar sensor: the
/// docs link here. When you add or change one, change it here.
///
///   <sensor name="sonar" type="custom" gz:type="imaging_sonar">
///     <update_rate>10</update_rate>
///     <topic>my_vehicle/sonar/image</topic>
///     <gz:sonar>
///       <range><min>0.2</min><max>30</max></range>
///       <noise_floor>-140</noise_floor>
///     </gz:sonar>
///   </sensor>
///
/// Every element of <gz:sonar> is optional. One that is absent takes its
/// type's default, that of an exemplar device (Config.cc): the Sonoptix ECHO
/// (imaging), the Cerulean Surveyor 240-16 (profiling) and one side of the
/// Cerulean Omniscan 450 SS (sidescan). "(c)" marks a default chosen here
/// because the device's documentation gives no value. What each parameter
/// does to the sonar's data, and its typical range, is on the field of the
/// same name in Config.hh (<beam_width> is beamWidth).
///
///   Element              Unit     Imaging  Profiling  Sidescan  Allowed
///   frequency            Hz       700000   240000     450000    1e3 to 1e7
///   horizontal_fov       rad      2.094    1.396      0.0087    1e-4 to 2 pi
///   vertical_fov         rad      0.349    0.070      0.873     1e-4 to pi
///   beams                -        256      160        1         1 to 2048
///   beam_width           rad      0.026    0.017      0.0087    1e-4 to pi
///   sidelobe_level       dB       -25 (c)  -13.3 (c)  -13.3 (c) -300 to < 0
///   range/min            m        0.2      2.5        1 (c)     0 to < max
///   range/max            m        30       50         50        0.1 to 1e4
///   samples              -        1024 (c) 400        600       1 to 20000
///   pulse_length         s        1e-5     1e-4 (c)   1e-4 (c)  1e-7 to 0.1
///   sound_speed          m/s      world's  world's    world's   1300 to 1700
///   gain                 dB       52 (c)   45 (c)     45 (c)    auto, +-300
///   gain_time_constant   s        0        0          1         0 to 3600
///   tvg                  -        s+a      none       s+a       see below
///   tvg_spreading        dB/dec.  30       30         30        0 to 100
///   noise_floor          dB       -140 (c) -150 (c)   -150 (c)  +-300
///   speckle              bool     true     true       true
///   labels               bool     false    false      false
///   always_ping          bool     false    false      false
///   dynamic_range        dB       60       -          -         0.1 to 300
///   detection            -        -        aoa        -         see below
///   max_soundings        -        -        20         -         1 to 1024
///   detection_threshold  dB       -        15 (c)     -         +-300
///   range_noise          m        -        half (c)   -         0 to 1e4
///   angle_noise          rad      -        0.009 (c)  -         0 to pi/2
///   water_column         bool     -        false      -
///   rays_per_beam        -        4        4          8         1 to 32
///   elevation_rays       -        64       16         400       1 to 2048
///   elevation_span       half-w.  3        2          2         0.1 to 10
///   threads              -        unset    unset      unset     1 to 1024
///
/// Notes:
///
/// * <range_min> and <range_max> are flat spellings of <range><min> and
///   <range><max>, for configurations that cannot nest.
/// * <beams> of the profiling sonar is the fan's intensity before detection;
///   the soundings per ping are <max_soundings>. Its default <beam_width> is
///   the Surveyor's angle of arrival resolution, 1 degree; with <detection>
///   beamformed, set 7 degrees.
/// * <sound_speed> is what the device assumes. A profiling sonar only
///   reports it, since its soundings are travel times.
/// * <gain> is a number or `auto`, which puts each frame's median echo 24 dB
///   below full scale but clips no more than its brightest 0.1 % of echoes.
/// * <tvg> is `none`, `spreading` or `spreading_absorption` (s+a above).
/// * <detection> is `beamformed` or `angle_of_arrival` (aoa above).
/// * <range_noise> defaults to half a range step.
/// * <labels> publishes the ground truth on <topic>/labels; <water_column>
///   publishes a profiling sonar's intensity before detection on
///   <topic>/water_column.
/// * <always_ping> pings with no subscriber too.
/// * <rays_per_beam>, <elevation_rays>, <elevation_span> and <threads> set
///   how finely the engine samples the scene, not anything about the sonar.
///   Lowering them buys speed at the cost of fidelity. rays_per_beam is the
///   largest lever: below 4, small targets and edges fall between rays and
///   shadows lose detail, and 2 is the practical minimum. Fewer
///   elevation_rays leave gaps in range on surfaces seen at grazing angles,
///   which the footprints of neighboring rays only partly fill. An
///   elevation_span of 3 costs about 50 % more rays than 2. <threads> unset
///   shares the whole pool; 1 keeps a ping on the sonar's own worker, which
///   suits a profiling or sidescan sonar beside an imaging one, and is slow
///   for an imaging sonar.
///
/// <update_rate>, on the sensor itself, is the pings per second, default 10.
/// It is held to c / 2R, so one ping's echoes return before the next, and to
/// no slower than one ping in 1000 s.
///
/// Every value but <water_column> is checked. A value that is not a finite
/// number (or true or false for a flag), a count that is not a whole number,
/// or a value outside its range refuses the sensor with an error that names
/// it, and the rest of the world runs. <vertical_fov> times <elevation_span>
/// must stay under 2.967 rad (170 degrees). The values together are then
/// sized by PlanCameraLayout: the fan (the horizontal field of view plus four
/// beam widths) may not pass a full circle, and may have at most 32 768
/// columns of rays, 2 097 152 rays and 33 554 432 column samples (columns
/// times samples); the cameras that draw it may be at most six, 8192 pixels a
/// side and 67 108 864 pixels in all. An unknown element is warned about and
/// ignored.
///
/// The configuration returned is the type's exemplar with whatever the block
/// sets on top. Angles in radians, as SDF gives them.
/// Every value is checked against a range, and the ray fan and cameras the
/// whole would need against PlanCameraLayout's limits, so a configuration
/// this returns can be built.
/// \param[in] _type The sensor's gz:type.
/// \param[in] _block The <gz:sonar> element; null for the exemplar as it is.
/// \param[out] _labels Whether the ground-truth labels topic is on.
/// \param[out] _error Why it failed, when it returns empty.
/// \return The configuration, or empty if the block is invalid.
std::optional<gz::maritime::sonar::SonarConfig> LoadSonarConfig(
  const std::string &_type, const sdf::ElementPtr &_block, bool &_labels,
  std::string &_error);

/// \brief The acoustic marks on one <visual> or <model>: each set only where
/// the element is present, so the levels of the precedence can be layered.
struct AcousticMarks
{
  std::optional<double> lambertDb;
  std::optional<double> specularDb;
  std::optional<double> specularWidth;
  bool transparent{false};
};

/// \brief Read the acoustic marks of a <visual> or <model>: its attributes
/// gz:acoustic_lambert, gz:acoustic_specular, gz:acoustic_specular_width
/// (numbers) and gz:acoustic_transparent (true or false), as in
/// <visual name="glass" gz:acoustic_lambert="-30">. A malformed value is
/// reported and left unset.
/// \param[in] _element The element.
/// \return The marks it sets.
AcousticMarks ReadAcousticMarks(const sdf::ElementPtr &_element);

/// \brief Read a block of acoustic values written without the prefix, as in
/// the world system's <seabed> and <default>: <lambert>, <specular>,
/// <specular_width>.
/// \param[in] _element The block.
/// \return The values it sets.
AcousticMarks ReadAcousticValues(const sdf::ElementPtr &_element);

/// \brief Read the world system's water and seed: <temperature> (-2 to
/// 40 C), <salinity> (0 to 45 PSU), <sound_speed> (1300 to 1700 m/s) and
/// <seed> (a whole number), each strictly; absent ones keep their value.
/// \param[in] _plugin The sonar system's <plugin> element.
/// \param[in,out] _water The water, with defaults on entry.
/// \param[in,out] _seed The seed, with its default on entry.
/// \param[out] _error Why it failed, when it returns false.
/// \return Whether every value given was valid.
bool ReadWater(const sdf::ElementPtr &_plugin,
  gz::maritime::sonar::Water &_water, std::uint64_t &_seed,
  std::string &_error);

/// \brief Apply marks on top of properties: what the marks set wins.
/// \param[in,out] _properties The properties.
/// \param[in] _marks The marks.
void ApplyMarks(gz::maritime::sonar::AcousticProperties &_properties,
  const AcousticMarks &_marks);
}  // namespace gz::sim::maritime

#endif  // GZ_MARITIME_SONAR_SYSTEMS_SONARSDF_HH_
