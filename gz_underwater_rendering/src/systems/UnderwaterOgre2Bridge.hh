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
#ifndef GZ_UNDERWATER_RENDERING_UNDERWATEROGRE2BRIDGE_HH_
#define GZ_UNDERWATER_RENDERING_UNDERWATEROGRE2BRIDGE_HH_

#include <cstdint>

// What the plugin and the Ogre bridge say to each other. The bridge is a
// library of its own, loaded with dlopen (the plugin must not link
// gz-rendering's ogre2 library), so this is a C interface, and the water is
// a struct the compiler checks on both sides, with a version the plugin
// checks before anything else.

/// \brief The steps of the light shafts' march along each view ray, for
/// low, medium and high quality. Here, not in the bridge, because the
/// plugin also tells them to whatever else draws the shafts.
constexpr float kUwShaftSteps[3] = {6.0f, 10.0f, 16.0f};

extern "C"
{
/// \brief The version of this interface. Change it with the struct.
#define UW_OGRE2_BRIDGE_VERSION 9

/// \brief The most silt clouds drawn.
#define UW_MAX_SILT 8

/// \brief The water's surface height, world z, m, at a place and time:
/// the still level and the waves there.
typedef double (*UwSurfaceFn)(void *_context, double _x, double _y,
                              double _time);

/// \brief The water, as the plugin hands it to the bridge.
struct UwWater
{
  /// \brief beta^D, beta^B, 1/m, per channel.
  float attenuation[3];
  float backscatter[3];

  /// \brief B-infinity just below the surface, per channel.
  float veil[3];

  /// \brief K_d, 1/m, per channel.
  float diffuse[3];

  /// \brief World z of the still water, m.
  float level;

  /// \brief How strong the daylight is against the renderer's sun; scales
  /// the veil. 0 at night.
  float daylight;

  /// \brief The caustics' strength, already scaled by the waves, 0 to 1.
  float caustics;

  /// \brief The marine snow's density, 0 to 1.
  float snow;

  /// \brief The light shafts' strength, already scaled by the waves and
  /// by the sun, 0 to 1.
  float shafts;

  /// \brief Where the sunlight comes from under the water, for the light
  /// shafts: world frame, a unit vector, z up and positive.
  float sun[3];

  /// \brief The four phases of the caustics' and the light shafts'
  /// pattern at `time`, rad, each in [0, 2 pi).
  float phases[4];

  /// \brief The radius of the port every camera is drawn behind, m; 0 for
  /// none. Within it of the surface, a camera sees a waterline.
  float portRadius;

  /// \brief The air, for cameras above the water: how fast it loses light
  /// with range, 1/m (0 in clear air), the colour far things fade to (as
  /// displayed, 0 to 1), and how thick the rain is drawn (the chance of
  /// a streak in a cell of the streaks' grid, 0 without rain).
  float airExtinction;
  float airFog[3];
  float rainChance;

  /// \brief Silt clouds: how many, then each one's centre (world, m), its
  /// radius, m, and the extinction at its centre, 1/m.
  int siltCount;
  float silt[UW_MAX_SILT][5];

  /// \brief The sediment's colour, per channel.
  float siltColour[3];

  /// \brief The time of the frame, s, simulation time, not wrapped.
  double time;

  /// \brief 0 low, 1 medium, 2 high.
  int quality;

  /// \brief The surface over each camera, asked on the render thread for
  /// every pass, at `time`; null for the still level everywhere. The
  /// plugin's: uw_ogre2_release clears it before the plugin goes.
  UwSurfaceFn surface;
  void *surfaceContext;
};

/// \brief The bridge's version of this interface.
/// \return UW_OGRE2_BRIDGE_VERSION, as the bridge was built.
int uw_ogre2_version();
typedef int (*UwVersionFn)();

/// \brief Put the underwater pieces and listener into Ogre's PBS. Call on
/// the render thread once Ogre is up. What was installed in an Ogre that is
/// gone, by a world before this one in the same process, is forgotten.
/// \param[in] _piecesDir The folder of the underwater pieces.
/// \return 1 if installed (or already), 0 if not.
int uw_ogre2_install(const char *_piecesDir);
typedef int (*UwInstallFn)(const char *);

/// \brief Set the water, or turn it off with a null pointer. Render thread.
/// \param[in] _water The water.
void uw_ogre2_set(const UwWater *_water);
typedef void (*UwSetFn)(const UwWater *);

/// \brief Stop drawing the water, from any thread: the plugin is going (its
/// model removed) and cannot reach the render thread any more. At the start
/// of the next frame the bridge does what uw_ogre2_set(nullptr) does, and
/// stays installed, drawing nothing, until a plugin sets the water again.
void uw_ogre2_release();
typedef void (*UwReleaseFn)();

/// \brief Put Ogre's PBS back as it was. Safe to call twice. Render thread.
void uw_ogre2_uninstall();
typedef void (*UwUninstallFn)();
}

#endif  // GZ_UNDERWATER_RENDERING_UNDERWATEROGRE2BRIDGE_HH_
