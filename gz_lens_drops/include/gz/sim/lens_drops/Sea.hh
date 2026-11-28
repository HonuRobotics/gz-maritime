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
#ifndef GZ_SIM_LENS_DROPS_SEA_HH_
#define GZ_SIM_LENS_DROPS_SEA_HH_

namespace gz::sim::lens_drops
{
/// \brief Seconds between two splashes of spray, at least.
inline constexpr double kSprayPause = 0.4;

/// \brief Seconds the closing speed is smoothed over.
inline constexpr double kClosingSmooth = 0.05;

/// \brief The share of the spray speed at which spray starts to fly.
inline constexpr double kSprayStart = 0.5;

/// \brief The share of the spray height at which the lens is as good as
/// at the water, and what it has coming is thrown.
inline constexpr double kSprayImpact = 0.2;

/// \brief The share of its fastest closing below which an approach is
/// taken to have ended, short of the water.
inline constexpr double kSprayEase = 0.8;

/// \brief How the sea reaches a lens near it.
struct SeaParams
{
  /// \brief The lens can be reached by spray within this height of the
  /// water, m. 0: the sea is not watched at all.
  double sprayHeight{0.0};

  /// \brief The speed the lens and the water close at, m/s, that throws a
  /// full splash; half of it throws the first drops.
  double spraySpeed{1.5};

  /// \brief How salty the water is, 0 fresh to 1 sea water.
  double salinity{1.0};
};

/// \brief Parameters made safe: a non-finite field takes its default; the
/// height is held to [0, 10] m, the speed to [0.1, 20] m/s and the salinity
/// to [0, 1].
/// \param[in] _params The parameters.
/// \return The safe parameters.
SeaParams Sanitize(const SeaParams &_params);

/// \brief What the sea did to the lens in a step.
struct SeaEvent
{
  /// \brief Spray thrown at the lens, 0 (none) to 1: for Drops::Splash.
  double splash{0.0};

  /// \brief True when the lens came out of the water: for Drops::Flood.
  bool flood{false};
};

/// \brief Watches a lens's height over the water and says when spray
/// reaches it and when a wave has been over it. Spray: within the spray
/// height of the water, an approach faster than half the spray speed is
/// followed, and when it ends, with the lens at the water (kSprayImpact of
/// the spray height) or the closing easing off (to kSprayEase of its
/// fastest), a splash is thrown, by the square of the fastest closing
/// over the spray speed; at most every kSprayPause. A wave over the lens:
/// it floods when the lens comes back out. No Gazebo header; one watcher
/// per lens.
class SeaWatch
{
  /// \brief Constructor.
  /// \param[in] _params How the sea reaches the lens; sanitized.
  public: explicit SeaWatch(const SeaParams &_params = SeaParams());

  /// \brief How the sea reaches the lens.
  /// \return The sanitized parameters.
  public: const SeaParams &Parameters() const;

  /// \brief Whether the sea is watched: a spray height above 0.
  /// \return True if it is.
  public: bool Watching() const;

  /// \brief Let time pass.
  /// \param[in] _dt Seconds since the last call; not positive or not
  /// finite forgets the last height and gives no event.
  /// \param[in] _height The lens over the water's surface, m; negative
  /// under it. Not finite forgets the last height and gives no event.
  /// \return What the sea did.
  public: SeaEvent Step(double _dt, double _height);

  /// \brief Forget the last height and speed, as after a reset or a
  /// teleport.
  public: void Forget();

  /// \brief Whether the lens is under the water, as last told.
  /// \return True if it is.
  public: bool Under() const;

  /// \brief How the sea reaches the lens.
  private: SeaParams params;

  /// \brief Whether a height was given before.
  private: bool known{false};

  /// \brief The last height, m.
  private: double height{0.0};

  /// \brief The smoothed closing speed, m/s, positive when closing.
  private: double closing{0.0};

  /// \brief Seconds since the last splash.
  private: double sinceSplash{kSprayPause};

  /// \brief The fastest closing of the approach being followed, m/s; 0
  /// when none is.
  private: double peak{0.0};

  /// \brief True from a splash until the closing has fallen away: one
  /// approach throws one splash.
  private: bool thrown{false};
};
}  // namespace gz::sim::lens_drops

#endif  // GZ_SIM_LENS_DROPS_SEA_HH_
