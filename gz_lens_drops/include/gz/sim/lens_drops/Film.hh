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
#ifndef GZ_SIM_LENS_DROPS_FILM_HH_
#define GZ_SIM_LENS_DROPS_FILM_HH_

namespace gz::sim::lens_drops
{
/// \brief A level under this is none: the film is not drawn.
inline constexpr double kFilmGone = 1e-3;

/// \brief What drives the films on a camera's port.
struct FilmParams
{
  /// \brief How fogged the port ends up, 0 clear to 1 all of it:
  /// condensation inside the housing. The fog goes there over the fog
  /// time, forming and clearing alike.
  double fog{0.0};

  /// \brief Seconds for the fog to get 1 - 1/e of the way to where it
  /// ends up, in [0.1, 3600].
  double fogTime{20.0};

  /// \brief How fast growth covers the port, in ports per hour of
  /// simulation time, in [0, 3600]: 0.01 covers it in a little over four
  /// days. 0: none grows.
  double foulingRate{0.0};
};

/// \brief Parameters made safe: a non-finite field takes its default, then
/// each is clamped to the range its member documents (the fog to [0, 1]).
/// \param[in] _params The parameters.
/// \return The safe parameters.
FilmParams Sanitize(const FilmParams &_params);

/// \brief The films on a camera's port, as behaviour: condensation inside
/// the housing, which forms and clears with a time constant, and growth
/// on the outside (slime, algae), which builds up over hours and stays
/// until the port is cleaned. Each is a level from 0 to 1; how a level
/// looks is the renderer's. Every change is the exact one over the step,
/// so nothing depends on the step size. No Gazebo header; the caller
/// locks.
class LensFilm
{
  /// \brief Constructor.
  /// \param[in] _params What drives the films; sanitized.
  public: explicit LensFilm(const FilmParams &_params = FilmParams());

  /// \brief Change what drives the films. The levels stay.
  /// \param[in] _params The parameters; sanitized.
  public: void SetParams(const FilmParams &_params);

  /// \brief What drives the films.
  /// \return The sanitized parameters.
  public: const FilmParams &Parameters() const;

  /// \brief Let time pass.
  /// \param[in] _dt Seconds; zero, negative or not finite does nothing.
  public: void Step(double _dt);

  /// \brief How fogged the port is now.
  /// \return 0 clear to 1.
  public: double Fog() const;

  /// \brief How much of the port growth covers now.
  /// \return 0 clean to 1.
  public: double Fouling() const;

  /// \brief Set how much growth is on the port: 0 cleans it.
  /// \param[in] _level 0 to 1, clamped; not finite does nothing.
  public: void SetFouling(double _level);

  /// \brief Whether there is no film to draw: both levels under
  /// kFilmGone.
  /// \return True if the port is clear and clean.
  public: bool Clear() const;

  /// \brief Start again: no fog, no growth. The parameters stay.
  public: void Reset();

  /// \brief What drives the films, sanitized.
  private: FilmParams params;

  /// \brief The fog now.
  private: double fog{0.0};

  /// \brief The growth now.
  private: double fouling{0.0};
};
}  // namespace gz::sim::lens_drops

#endif  // GZ_SIM_LENS_DROPS_FILM_HH_
