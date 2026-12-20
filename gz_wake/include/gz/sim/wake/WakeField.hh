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
#ifndef GZ_SIM_WAKE_WAKEFIELD_HH_
#define GZ_SIM_WAKE_WAKEFIELD_HH_

#include <memory>
#include <string>
#include <vector>

#include <gz/math/Vector2.hh>

namespace gz::sim::wake
{
/// \brief The volume of the hollow a hull holds the water down by, over
/// its length times its beam times its depth: (pi / 2 - 2 / pi) / 4, the
/// volume under a cos^2 ellipse of unit depth.
inline constexpr double kHollowVolume =
    (3.14159265358979323846 / 2.0 - 2.0 / 3.14159265358979323846) / 4.0;

/// \brief How a wake field is computed.
struct WakeSettings
{
  /// \brief Cells per side of a field, a power of two from 16 to 1024.
  int cells{256};

  /// \brief The side of a cell, m. The shortest wave the field carries is
  /// two cells long: 0.3 m by default, the transverse wave of a hull at
  /// 0.7 m/s.
  double cell{0.15};

  /// \brief Simulation time of a step, s. The waves are integrated exactly
  /// whatever the step; it sets how often a moving hull presses on the
  /// water, so a hull should not cross more than a cell in a step.
  double step{1.0 / 30.0};

  /// \brief A viscosity on the short waves, m^2/s: a wave of wavenumber k
  /// fades by exp(-2 nu k^2) a second. The default takes a wave two cells
  /// long down to 1/e in 11 s and leaves the waves of a wake alone; ten
  /// times more fades the shorter, diverging waves enough to narrow the
  /// wedge.
  double viscosity{1e-4};

  /// \brief The band at a field's edge that absorbs what reaches it, in
  /// cells, so nothing comes back in on the other side.
  int sponge{16};

  /// \brief Seconds for foam to fade to 1/e.
  double foamTime{4.0};

  /// \brief Below this speed, m/s, a hull makes no white water.
  double foamSpeed{0.5};

  /// \brief How fast foam spreads, m^2/s: a diffusion, so a trail of white
  /// water widens as it ages, by sqrt(2 D t). At most a fifth of a cell's
  /// area a step, beyond which it would not be stable.
  double foamSpread{0.01};

  /// \brief The gravity, m/s^2.
  double gravity{9.80665};

  /// \brief Put back to its default what is out of range.
  /// \param[out] _why What was, one line each; may be null.
  /// \return True if everything was in range.
  bool Validate(std::string *_why = nullptr);
};

/// \brief A hull pressing on the water for one step: an ellipse at the
/// waterline, as the field sees it.
struct HullAt
{
  /// \brief The ellipse's centre, in the world, m.
  math::Vector2d centre;

  /// \brief The heading of the hull's length, rad, from +x.
  double yaw{0.0};

  /// \brief Length, beam and draft, m.
  double length{1.0};
  double beam{0.5};
  double draft{0.1};

  /// \brief The hull's velocity in the world, m/s.
  math::Vector2d velocity;

  /// \brief How hard it presses, from 0 to 1: a hull that comes to the
  /// water or leaves it does so over a second, so it does not ring.
  double strength{1.0};
};

/// \brief The waves and the foam a few hulls leave on deep water, in a
/// square window that follows them.
///
/// Each hull is a pressure on the surface that, at rest, holds the water
/// down by its draft under it, cos^2 across the ellipse: a volume of
/// 0.23 length beam draft. The free surface
/// is integrated exactly in Fourier space with the deep water dispersion,
/// omega^2 = g k, so a moving hull leaves the Kelvin wedge without being
/// told to: a 19.5 degree half angle at low Froude numbers, narrower at
/// high ones, and transverse waves 2 pi U^2 / g long. Foam is stamped along
/// a fast hull's sides and stern and where the waves get steep, and fades.
///
/// The window covers whole cells of a grid fixed in the world, kept as a
/// torus: world cell (I, J) is stored at (I mod N, J mod N), so moving the
/// window only clears what comes in, and a texture with repeat addressing
/// reads the field straight from world coordinates.
class WakeField
{
  /// \param[in] _settings How it is computed, validated.
  public: explicit WakeField(const WakeSettings &_settings = WakeSettings());

  public: ~WakeField();

  public: WakeField(WakeField &&) noexcept;

  public: WakeField &operator=(WakeField &&) noexcept;

  /// \brief The settings, validated.
  public: const WakeSettings &Settings() const;

  /// \brief Move the window so a point is near its centre, by whole cells.
  /// The field stays where it is in the world; what comes into the window
  /// is still water. A move of the window's size or more clears it.
  /// \param[in] _point The point, in the world, m.
  public: void Centre(const math::Vector2d &_point);

  /// \brief The window's south west corner, in the world, m.
  public: math::Vector2d Origin() const;

  /// \brief The window's side, m.
  public: double Side() const;

  /// \brief One step of Settings().step, the hulls pressing on the water.
  /// \param[in] _hulls The hulls, where they are for this step.
  public: void Step(const std::vector<HullAt> &_hulls);

  /// \brief Still water and no foam.
  public: void Clear();

  /// \brief True when nothing moves: the waves beyond the hulls' own
  /// depressions and the foam are too small to see, so stepping the field
  /// with the hulls where they are would change nothing.
  public: bool Quiet() const;

  /// \brief The height of the surface, m, at a point; 0 outside the window.
  public: double Height(const math::Vector2d &_point) const;

  /// \brief How far the hulls hold the water down at a point, m, as last
  /// stepped (negative): the surface the field settles to if they stay
  /// where they are.
  public: double Rest(const math::Vector2d &_point) const;

  /// \brief The slope of the surface, dh/dx and dh/dy, at a point.
  public: math::Vector2d Slope(const math::Vector2d &_point) const;

  /// \brief The foam, from 0 to 1, at a point; 0 outside the window.
  public: double Foam(const math::Vector2d &_point) const;

  /// \brief The field as stored, four floats a cell: the height, its slopes
  /// east and north, and the foam. Cell (i, j) is at 4 (i + j N), and holds
  /// the world cell (I, J) with i = I mod N and j = J mod N, I the floor of
  /// x over the cell's side; cells outside the window are zero.
  /// \param[out] _out 4 N^2 floats.
  public: void Pack(float *_out) const;

  /// \brief The heights as stored, cell (i, j) at i + j N, as Pack lays
  /// them out.
  /// \param[out] _out Resized to N^2.
  public: void Heights(std::vector<float> &_out) const;

  /// \brief The steps taken since construction.
  public: long Steps() const;

  private: class Implementation;
  private: std::unique_ptr<Implementation> impl;
};
}  // namespace gz::sim::wake

#endif  // GZ_SIM_WAKE_WAKEFIELD_HH_
