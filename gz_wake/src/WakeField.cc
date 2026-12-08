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
#include "gz/sim/wake/WakeField.hh"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <sstream>
#include <utility>

#include "Fft2.hh"

namespace gz::sim::wake
{
namespace
{
constexpr double kPi = 3.14159265358979323846;

/// \brief Free waves and foam below these are nothing to step for: a
/// tenth of a millimetre, a thousandth of white. A hull that stops is quiet
/// some 35 s later.
constexpr float kQuietHeight = 1e-4f;
constexpr float kQuietFoam = 1e-3f;

/// \brief The volume under a cos^2 ellipse of unit depth, over its
/// length times its beam: (pi / 2 - 2 / pi) / 4.
constexpr double kEllipseVolume = (kPi / 2.0 - 2.0 / kPi) / 4.0;

/// \brief A hull is pressed over at least this many cells along and across,
/// holding the same volume down: a narrower one would fall between the
/// cells' centres.
constexpr double kMinCells = 3.0;

/// \brief How fast the sponge absorbs at the window's very edge, 1/s. Any
/// stronger and it reflects more than it absorbs: at 2, 5 % of a hull's ring
/// comes back, against 13 % at 12 and 52 % without a sponge.
constexpr double kSpongeRate = 2.0;

/// \brief Foam: how fast white water builds along a fast hull, per metre
/// it travels, so a faster hull, over each point for less time, leaves as
/// much; and where the waves break, 1/s, from what slope to what slope.
constexpr double kWhiteWaterRate = 2.0;
constexpr double kBreakingRate = 4.0;
constexpr double kBreakingFrom = 0.25;
constexpr double kBreakingFull = 0.5;

/// \brief floor(a / b) and a mod b for any sign, b > 0.
std::int64_t FloorDiv(double _a, double _b)
{
  return static_cast<std::int64_t>(std::floor(_a / _b));
}

int Wrap(std::int64_t _i, int _n)
{
  const std::int64_t m = _i % _n;
  return static_cast<int>(m < 0 ? m + _n : m);
}

bool PowerOfTwo(int _n)
{
  return _n > 0 && (_n & (_n - 1)) == 0;
}
}  // namespace

//////////////////////////////////////////////////
bool WakeSettings::Validate(std::string *_why)
{
  const WakeSettings defaults;
  std::ostringstream why;
  if (!PowerOfTwo(this->cells) || this->cells < 16 || this->cells > 1024)
  {
    why << "cells must be a power of two from 16 to 1024, not "
        << this->cells << "\n";
    this->cells = defaults.cells;
  }
  if (!(this->cell > 0.0) || !std::isfinite(this->cell))
  {
    why << "the cell's side must be positive, not " << this->cell << "\n";
    this->cell = defaults.cell;
  }
  if (!(this->step > 0.0) || !std::isfinite(this->step))
  {
    why << "the step must be positive, not " << this->step << "\n";
    this->step = defaults.step;
  }
  if (!(this->viscosity >= 0.0) || !std::isfinite(this->viscosity))
  {
    why << "the viscosity must be zero or more, not " << this->viscosity
        << "\n";
    this->viscosity = defaults.viscosity;
  }
  if (this->sponge < 0 || this->sponge > this->cells / 4)
  {
    why << "the sponge must be from 0 to a quarter of the cells, not "
        << this->sponge << "\n";
    this->sponge = std::min(defaults.sponge, this->cells / 4);
  }
  if (!(this->foamTime > 0.0) || !std::isfinite(this->foamTime))
  {
    why << "the foam's time must be positive, not " << this->foamTime << "\n";
    this->foamTime = defaults.foamTime;
  }
  if (!(this->foamSpeed > 0.0) || !std::isfinite(this->foamSpeed))
  {
    why << "the foam's speed must be positive, not " << this->foamSpeed
        << "\n";
    this->foamSpeed = defaults.foamSpeed;
  }
  const double most = 0.2 * this->cell * this->cell / this->step;
  if (!(this->foamSpread >= 0.0) || !(this->foamSpread <= most))
  {
    why << "the foam's spread must be from 0 to " << most
        << " m^2/s with these cells and steps, not " << this->foamSpread
        << "\n";
    this->foamSpread = std::min(defaults.foamSpread, most);
  }
  if (!(this->gravity > 0.0) || !std::isfinite(this->gravity))
  {
    why << "the gravity must be positive, not " << this->gravity << "\n";
    this->gravity = defaults.gravity;
  }
  const std::string text = why.str();
  if (_why)
    *_why = text;
  return text.empty();
}

//////////////////////////////////////////////////
class WakeField::Implementation
{
  public: explicit Implementation(const WakeSettings &_s)
    : settings(_s), fft(_s.cells)
  {
    const int n = this->settings.cells;
    const std::size_t cells = static_cast<std::size_t>(n) * n;
    this->height.assign(cells, 0.0f);
    this->speed.assign(cells, 0.0f);
    this->rest.assign(cells, 0.0f);
    this->foam.assign(cells, 0.0f);
    this->re.assign(cells, 0.0f);
    this->im.assign(cells, 0.0f);
    this->re0.assign(cells, 0.0f);
    this->im0.assign(cells, 0.0f);
    this->ar.assign(cells, 0.0f);
    this->ai.assign(cells, 0.0f);
    this->bi.assign(cells, 0.0f);
    this->Coefficients();
    this->sponge.assign(n, 1.0f);
    this->across.assign(n, 1.0f);
    const int w = this->settings.sponge;
    for (int u = 0; u < n; ++u)
    {
      const int d = std::min(u, n - 1 - u);
      if (d < w)
      {
        const double r = static_cast<double>(w - d) / w;
        this->sponge[u] = static_cast<float>(
            std::exp(-kSpongeRate * r * r * this->settings.step));
      }
    }
  }

  /// \brief The step of every mode, packed with the transform of h + i v:
  /// Z' = A Z + B conj(Z(-k)), normalization included. With
  /// c = cos(w dt), s = sin(w dt) and the viscous fade f, H and V evolve as
  /// H' = f (H c + V s / w) and V' = f (-H w s + V c); written for Z = H + i V
  /// that is A = f (c - i s (1/w + w) / 2), B = f i s (1/w - w) / 2, B
  /// purely imaginary.
  private: void Coefficients()
  {
    const int n = this->settings.cells;
    const double norm = 1.0 / (static_cast<double>(n) * n);
    const double dk = 2.0 * kPi / (n * this->settings.cell);
    const double dt = this->settings.step;
    for (int i = 0; i < n; ++i)
    {
      const double kx = dk * (i < n / 2 ? i : i - n);
      for (int j = 0; j < n; ++j)
      {
        const double ky = dk * (j < n / 2 ? j : j - n);
        const double k2 = kx * kx + ky * ky;
        const std::size_t p = static_cast<std::size_t>(i) * n + j;
        double ar, ai, bi;
        if (k2 <= 0.0)
        {
          // The mean keeps its height; its speed is dropped after the loop
          ar = 1.0;
          ai = 0.0;
          bi = 0.0;
        }
        else
        {
          const double w = std::sqrt(this->settings.gravity * std::sqrt(k2));
          const double c = std::cos(w * dt);
          const double s = std::sin(w * dt);
          const double f = std::exp(-2.0 * this->settings.viscosity * k2 * dt);
          ar = f * c;
          ai = -f * 0.5 * s * (1.0 / w + w);
          bi = f * 0.5 * s * (1.0 / w - w);
        }
        this->ar[p] = static_cast<float>(ar * norm);
        this->ai[p] = static_cast<float>(ai * norm);
        this->bi[p] = static_cast<float>(bi * norm);
      }
    }
  }

  /// \brief The storage index of world cell (I, J).
  public: std::size_t Index(std::int64_t _i, std::int64_t _j) const
  {
    const int n = this->settings.cells;
    return static_cast<std::size_t>(Wrap(_j, n)) * n + Wrap(_i, n);
  }

  /// \brief Whether world cell (I, J) is in the window.
  public: bool Inside(std::int64_t _i, std::int64_t _j) const
  {
    const int n = this->settings.cells;
    return _i >= this->i0 && _i < this->i0 + n &&
           _j >= this->j0 && _j < this->j0 + n;
  }

  /// \brief A plane, bilinear between cell centres, 0 outside the window.
  public: double Sample(const std::vector<float> &_plane,
                        const math::Vector2d &_p) const
  {
    const double fx = _p.X() / this->settings.cell - 0.5;
    const double fy = _p.Y() / this->settings.cell - 0.5;
    const std::int64_t ci = static_cast<std::int64_t>(std::floor(fx));
    const std::int64_t cj = static_cast<std::int64_t>(std::floor(fy));
    const double tx = fx - ci;
    const double ty = fy - cj;
    double out = 0.0;
    for (int dj = 0; dj < 2; ++dj)
    {
      for (int di = 0; di < 2; ++di)
      {
        if (!this->Inside(ci + di, cj + dj))
          continue;
        const double wgt = (di ? tx : 1.0 - tx) * (dj ? ty : 1.0 - ty);
        out += wgt * _plane[this->Index(ci + di, cj + dj)];
      }
    }
    return out;
  }

  /// \brief Zero world columns [_from, _to) or rows, every plane.
  public: void ZeroColumns(std::int64_t _from, std::int64_t _to)
  {
    const int n = this->settings.cells;
    for (std::int64_t i = _from; i < _to; ++i)
    {
      const int c = Wrap(i, n);
      for (int r = 0; r < n; ++r)
      {
        const std::size_t p = static_cast<std::size_t>(r) * n + c;
        this->height[p] = this->speed[p] = this->foam[p] = 0.0f;
      }
    }
  }

  public: void ZeroRows(std::int64_t _from, std::int64_t _to)
  {
    const int n = this->settings.cells;
    for (std::int64_t j = _from; j < _to; ++j)
    {
      const std::size_t row = static_cast<std::size_t>(Wrap(j, n)) * n;
      std::fill_n(this->height.begin() + row, n, 0.0f);
      std::fill_n(this->speed.begin() + row, n, 0.0f);
      std::fill_n(this->foam.begin() + row, n, 0.0f);
    }
  }

  /// \brief Visit the world cells near a hull, with the hull's own
  /// coordinates of each: along it and across it, m.
  public: template <typename F>
  void AroundHull(const HullAt &_h, double _reach, F _visit)
  {
    const double r = 0.5 * std::max(_h.length, _h.beam) * _reach;
    const double cell = this->settings.cell;
    const std::int64_t ia = FloorDiv(_h.centre.X() - r, cell);
    const std::int64_t ib = FloorDiv(_h.centre.X() + r, cell);
    const std::int64_t ja = FloorDiv(_h.centre.Y() - r, cell);
    const std::int64_t jb = FloorDiv(_h.centre.Y() + r, cell);
    const double cs = std::cos(_h.yaw);
    const double sn = std::sin(_h.yaw);
    for (std::int64_t j = ja; j <= jb; ++j)
    {
      for (std::int64_t i = ia; i <= ib; ++i)
      {
        if (!this->Inside(i, j))
          continue;
        const double dx = (i + 0.5) * cell - _h.centre.X();
        const double dy = (j + 0.5) * cell - _h.centre.Y();
        _visit(this->Index(i, j), cs * dx + sn * dy, -sn * dx + cs * dy);
      }
    }
  }

  public: void Step(const std::vector<HullAt> &_hulls)
  {
    const int n = this->settings.cells;
    const std::size_t cells = static_cast<std::size_t>(n) * n;
    const double dt = this->settings.step;

    // Where the hulls hold the water down: their draft, cos^2 across the
    // ellipse. The cells hold exactly the ellipse's volume wherever the hull
    // is between them, so a hull crossing the grid does not pulse; one
    // narrower than a few cells is spread over them, the same volume.
    std::fill(this->rest.begin(), this->rest.end(), 0.0f);
    const double area = this->settings.cell * this->settings.cell;
    for (const auto &h : _hulls)
    {
      if (!(h.strength > 0.0) || !(h.length > 0.0) || !(h.beam > 0.0) ||
          !(h.draft > 0.0))
      {
        continue;
      }
      const double volume = h.draft * std::min(h.strength, 1.0) *
                            kEllipseVolume * h.length * h.beam;
      HullAt wide = h;
      wide.length = std::max(h.length, kMinCells * this->settings.cell);
      wide.beam = std::max(h.beam, kMinCells * this->settings.cell);
      auto shape = [&wide](double _u, double _v)
      {
        const double rho = std::hypot(2.0 * _u / wide.length,
                                      2.0 * _v / wide.beam);
        if (rho >= 1.0)
          return 0.0;
        const double c = std::cos(0.5 * kPi * rho);
        return c * c;
      };
      double sum = 0.0;
      this->AroundHull(wide, 1.0, [&](std::size_t, double _u, double _v)
      { sum += shape(_u, _v); });
      if (!(sum > 0.0))
        continue;
      const double scale = volume / (sum * area);
      this->AroundHull(wide, 1.0, [&](std::size_t _p, double _u, double _v)
      { this->rest[_p] -= static_cast<float>(scale * shape(_u, _v)); });
    }

    // The free surface, height over the hulls' rest and its speed, as one
    // complex field; one step of every mode; back
    for (std::size_t p = 0; p < cells; ++p)
    {
      this->re[p] = this->height[p] - this->rest[p];
      this->im[p] = this->speed[p];
    }
    this->fft.Run(this->re.data(), this->im.data(), false);
    // Z'(k) = A Z(k) + B conj(Z(-k)), from a copy of Z, row by row: the
    // row of -k is row (n - i) mod n read backwards from column n - j
    std::copy(this->re.begin(), this->re.end(), this->re0.begin());
    std::copy(this->im.begin(), this->im.end(), this->im0.begin());
    for (int i = 0; i < n; ++i)
    {
      const std::size_t row = static_cast<std::size_t>(i) * n;
      const std::size_t mirror = static_cast<std::size_t>((n - i) % n) * n;
      const float *__restrict zr = this->re0.data() + row;
      const float *__restrict zi = this->im0.data() + row;
      const float *__restrict wr = this->re0.data() + mirror;
      const float *__restrict wi = this->im0.data() + mirror;
      const float *__restrict ar = this->ar.data() + row;
      const float *__restrict ai = this->ai.data() + row;
      const float *__restrict bi = this->bi.data() + row;
      float *__restrict outr = this->re.data() + row;
      float *__restrict outi = this->im.data() + row;
      for (int j = 0; j < n; ++j)
      {
        const int nj = j == 0 ? 0 : n - j;
        // conj(Z(-k)) = (wr, -wi); B is purely imaginary
        const float cr = wr[nj], ci = -wi[nj];
        outr[j] = ar[j] * zr[j] - ai[j] * zi[j] - bi[j] * ci;
        outi[j] = ar[j] * zi[j] + ai[j] * zr[j] + bi[j] * cr;
      }
    }
    // The mean, a real height and a real speed: no wave to carry it, the
    // height stays and the speed goes
    this->im[0] = 0.0f;
    this->fft.Run(this->re.data(), this->im.data(), true);

    // Back on the hulls' rest; the sponge at the window's edge
    for (int c = 0; c < n; ++c)
      this->across[c] = this->sponge[Wrap(c - this->i0, n)];
    float free = 0.0f;
    for (int r = 0; r < n; ++r)
    {
      const float fy = this->sponge[Wrap(r - this->j0, n)];
      const std::size_t row = static_cast<std::size_t>(r) * n;
      const float *__restrict er = this->re.data() + row;
      const float *__restrict ei = this->im.data() + row;
      const float *__restrict rr = this->rest.data() + row;
      float *__restrict hh = this->height.data() + row;
      float *__restrict vv = this->speed.data() + row;
      const float *__restrict fx = this->across.data();
      for (int c = 0; c < n; ++c)
      {
        const float f = fy * fx[c];
        const float e = er[c] * f;
        hh[c] = e + rr[c];
        vv[c] = ei[c] * f;
        free = std::max(free, std::max(std::abs(e), std::abs(vv[c])));
      }
    }

    // Foam: it fades; a fast hull whitens the water along its sides and
    // stern; steep waves break
    const float fade = static_cast<float>(
        std::exp(-dt / this->settings.foamTime));
    // It fades and spreads: one explicit step of the diffusion, which only
    // averages, so the most foam is no more than it was, faded
    const float k = static_cast<float>(this->settings.foamSpread * dt /
        (this->settings.cell * this->settings.cell));
    if (k > 0.0f && this->foamMost > 0.0f)
    {
      std::copy(this->foam.begin(), this->foam.end(), this->re0.begin());
      for (int r = 0; r < n; ++r)
      {
        const float *__restrict up = this->re0.data() +
            static_cast<std::size_t>((r + 1) % n) * n;
        const float *__restrict down = this->re0.data() +
            static_cast<std::size_t>((r + n - 1) % n) * n;
        const float *__restrict mid = this->re0.data() +
            static_cast<std::size_t>(r) * n;
        float *__restrict out = this->foam.data() +
            static_cast<std::size_t>(r) * n;
        // The two columns at the torus' seam, then the rest without a
        // branch, which the compiler vectorizes
        out[0] = (mid[0] + k * (mid[1] + mid[n - 1] + up[0] + down[0] -
                                4.0f * mid[0])) * fade;
        out[n - 1] = (mid[n - 1] + k * (mid[0] + mid[n - 2] + up[n - 1] +
                      down[n - 1] - 4.0f * mid[n - 1])) * fade;
        for (int c = 1; c < n - 1; ++c)
        {
          out[c] = (mid[c] + k * (mid[c + 1] + mid[c - 1] + up[c] + down[c] -
                                  4.0f * mid[c])) * fade;
        }
      }
    }
    else
    {
      for (auto &f : this->foam)
        f *= fade;
    }
    float most = this->foamMost * fade;
    for (const auto &h : _hulls)
    {
      const double u = h.velocity.Length();
      // None at the foam's speed, all of it at three times that
      const double white = std::clamp(
          (u - this->settings.foamSpeed) / (2.0 * this->settings.foamSpeed),
          0.0, 1.0) *
          std::clamp(h.strength, 0.0, 1.0);
      if (!(white > 0.0) || !(h.length > 0.0) || !(h.beam > 0.0))
        continue;
      HullAt wide = h;
      wide.length = std::max(h.length, kMinCells * this->settings.cell);
      wide.beam = std::max(h.beam, kMinCells * this->settings.cell);
      this->AroundHull(wide, 2.2, [&](std::size_t _p, double _u, double _v)
      {
        const double rho = std::hypot(2.0 * _u / wide.length,
                                      2.0 * _v / wide.beam);
        const double ring = std::exp(-std::pow((rho - 1.0) / 0.3, 2.0));
        const double aft = std::clamp(-2.0 * _u / wide.length, 0.0, 1.0);
        // The wash behind the stern, as wide as the hull, half its length
        // long, fading out aft
        const double behind = (-_u - 0.5 * wide.length) / (0.5 * wide.length);
        const double wash = behind > -0.2 && behind < 1.0 &&
            std::abs(_v) < 0.6 * wide.beam ? 1.0 - std::max(0.0, behind) : 0.0;
        const double rate = kWhiteWaterRate * u * white *
            std::max(ring * (0.3 + 0.7 * aft), wash);
        float &f = this->foam[_p];
        f += (1.0f - f) * static_cast<float>(1.0 - std::exp(-rate * dt));
        most = std::max(most, f);
      });
    }
    // Steep free waves break. The free surface is what the step left in
    // re, before the sponge; near the edge, where they differ, the waves
    // are being absorbed anyway.
    const float inv2 = static_cast<float>(0.5 / this->settings.cell);
    const float from2 = static_cast<float>(kBreakingFrom * kBreakingFrom);
    for (int r = 0; r < n; ++r)
    {
      const float *__restrict up = this->re.data() +
          static_cast<std::size_t>((r + 1) % n) * n;
      const float *__restrict down = this->re.data() +
          static_cast<std::size_t>((r + n - 1) % n) * n;
      const float *__restrict mid = this->re.data() +
          static_cast<std::size_t>(r) * n;
      for (int c = 0; c < n; ++c)
      {
        const float sx = (mid[c + 1 < n ? c + 1 : 0] -
                          mid[c > 0 ? c - 1 : n - 1]) * inv2;
        const float sy = (up[c] - down[c]) * inv2;
        const float s2 = sx * sx + sy * sy;
        if (s2 <= from2)
          continue;
        const double slope = std::sqrt(static_cast<double>(s2));
        const double rate = kBreakingRate * std::min(1.0,
            (slope - kBreakingFrom) / (kBreakingFull - kBreakingFrom));
        float &f = this->foam[static_cast<std::size_t>(r) * n + c];
        f += (1.0f - f) * static_cast<float>(1.0 - std::exp(-rate * dt));
        most = std::max(most, f);
      }
    }
    this->foamMost = most;
    this->quiet = free < kQuietHeight && most < kQuietFoam;
    ++this->steps;
  }

  public: WakeSettings settings;
  public: Fft2 fft;

  /// \brief The planes, stored as a torus: height, its rate, the hulls'
  /// rest, foam, and the transform's two planes.
  public: std::vector<float> height, speed, rest, foam, re, im;

  /// \brief The spectrum before the step, and the step of each mode: A's
  /// two parts and B's imaginary one.
  public: std::vector<float> re0, im0, ar, ai, bi;

  /// \brief The sponge's factor a step by distance from the window's edge,
  /// and by storage column for this step.
  public: std::vector<float> sponge, across;

  /// \brief The window's south west world cell.
  public: std::int64_t i0{0}, j0{0};

  /// \brief Whether the window has been placed yet.
  public: bool placed{false};

  /// \brief The most foam anywhere.
  public: float foamMost{0.0f};

  public: bool quiet{true};
  public: long steps{0};
};

//////////////////////////////////////////////////
namespace
{
WakeSettings Validated(WakeSettings _s)
{
  _s.Validate();
  return _s;
}
}  // namespace

//////////////////////////////////////////////////
WakeField::WakeField(const WakeSettings &_settings)
  : impl(std::make_unique<Implementation>(Validated(_settings)))
{
  const int n = this->impl->settings.cells;
  this->impl->i0 = -n / 2;
  this->impl->j0 = -n / 2;
}

//////////////////////////////////////////////////
WakeField::~WakeField() = default;
WakeField::WakeField(WakeField &&) noexcept = default;
WakeField &WakeField::operator=(WakeField &&) noexcept = default;

//////////////////////////////////////////////////
const WakeSettings &WakeField::Settings() const
{
  return this->impl->settings;
}

//////////////////////////////////////////////////
void WakeField::Centre(const math::Vector2d &_point)
{
  auto &d = *this->impl;
  const int n = d.settings.cells;
  const std::int64_t ni = FloorDiv(_point.X(), d.settings.cell) - n / 2;
  const std::int64_t nj = FloorDiv(_point.Y(), d.settings.cell) - n / 2;
  if (!d.placed || std::abs(ni - d.i0) >= n || std::abs(nj - d.j0) >= n)
  {
    if (d.placed)
      this->Clear();
    d.i0 = ni;
    d.j0 = nj;
    d.placed = true;
    return;
  }
  // What comes in on the leading side was last on the trailing side: clear
  if (ni > d.i0)
    d.ZeroColumns(d.i0 + n, ni + n);
  else if (ni < d.i0)
    d.ZeroColumns(ni, d.i0);
  d.i0 = ni;
  if (nj > d.j0)
    d.ZeroRows(d.j0 + n, nj + n);
  else if (nj < d.j0)
    d.ZeroRows(nj, d.j0);
  d.j0 = nj;
}

//////////////////////////////////////////////////
math::Vector2d WakeField::Origin() const
{
  return {this->impl->i0 * this->impl->settings.cell,
          this->impl->j0 * this->impl->settings.cell};
}

//////////////////////////////////////////////////
double WakeField::Side() const
{
  return this->impl->settings.cells * this->impl->settings.cell;
}

//////////////////////////////////////////////////
void WakeField::Step(const std::vector<HullAt> &_hulls)
{
  this->impl->placed = true;
  this->impl->Step(_hulls);
}

//////////////////////////////////////////////////
void WakeField::Clear()
{
  auto &d = *this->impl;
  std::fill(d.height.begin(), d.height.end(), 0.0f);
  std::fill(d.speed.begin(), d.speed.end(), 0.0f);
  std::fill(d.rest.begin(), d.rest.end(), 0.0f);
  std::fill(d.foam.begin(), d.foam.end(), 0.0f);
  d.foamMost = 0.0f;
  d.quiet = true;
}

//////////////////////////////////////////////////
bool WakeField::Quiet() const
{
  return this->impl->quiet;
}

//////////////////////////////////////////////////
double WakeField::Height(const math::Vector2d &_point) const
{
  return this->impl->Sample(this->impl->height, _point);
}

//////////////////////////////////////////////////
double WakeField::Rest(const math::Vector2d &_point) const
{
  return this->impl->Sample(this->impl->rest, _point);
}

//////////////////////////////////////////////////
math::Vector2d WakeField::Slope(const math::Vector2d &_point) const
{
  const double e = 0.5 * this->impl->settings.cell;
  return {(this->Height(_point + math::Vector2d(e, 0)) -
           this->Height(_point - math::Vector2d(e, 0))) / (2.0 * e),
          (this->Height(_point + math::Vector2d(0, e)) -
           this->Height(_point - math::Vector2d(0, e))) / (2.0 * e)};
}

//////////////////////////////////////////////////
double WakeField::Foam(const math::Vector2d &_point) const
{
  return this->impl->Sample(this->impl->foam, _point);
}

//////////////////////////////////////////////////
void WakeField::Pack(float *_out) const
{
  const auto &d = *this->impl;
  const int n = d.settings.cells;
  const float inv2 = static_cast<float>(0.5 / d.settings.cell);
  for (int r = 0; r < n; ++r)
  {
    const std::size_t up = static_cast<std::size_t>((r + 1) % n) * n;
    const std::size_t down = static_cast<std::size_t>((r + n - 1) % n) * n;
    const std::size_t row = static_cast<std::size_t>(r) * n;
    for (int c = 0; c < n; ++c)
    {
      const std::size_t p = row + c;
      float *o = _out + 4 * p;
      o[0] = d.height[p];
      o[1] = (d.height[row + (c + 1) % n] - d.height[row + (c + n - 1) % n]) *
             inv2;
      o[2] = (d.height[up + c] - d.height[down + c]) * inv2;
      o[3] = d.foam[p];
    }
  }
}

//////////////////////////////////////////////////
void WakeField::Heights(std::vector<float> &_out) const
{
  _out = this->impl->height;
}

//////////////////////////////////////////////////
long WakeField::Steps() const
{
  return this->impl->steps;
}
}  // namespace gz::sim::wake
