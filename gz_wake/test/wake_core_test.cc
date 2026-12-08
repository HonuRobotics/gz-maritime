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
// The wake field and the wakes of a world, without Gazebo running: the
// physics of the waves, the window, the foam, and the bookkeeping.
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdint>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "Fft2.hh"
#include "gz/sim/wake/Wake.hh"
#include "gz/sim/wake/WakeField.hh"
#include "gz/sim/wake/WakeHeights.hh"

using namespace gz;
using namespace sim::wake;

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kG = 9.80665;

/// \brief A hull along +x, its speed ramped up over 5 s so it starts
/// without a ring of waves.
struct Voyage
{
  WakeField field;
  HullAt hull;
  double time{0.0};

  explicit Voyage(const WakeSettings &_s = WakeSettings()) : field(_s) {}

  /// \brief Step to a time at a speed, from where it is.
  void To(double _t, double _speed)
  {
    const double dt = this->field.Settings().step;
    while (this->time + dt <= _t + 1e-9)
    {
      this->time += dt;
      const double u = _speed * std::min(1.0, this->time / 5.0);
      this->hull.velocity.Set(u, 0.0);
      this->hull.centre.X() += u * dt;
      this->field.Step({this->hull});
    }
  }
};

/// \brief The half angle of the wedge, degrees, from the slope of the line
/// through the peaks of the waves' envelope, at 6 to 16 wavelengths behind.
double WedgeAngle(const WakeField &_f, const HullAt &_h, double _speed)
{
  const double lambda = 2.0 * kPi * _speed * _speed / kG;
  const double cell = _f.Settings().cell;
  std::vector<double> s, y;
  for (double back = 6.0 * lambda; back <= 16.0 * lambda; back += lambda / 2)
  {
    const double x = _h.centre.X() - back;
    double best = 0.0, at = 0.0;
    for (double yy = 0.5; yy < 0.4 * _f.Side(); yy += cell / 2)
    {
      double env = 0.0;
      for (double dx = -lambda / 2; dx <= lambda / 2; dx += cell / 2)
      {
        env = std::max(env, std::abs(_f.Height({x + dx, _h.centre.Y() + yy})));
      }
      if (env > best)
      {
        best = env;
        at = yy;
      }
    }
    s.push_back(back);
    y.push_back(at);
  }
  // Least squares slope
  double ms = 0, my = 0;
  for (std::size_t i = 0; i < s.size(); ++i)
  {
    ms += s[i];
    my += y[i];
  }
  ms /= s.size();
  my /= s.size();
  double num = 0, den = 0;
  for (std::size_t i = 0; i < s.size(); ++i)
  {
    num += (s[i] - ms) * (y[i] - my);
    den += (s[i] - ms) * (s[i] - ms);
  }
  return std::atan(num / den) * 180.0 / kPi;
}

/// \brief The largest |height| over a rectangle.
double Most(const WakeField &_f, double _x0, double _x1, double _y0,
            double _y1)
{
  double m = 0.0;
  const double c = _f.Settings().cell;
  for (double x = _x0; x <= _x1; x += c)
  {
    for (double y = _y0; y <= _y1; y += c)
      m = std::max(m, std::abs(_f.Height({x, y})));
  }
  return m;
}

/// \brief One vehicle, one hull.
Wakes::Source Boat(double _x, double _y, double _z = 0.0, double _yaw = 0.0)
{
  Wakes::Source s;
  s.pose = math::Pose3d(_x, _y, _z, 0, 0, _yaw);
  Hull h;
  h.length = 1.2;
  h.beam = 0.6;
  h.draft = 0.1;
  s.data.hulls.push_back(h);
  return s;
}
}  // namespace

//////////////////////////////////////////////////
// The transform against a direct sum, with an even and an odd number of
// stages, and back.
TEST(WakeFft, MatchesTheDirectSum)
{
  for (int n : {2, 4, 8, 16})
  {
    Fft2 fft(n);
    std::vector<float> re(n * n), im(n * n);
    for (int i = 0; i < n * n; ++i)
    {
      re[i] = static_cast<float>(std::sin(i * 0.37) + 0.1 * (i % 7));
      im[i] = static_cast<float>(std::cos(i * 0.11));
    }
    const auto r0 = re, i0 = im;
    fft.Run(re.data(), im.data(), false);
    for (int a = 0; a < n; ++a)
    {
      for (int b = 0; b < n; ++b)
      {
        std::complex<double> sum = 0;
        for (int y = 0; y < n; ++y)
        {
          for (int x = 0; x < n; ++x)
          {
            sum += std::complex<double>(r0[y * n + x], i0[y * n + x]) *
                std::polar(1.0, -2 * kPi * (double(a * x) + b * y) / n);
          }
        }
        // Left transposed
        EXPECT_NEAR(re[a * n + b], sum.real(), 1e-4) << n << " " << a << b;
        EXPECT_NEAR(im[a * n + b], sum.imag(), 1e-4) << n << " " << a << b;
      }
    }
    fft.Run(re.data(), im.data(), true);
    for (int i = 0; i < n * n; ++i)
    {
      EXPECT_NEAR(re[i] / (n * n), r0[i], 1e-5);
      EXPECT_NEAR(im[i] / (n * n), i0[i], 1e-5);
    }
  }
}

//////////////////////////////////////////////////
// What is out of range goes back to its default, and says so.
TEST(WakeSettings, OutOfRangeGoesBackToTheDefault)
{
  WakeSettings good;
  std::string why;
  EXPECT_TRUE(good.Validate(&why));
  EXPECT_TRUE(why.empty());

  const WakeSettings d;
  WakeSettings bad;
  bad.cells = 100;
  bad.cell = -1;
  bad.step = 0;
  bad.viscosity = -1;
  bad.sponge = 200;
  bad.foamTime = 0;
  bad.foamSpeed = std::nan("");
  bad.foamSpread = 1.0;
  bad.gravity = 0;
  EXPECT_FALSE(bad.Validate(&why));
  EXPECT_EQ(bad.cells, d.cells);
  EXPECT_EQ(bad.cell, d.cell);
  EXPECT_EQ(bad.step, d.step);
  EXPECT_EQ(bad.viscosity, d.viscosity);
  EXPECT_EQ(bad.sponge, d.sponge);
  EXPECT_EQ(bad.foamTime, d.foamTime);
  EXPECT_EQ(bad.foamSpeed, d.foamSpeed);
  EXPECT_EQ(bad.foamSpread, d.foamSpread);
  EXPECT_EQ(bad.gravity, d.gravity);
  EXPECT_EQ(std::count(why.begin(), why.end(), '\n'), 9) << why;

  for (int cells : {8, 2048, 0, -256})
  {
    WakeSettings s;
    s.cells = cells;
    EXPECT_FALSE(s.Validate()) << cells;
    EXPECT_EQ(s.cells, d.cells);
  }
  WakeSettings small;
  small.cells = 16;
  EXPECT_FALSE(small.Validate()) << "a 16 cell sponge in 16 cells";
  EXPECT_EQ(small.sponge, 4);
}

//////////////////////////////////////////////////
// A hull at rest holds the water down by its draft under it, its volume
// and no more, and leaves the water around it flat.
TEST(WakeField, AHullAtRestHoldsItsVolumeDown)
{
  WakeSettings s;
  WakeField f(s);
  f.Centre({0, 0});
  HullAt h;
  h.length = 1.2;
  h.beam = 0.6;
  h.draft = 0.1;
  // At a cell's centre, where the field holds the peak
  h.centre.Set(0.075, 0.075);
  for (int i = 0; i < 30 * 40; ++i)
  {
    h.strength = std::min(1.0, i * s.step);
    f.Step({h});
  }
  EXPECT_NEAR(f.Height(h.centre), -0.1, 0.002);
  EXPECT_NEAR(f.Rest(h.centre), -0.1, 0.002);
  // Its volume: (pi / 2 - 2 / pi) / 4 of length, beam and draft
  double volume = 0.0;
  for (double x = -1.0; x <= 1.0; x += s.cell)
  {
    for (double y = -1.0; y <= 1.0; y += s.cell)
      volume -= f.Height({x + s.cell / 2, y + s.cell / 2}) * s.cell * s.cell;
  }
  EXPECT_NEAR(volume, 0.2335 * 1.2 * 0.6 * 0.1, 0.0002);
  EXPECT_LT(Most(f, 1.5, 10, -10, 10), 0.002 * h.draft)
      << "the water beside a hull at rest is not flat";
  EXPECT_LT(f.Slope({5, 5}).Length(), 1e-4);
  EXPECT_DOUBLE_EQ(f.Foam({0, 0}), 0.0) << "a hull at rest made foam";
}

//////////////////////////////////////////////////
// A hull narrower than the cells holds its volume down too, whatever it is
// between them, and does not pulse as it crosses them.
TEST(WakeField, ANarrowHullHoldsItsVolumeWhereverItIs)
{
  WakeSettings s;
  for (double offset : {0.0, 0.03, 0.075, 0.11})
  {
    WakeField f(s);
    f.Centre({0, 0});
    HullAt h;
    h.length = 1.2;
    h.beam = 0.1;
    h.draft = 0.08;
    h.centre.Set(offset, offset);
    f.Step({h});
    double volume = 0.0;
    for (double x = -1.0; x <= 1.0; x += s.cell)
    {
      for (double y = -1.0; y <= 1.0; y += s.cell)
        volume -= f.Rest({x + s.cell / 2, y + s.cell / 2}) * s.cell * s.cell;
    }
    EXPECT_NEAR(volume, 0.2335 * 1.2 * 0.1 * 0.08, 1e-3 * volume)
        << "offset " << offset;
  }
}

//////////////////////////////////////////////////
// The Kelvin wedge: a hull under way leaves waves inside a 19.5 degree half
// angle whatever its speed (a wave equation without the deep water
// dispersion would leave a Mach cone, narrower the faster it goes), and
// transverse waves 2 pi U^2 / g long behind it.
TEST(WakeField, AHullUnderWayLeavesTheKelvinWedge)
{
  std::vector<double> angles;
  // A window of 77 m, so the wedge has room to form well behind the hull
  WakeSettings wide;
  wide.cells = 512;
  for (double speed : {1.2, 1.6})
  {
    Voyage run(wide);
    run.field.Centre({0, 0});
    run.hull.length = 1.2;
    run.hull.beam = 0.6;
    run.hull.draft = 0.1;
    run.hull.centre.Set(-36.0, 0.0);
    // To 30 m: 5 s of ramp at half speed, then the rest
    run.To(5.0 + (66.0 - 2.5 * speed) / speed, speed);
    ASSERT_GT(run.hull.centre.X(), 29.0);
    const double angle = WedgeAngle(run.field, run.hull, speed);
    std::cout << speed << " m/s: half angle " << angle << " degrees\n";
    EXPECT_NEAR(angle, 19.47, 2.0) << speed << " m/s";
    angles.push_back(angle);

    // The crests behind it, along its track
    const double lambda = 2.0 * kPi * speed * speed / kG;
    std::vector<double> crests;
    const double c = run.field.Settings().cell / 8;
    double before = 0, now = run.field.Height({run.hull.centre.X() - 1.5, 0});
    for (double back = 1.5 + c; back < 8.0 * lambda; back += c)
    {
      const double next = run.field.Height({run.hull.centre.X() - back, 0});
      if (now > before && now > next && now > 0.002)
        crests.push_back(back - c);
      before = now;
      now = next;
    }
    ASSERT_GE(crests.size(), 4u);
    const double measured =
        (crests.back() - crests.front()) / (crests.size() - 1);
    std::cout << speed << " m/s: wavelength " << measured << " m, "
              << lambda << " in theory\n";
    EXPECT_NEAR(measured, lambda, 0.02 * lambda) << speed << " m/s";
  }
  EXPECT_NEAR(angles[0], angles[1], 1.5) << "the wedge's angle changes with "
                                            "the speed";
}

//////////////////////////////////////////////////
// What reaches the window's edge is absorbed there: it does not come back
// in on the other side. The same start in a window four times larger, where
// nothing reaches an edge, is the reference.
TEST(WakeField, NothingWrapsAroundTheWindow)
{
  WakeSettings s;
  WakeSettings big = s;
  big.cells = 2 * s.cells;
  WakeField small(s), large(big);
  small.Centre({0, 0});
  large.Centre({0, 0});
  // A hull dropped on the water at once near the west edge rings
  HullAt h;
  h.length = 1.2;
  h.beam = 0.6;
  h.draft = 0.1;
  h.centre.Set(-small.Side() / 2 + 6.0, 0.0);
  for (int i = 0; i < 30 * 12; ++i)
  {
    small.Step({h});
    large.Step({h});
  }
  // East of the hull, away from the small window's sponge
  const double x0 = h.centre.X() + 6.0;
  const double x1 = small.Side() / 2 - 5.0;
  double most = 0.0, differ = 0.0;
  for (double x = x0; x <= x1; x += s.cell)
  {
    for (double y = -10; y <= 10; y += s.cell)
    {
      most = std::max(most, std::abs(large.Height({x, y})));
      differ = std::max(differ,
          std::abs(small.Height({x, y}) - large.Height({x, y})));
    }
  }
  std::cout << "ring " << most << " m, difference " << differ << " m\n";
  ASSERT_GT(most, 1e-4);
  // 52 % without the sponge
  EXPECT_LT(differ, 0.1 * most) << "waves came back in through the edge";
}

//////////////////////////////////////////////////
// Moving the window keeps the field where it is in the world; what comes in
// is still water; a move of its size clears it.
TEST(WakeField, MovingTheWindowKeepsTheWaves)
{
  Voyage run;
  run.field.Centre({0, 0});
  run.hull.length = 1.2;
  run.hull.beam = 0.6;
  run.hull.draft = 0.1;
  run.hull.centre.Set(-8.0, 0.0);
  run.To(10.0, 1.5);
  std::vector<std::pair<math::Vector2d, double>> before;
  for (double x = -16; x <= 16; x += 0.7)
  {
    for (double y = -16; y <= 16; y += 0.7)
      before.emplace_back(math::Vector2d(x, y), run.field.Height({x, y}));
  }
  const math::Vector2d o0 = run.field.Origin();
  run.field.Centre({4.0, -2.5});
  const math::Vector2d o1 = run.field.Origin();
  // floor(4 / 0.15) = 26 cells, floor(-2.5 / 0.15) = -17
  EXPECT_NEAR((o1 - o0).X(), 3.9, 1e-9) << "not by whole cells";
  EXPECT_NEAR((o1 - o0).Y(), -2.55, 1e-9);
  const double side = run.field.Side();
  int kept = 0;
  for (const auto &[p, h] : before)
  {
    const bool inside = p.X() >= o1.X() + 0.15 && p.X() < o1.X() + side - 0.15 &&
                        p.Y() >= o1.Y() + 0.15 && p.Y() < o1.Y() + side - 0.15;
    if (!inside)
      continue;
    EXPECT_FLOAT_EQ(run.field.Height(p), h) << p;
    ++kept;
  }
  EXPECT_GT(kept, 1500);
  // The strip that came in on the east is still
  EXPECT_EQ(Most(run.field, o0.X() + side + 0.1, o1.X() + side - 0.1,
                 o1.Y() + 1, o1.Y() + side - 1), 0.0);
  EXPECT_DOUBLE_EQ(run.field.Height({o1.X() - 1.0, 0.0}), 0.0)
      << "outside the window";

  run.field.Centre({500.0, 0.0});
  EXPECT_EQ(Most(run.field, 500 - 15, 500 + 15, -15, 15), 0.0)
      << "a jump kept waves";
}

//////////////////////////////////////////////////
// A fast hull whitens the water along its sides and behind it; a slow one
// does not; foam fades to 1/e in its time.
TEST(WakeField, FastHullsLeaveFoamThatFades)
{
  for (const double speed : {1.0, 0.4})
  {
    Voyage run;
    run.field.Centre({0, 0});
    run.hull.length = 1.2;
    run.hull.beam = 0.15;
    run.hull.draft = 0.05;
    run.hull.centre.Set(-10.0, 0.0);
    run.To(12.0, speed);
    const double behind = run.field.Foam({run.hull.centre.X() - 1.0, 0.0});
    const double ahead = run.field.Foam({run.hull.centre.X() + 1.5, 0.0});
    std::cout << speed << " m/s: foam " << behind << " behind, " << ahead
              << " ahead\n";
    if (speed > run.field.Settings().foamSpeed)
    {
      EXPECT_GT(behind, 0.3);
      EXPECT_LT(ahead, 0.01);
    }
    else
    {
      EXPECT_LT(behind, 0.01) << "a slow hull made foam";
    }
  }

  // Fading: the hull gone, nothing breaks, all the foam together goes as
  // exp(-t / T) (spreading moves it, and keeps it)
  Voyage run;
  run.field.Centre({0, 0});
  run.hull.length = 1.2;
  run.hull.beam = 0.15;
  run.hull.draft = 0.05;
  run.hull.centre.Set(-10.0, 0.0);
  run.To(12.0, 1.0);
  const auto &s = run.field.Settings();
  const auto total = [&run, &s]
  {
    double sum = 0.0;
    const math::Vector2d o = run.field.Origin();
    for (int i = 0; i < s.cells; ++i)
    {
      for (int j = 0; j < s.cells; ++j)
      {
        sum += run.field.Foam(o + math::Vector2d((i + 0.5) * s.cell,
                                                 (j + 0.5) * s.cell));
      }
    }
    return sum;
  };
  const double before = total();
  ASSERT_GT(before, 10.0);
  const int steps = static_cast<int>(std::round(s.foamTime / s.step));
  for (int i = 0; i < steps; ++i)
    run.field.Step({});
  EXPECT_NEAR(total() / before, std::exp(-steps * s.step / s.foamTime),
              0.005);
}

//////////////////////////////////////////////////
// A trail of foam widens as it ages: across it, its variance grows by
// 2 D t.
TEST(WakeField, FoamSpreads)
{
  Voyage run;
  run.field.Centre({0, 0});
  run.hull.length = 1.2;
  run.hull.beam = 0.15;
  run.hull.draft = 0.05;
  run.hull.centre.Set(-10.0, 0.0);
  run.To(12.0, 1.0);
  const auto &s = run.field.Settings();
  const double x = run.hull.centre.X() - 4.0;
  const auto variance = [&run, &s, x]
  {
    double m0 = 0.0, m2 = 0.0;
    for (int j = -40; j < 40; ++j)
    {
      const double y = (j + 0.5) * s.cell;
      const double f = run.field.Foam({x, y});
      m0 += f;
      m2 += f * y * y;
    }
    return m2 / m0;
  };
  const double before = variance();
  for (int i = 0; i < 300; ++i)
    run.field.Step({});
  const double grown = variance() - before;
  std::cout << "variance across the trail grew by " << grown << " m^2\n";
  EXPECT_NEAR(grown, 2.0 * s.foamSpread * 300 * s.step, 0.1 * grown);
}

//////////////////////////////////////////////////
// Right behind the stern, past the ring along the hull, the wash whitens
// the water as wide as the hull; and the faster the hull, the whiter,
// all of it from three times the foam's speed.
TEST(WakeField, TheWashBehindTheSternWhitensWithSpeed)
{
  std::vector<double> behind;
  for (const double speed : {0.75, 1.5, 2.5})
  {
    Voyage run;
    run.field.Centre({0, 0});
    run.hull.length = 1.2;
    run.hull.beam = 0.6;
    run.hull.draft = 0.05;
    run.hull.centre.Set(-10.0, 0.0);
    run.To(10.0, speed);
    // Half a length behind the stern, where the ring around the hull
    // whitens nothing
    behind.push_back(run.field.Foam({run.hull.centre.X() - 1.2, 0.0}));
    std::cout << speed << " m/s: foam " << behind.back()
              << " half a length behind the stern\n";
  }
  EXPECT_GT(behind[1], 0.3) << "no wash behind the stern";
  EXPECT_LT(behind[0], 0.6 * behind[1]) << "as white at 0.75 m/s as at 1.5";
  EXPECT_NEAR(behind[2], behind[1], 0.15)
      << "whiter past three times the foam's speed";
}

//////////////////////////////////////////////////
// The white water builds aft: beside the bow, where only the hull's front
// has passed, there is less of it than the same distance out behind the
// stern.
TEST(WakeField, WhiteWaterBuildsAft)
{
  Voyage run;
  run.field.Centre({0, 0});
  run.hull.length = 1.2;
  run.hull.beam = 0.15;
  run.hull.draft = 0.05;
  run.hull.centre.Set(-10.0, 0.0);
  run.To(12.0, 1.0);
  const double x = run.hull.centre.X();
  // The ring is at the ellipse: half a beam out beside the bow, half a
  // length behind the stern's centre
  const double bow = run.field.Foam({x + 0.4, 0.075});
  const double aft = run.field.Foam({x - 0.6, 0.0});
  std::cout << "foam beside the bow " << bow << ", at the stern " << aft
            << "\n";
  EXPECT_LT(bow, 0.6 * aft);
}

//////////////////////////////////////////////////
// Waves steep enough break into foam; gentle ones do not.
TEST(WakeField, SteepWavesBreak)
{
  // A big blunt hull at its hump speed makes waves that break
  Voyage steep;
  steep.field.Centre({0, 0});
  steep.hull.length = 2.0;
  steep.hull.beam = 1.0;
  steep.hull.draft = 0.3;
  steep.hull.centre.Set(-12.0, 0.0);
  steep.To(12.0, 1.8);
  // Beside its track, out of reach of its own white water
  double side = 0.0;
  for (double x = -8; x < steep.hull.centre.X() - 2; x += 0.1)
    side = std::max(side, steep.field.Foam({x, 2.0}));
  EXPECT_GT(side, 0.05) << "steep waves did not break";

  Voyage gentle;
  gentle.field.Centre({0, 0});
  gentle.hull.length = 1.2;
  gentle.hull.beam = 0.15;
  gentle.hull.draft = 0.03;
  gentle.hull.centre.Set(-12.0, 0.0);
  gentle.To(12.0, 1.8);
  side = 0.0;
  for (double x = -8; x < gentle.hull.centre.X() - 2; x += 0.1)
    side = std::max(side, gentle.field.Foam({x, 2.0}));
  EXPECT_LT(side, 0.001) << "gentle waves broke";
}

//////////////////////////////////////////////////
// A hull at rest long enough leaves nothing to step; one that moves does.
TEST(WakeField, QuietOnceNothingMoves)
{
  WakeField f;
  EXPECT_TRUE(f.Quiet());
  f.Centre({0, 0});
  HullAt h;
  h.length = 1.2;
  h.beam = 0.6;
  h.draft = 0.1;
  h.centre.Set(0.075, 0.075);
  h.velocity.Set(0.15, 0);
  for (int i = 0; i < 30; ++i)
  {
    h.centre.X() += 0.15 / 30;
    f.Step({h});
  }
  EXPECT_FALSE(f.Quiet());
  h.velocity.Set(0, 0);
  int steps = 0;
  while (!f.Quiet() && steps < 30 * 120)
  {
    f.Step({h});
    ++steps;
  }
  std::cout << "quiet after " << steps * f.Settings().step << " s\n";
  EXPECT_TRUE(f.Quiet());
  // The hull moved a whole cell: at a cell's centre again
  EXPECT_NEAR(f.Height(h.centre), -0.1, 0.002);
  f.Clear();
  EXPECT_TRUE(f.Quiet());
  EXPECT_DOUBLE_EQ(f.Height(h.centre), 0.0);
}

//////////////////////////////////////////////////
// The packed field, as a texture reads it: cell (I mod N, J mod N), the
// height, its slopes and the foam.
TEST(WakeField, PackedAsATextureReadsIt)
{
  Voyage run;
  run.field.Centre({3.0, -2.0});
  run.hull.length = 1.2;
  run.hull.beam = 0.6;
  run.hull.draft = 0.1;
  run.hull.centre.Set(-4.0, -2.0);
  run.To(8.0, 1.2);
  const auto &s = run.field.Settings();
  const int n = s.cells;
  std::vector<float> packed(4 * n * n);
  run.field.Pack(packed.data());
  int checked = 0;
  for (double x = -10.0; x <= 10.0; x += 1.3)
  {
    for (double y = -12.0; y <= 8.0; y += 1.1)
    {
      const auto ci = static_cast<std::int64_t>(std::floor(x / s.cell));
      const auto cj = static_cast<std::int64_t>(std::floor(y / s.cell));
      const int i = static_cast<int>(((ci % n) + n) % n);
      const int j = static_cast<int>(((cj % n) + n) % n);
      const float *texel = &packed[4 * (i + j * n)];
      const math::Vector2d centre((ci + 0.5) * s.cell, (cj + 0.5) * s.cell);
      EXPECT_NEAR(texel[0], run.field.Height(centre), 1e-6);
      EXPECT_NEAR(texel[3], run.field.Foam(centre), 1e-6);
      const math::Vector2d slope = run.field.Slope(centre);
      // The packed slope is a central difference over two cells, the
      // field's over one: close where the waves are smooth
      EXPECT_NEAR(texel[1], slope.X(), 0.02 + 0.2 * std::abs(slope.X()));
      EXPECT_NEAR(texel[2], slope.Y(), 0.02 + 0.2 * std::abs(slope.Y()));
      ++checked;
    }
  }
  EXPECT_GT(checked, 200);
}

//////////////////////////////////////////////////
// Fed at 30 Hz, at 120 Hz or unevenly, the same vehicle along the same path
// leaves the same wake: the steps are fixed and the vehicle is placed
// between updates.
TEST(Wakes, TheSameWakeHoweverOftenFed)
{
  std::vector<Wakes> runs;
  runs.emplace_back();
  runs.emplace_back();
  runs.emplace_back();
  const std::vector<std::vector<double>> times = [] {
    std::vector<std::vector<double>> t(3);
    for (double x = 0; x <= 12.0 + 1e-9; x += 1.0 / 30) t[0].push_back(x);
    for (double x = 0; x <= 12.0 + 1e-9; x += 1.0 / 120) t[1].push_back(x);
    double x = 0;
    for (int i = 0; x <= 12.0; ++i)
    {
      t[2].push_back(x);
      x += (i % 3 == 0) ? 0.071 : 0.013;
    }
    t[2].push_back(12.0);
    return t;
  }();
  for (std::size_t r = 0; r < runs.size(); ++r)
  {
    for (const double t : times[r])
    {
      // 1.3 m/s along a gentle curve: a straight line between updates is
      // where the vehicle is, so feed a straight line
      runs[r].Update(t, {{7u, Boat(-10.0 + 1.3 * t, 0.5 * t, 0.0, 0.3)}},
                     {0, 0, 5});
    }
  }
  const WakeField *a = runs[0].Field(7u);
  const WakeField *b = runs[1].Field(7u);
  const WakeField *c = runs[2].Field(7u);
  ASSERT_NE(a, nullptr);
  ASSERT_NE(b, nullptr);
  ASSERT_NE(c, nullptr);
  EXPECT_EQ(a->Steps(), b->Steps());
  EXPECT_EQ(a->Steps(), c->Steps());
  // Inside the window, away from its edge: a window centred on a cell's
  // boundary may move a step earlier in one run than in another, which
  // changes only the sponge
  const math::Vector2d o = a->Origin() + math::Vector2d(4, 4);
  const double side = a->Side() - 8;
  double most = 0.0, ab = 0.0, ac = 0.0;
  for (double x = o.X(); x <= o.X() + side; x += 0.37)
  {
    for (double y = o.Y(); y <= o.Y() + side; y += 0.37)
    {
      most = std::max(most, std::abs(a->Height({x, y})));
      ab = std::max(ab, std::abs(a->Height({x, y}) - b->Height({x, y})));
      ac = std::max(ac, std::abs(a->Height({x, y}) - c->Height({x, y})));
    }
  }
  ASSERT_GT(most, 0.01);
  EXPECT_LT(ab, 1e-4 * most);
  EXPECT_LT(ac, 1e-4 * most);
  EXPECT_NEAR(runs[0].Velocity(7u).X(), 1.3, 1e-9);
  EXPECT_NEAR(runs[0].Velocity(7u).Y(), 0.5, 1e-9);
}

//////////////////////////////////////////////////
// A simulation stepped a frame at a time holds a vehicle's pose for several
// updates and then moves it at once. The wake is the one it leaves fed
// smoothly: its velocity is its motion from step to step, not between two
// updates, which is either nothing or a burst, and its field does not jump
// back and forth with it, losing its tail.
TEST(Wakes, APoseHeldThenMovedLeavesTheSameWake)
{
  Wakes smooth, held;
  const double speed = 2.0;
  for (int i = 0; i <= 30 * 14; ++i)
  {
    const double t = i / 30.0;
    smooth.Update(t, {{1u, Boat(-14.0 + speed * t, 0)}}, {0, 0, 0});
  }
  // 240 updates a second, the pose moved every eighth, as a frame's steps
  for (int i = 0; i <= 240 * 14; ++i)
  {
    const double t = i / 240.0;
    const double x = -14.0 + speed * std::floor(i / 8) / 30.0;
    held.Update(t, {{1u, Boat(x, 0)}}, {0, 0, 0});
    if (i > 240 * 2 && i % 8 != 0)
    {
      ASSERT_NEAR(held.Velocity(1u).X(), speed, 0.3) << "at " << t << " s";
    }
  }
  // A worker that takes only the latest pose skips some updates: its
  // vehicle's velocity, smoothed, still holds
  Wakes skipping;
  for (int i = 0; i <= 240 * 14; ++i)
  {
    if ((i * 7) % 5 >= 2)
      continue;
    const double t = i / 240.0;
    const double x = -14.0 + speed * std::floor(i / 8) / 30.0;
    skipping.Update(t, {{1u, Boat(x, 0)}}, {0, 0, 0});
    if (i > 240 * 2)
    {
      ASSERT_NEAR(skipping.Velocity(1u).X(), speed, 0.3) << "at " << t << " s";
    }
  }
  const WakeField *a = smooth.Field(1u);
  const WakeField *b = held.Field(1u);
  EXPECT_NEAR((b->Origin() - a->Origin()).Length(), 0.0, 0.31);
  // Far behind the boat too, where a field jumping back and forth would
  // have lost it
  double most = 0.0, differ = 0.0;
  for (double back = 1.0; back < 13.0; back += 0.11)
  {
    for (double y = -4.0; y <= 4.0; y += 0.13)
    {
      const math::Vector2d p(-14.0 + speed * 14.0 - back, y);
      most = std::max(most, std::abs(a->Height(p)));
      differ = std::max(differ, std::abs(a->Height(p) - b->Height(p)));
    }
  }
  ASSERT_GT(most, 0.01);
  EXPECT_LT(differ, 0.1 * most);
  EXPECT_NEAR(b->Foam({-14.0 + speed * 14.0 - 8.0, 0.0}),
              a->Foam({-14.0 + speed * 14.0 - 8.0, 0.0}), 0.1);
}

//////////////////////////////////////////////////
// Time standing still steps nothing; going back clears; a long gap steps a
// second at most; a vehicle gone is forgotten.
TEST(Wakes, PauseResetAndGaps)
{
  Wakes w;
  w.Update(0.0, {{1u, Boat(0, 0)}}, {0, 0, 0});
  ASSERT_NE(w.Field(1u), nullptr);
  EXPECT_EQ(w.Field(1u)->Steps(), 0) << "the first update stepped";
  w.Update(1.0, {{1u, Boat(1, 0)}}, {0, 0, 0});
  EXPECT_EQ(w.Field(1u)->Steps(), 30);
  EXPECT_NEAR(w.Time(), 1.0, 1e-9);
  w.Update(1.0, {{1u, Boat(1, 0)}}, {0, 0, 0});
  EXPECT_EQ(w.Field(1u)->Steps(), 30) << "a pause stepped";

  w.Update(0.5, {{1u, Boat(1, 0)}}, {0, 0, 0});
  ASSERT_NE(w.Field(1u), nullptr);
  EXPECT_EQ(w.Field(1u)->Steps(), 0) << "going back did not start again";
  EXPECT_DOUBLE_EQ(w.Field(1u)->Height({1, 0}), 0.0);

  w.Update(100.5, {{1u, Boat(1, 0)}}, {0, 0, 0});
  EXPECT_LE(w.Field(1u)->Steps(), 30) << "a long gap stepped it all";
  EXPECT_NEAR(w.Time(), 100.5, 1e-6);

  w.Update(101.0, {}, {0, 0, 0});
  EXPECT_EQ(w.Field(1u), nullptr);
  EXPECT_EQ(w.Trail(1u), nullptr);
  EXPECT_TRUE(w.WithFields().empty());
}

//////////////////////////////////////////////////
// Fields go to the vehicles nearest the focus; the others have none.
TEST(Wakes, FieldsGoToTheNearest)
{
  Wakes w(WakeSettings(), 2);
  std::map<std::uint64_t, Wakes::Source> s{
      {1u, Boat(50, 0)}, {2u, Boat(10, 0)}, {3u, Boat(-30, 0)},
      {4u, Boat(5, 0)}};
  w.Update(0.0, s, {0, 0, 0});
  EXPECT_EQ(w.WithFields(), (std::vector<std::uint64_t>{4u, 2u}));
  EXPECT_EQ(w.Field(1u), nullptr);
  EXPECT_EQ(w.Field(3u), nullptr);
  ASSERT_NE(w.Trail(1u), nullptr) << "a vehicle without a field has a trail";
  w.Update(0.1, s, {-40, 0, 0});
  EXPECT_EQ(w.WithFields(), (std::vector<std::uint64_t>{3u, 4u}));
  EXPECT_EQ(w.Field(2u), nullptr);
}

//////////////////////////////////////////////////
// A hull far above or below the surface presses on nothing; one at it comes
// to the water over a second; what one vehicle feels leaves its own out.
TEST(Wakes, OnlyHullsAtTheSurfacePress)
{
  Wakes w;
  // 2 m above a flat sea, a still hull
  for (int i = 0; i <= 60; ++i)
    w.Update(i / 30.0, {{1u, Boat(0, 0, 2.0)}}, {0, 0, 0});
  EXPECT_DOUBLE_EQ(w.Field(1u)->Height({0, 0}), 0.0) << "a hull in the air";

  // The same with the sea's surface up at 2 m: half a second in, it presses
  // half its draft
  Wakes up;
  const Wakes::Surface high = [](double, double) { return 2.0; };
  const math::Vector2d c(0.075, 0.075);
  for (int i = 0; i <= 15; ++i)
    up.Update(i / 30.0, {{1u, Boat(c.X(), c.Y(), 2.0)}}, {0, 0, 0}, high);
  EXPECT_NEAR(up.Field(1u)->Rest(c), -0.05, 0.001)
      << "not half its draft half a second in";
  for (int i = 16; i <= 30 * 40; ++i)
    up.Update(i / 30.0, {{1u, Boat(c.X(), c.Y(), 2.0)}}, {0, 0, 0}, high);
  EXPECT_NEAR(up.Field(1u)->Height(c), -0.1, 0.002);

  // Two vehicles: each feels the other's, not its own
  Wakes two;
  for (int i = 0; i <= 30 * 3; ++i)
  {
    two.Update(i / 30.0, {{1u, Boat(0, 0)}, {2u, Boat(3, 0)}}, {0, 0, 0});
  }
  const double own = two.Field(1u)->Height({0, 0});
  const double other = two.Field(2u)->Height({0, 0});
  EXPECT_LT(own, -0.05);
  EXPECT_NEAR(two.Height({0, 0}, 1u), other, 1e-12);
  EXPECT_NEAR(two.Height({0, 0}, 2u), own, 1e-12);
  EXPECT_NEAR(two.Height({0, 0}, 99u), own + other, 1e-12);
}

//////////////////////////////////////////////////
// A vehicle going faster than the foam's speed writes down where it went
// every half second, the last 64; a slow one does not; a jump starts again.
TEST(Wakes, TheTrail)
{
  Wakes w;
  double t = 0.0;
  for (; t <= 40.0; t += 1.0 / 30)
    w.Update(t, {{1u, Boat(2.0 * t, 0)}}, {0, 0, 0});
  const auto *trail = w.Trail(1u);
  ASSERT_NE(trail, nullptr);
  EXPECT_EQ(trail->size(), Wakes::kTrailPoints);
  EXPECT_NEAR(trail->back().time - trail->front().time,
              (Wakes::kTrailPoints - 1) * Wakes::kTrailPeriod, 1e-6);
  EXPECT_NEAR(trail->back().speed, 2.0, 1e-6);
  EXPECT_NEAR(trail->back().width, 0.6, 1e-9);
  EXPECT_NEAR(trail->back().position.X(), 2.0 * trail->back().time, 0.01);
  // Its field is centred 3 s of travel ahead of it, the wake behind it
  const WakeField *f = w.Field(1u);
  ASSERT_NE(f, nullptr);
  const double boat = 2.0 * w.Time();
  EXPECT_NEAR(f->Origin().X() + f->Side() / 2 - boat, 6.0, 0.16);
  EXPECT_NEAR(f->Origin().Y() + f->Side() / 2, 0.0, 0.16);

  // Slow: nothing more, once its speed, smoothed over 0.3 s, has come down
  double s = t;
  for (; s <= t + 1.0; s += 1.0 / 30)
    w.Update(s, {{1u, Boat(80.0 + 0.1 * (s - t), 0)}}, {0, 0, 0});
  const std::size_t before = trail->size();
  const double last = trail->back().time;
  EXPECT_LT(last, t + 0.6);
  for (; s <= t + 5.0; s += 1.0 / 30)
    w.Update(s, {{1u, Boat(80.0 + 0.1 * (s - t), 0)}}, {0, 0, 0});
  EXPECT_EQ(trail->size(), before);
  EXPECT_DOUBLE_EQ(trail->back().time, last);

  // A jump of 15 m in a tenth of a second: no wake along it
  w.Update(t + 5.1, {{1u, Boat(95, 0)}}, {0, 0, 0});
  EXPECT_TRUE(w.Trail(1u)->empty());
  for (const double x : {84.0, 87.0, 90.0})
  {
    // A streak would be centimetres deep; the hull's own start reaches
    // everywhere at once, by micrometres
    EXPECT_LT(std::abs(w.Field(1u)->Height({x, 0})), 1e-5) << x;
    EXPECT_DOUBLE_EQ(w.Field(1u)->Foam({x, 0}), 0.0) << x;
  }
}

//////////////////////////////////////////////////
// A vehicle that stops leaves its foam to fade away: the field goes quiet
// only once it has, so it does not freeze on the water.
TEST(Wakes, AStoppedVehiclesFoamFadesAway)
{
  Wakes w;
  double t = 0.0;
  for (; t < 12.0; t += 1.0 / 30)
    w.Update(t, {{1u, Boat(-12.0 + 2.0 * t, 0)}}, {0, 0, 0});
  const math::Vector2d track(4.0, 0.0);
  const double before = w.Field(1u)->Foam(track);
  ASSERT_GT(before, 0.2);
  for (const double stop = t; t < stop + 150.0; t += 1.0 / 30)
    w.Update(t, {{1u, Boat(-12.0 + 2.0 * stop, 0)}}, {0, 0, 0});
  EXPECT_LT(w.Field(1u)->Foam(track), 2e-3)
      << "the foam froze when the waves died";
}

//////////////////////////////////////////////////
// A vehicle that has stopped and whose waves have died costs nothing.
TEST(Wakes, AStillVehicleIsNotStepped)
{
  Wakes w;
  double t = 0.0;
  for (; t < 60.0; t += 1.0 / 30)
    w.Update(t, {{1u, Boat(0.075, 0.075)}}, {0, 0, 0});
  const long steps = w.Field(1u)->Steps();
  for (; t < 70.0; t += 1.0 / 30)
    w.Update(t, {{1u, Boat(0.075, 0.075)}}, {0, 0, 0});
  EXPECT_EQ(w.Field(1u)->Steps(), steps) << "a still vehicle was stepped";
  EXPECT_NEAR(w.Field(1u)->Height({0.075, 0.075}), -0.1, 0.002);
  // It moves: stepped again
  w.Update(t, {{1u, Boat(0.125, 0.075)}}, {0, 0, 0});
  EXPECT_GT(w.Field(1u)->Steps(), steps);
}

//////////////////////////////////////////////////
// Calibrated by the weight: the hollows hold the vehicle's weight, every
// hull as deep, as the water under the hull holds it at rest; on the
// water, the hollow a field settles to holds it too.
TEST(WakeSourceData, TheHollowsHoldTheWeight)
{
  WakeSourceData d;
  Hull a;
  a.length = 1.2;
  a.beam = 0.18;
  Hull b = a;
  b.pose.Pos().Y() = 0.72;
  b.length = 1.0;
  d.hulls = {a, b};
  ASSERT_TRUE(d.Carry(16.96, 1025.0));
  EXPECT_DOUBLE_EQ(d.hulls[0].draft, d.hulls[1].draft);
  double held = 0.0;
  for (const auto &h : d.hulls)
    held += 1025.0 * kHollowVolume * h.length * h.beam * h.draft;
  EXPECT_NEAR(held, 16.96, 1e-9);

  const WakeSourceData before = d;
  EXPECT_FALSE(d.Carry(0.0, 1025.0));
  EXPECT_FALSE(d.Carry(10.0, -1.0));
  EXPECT_FALSE(d.Carry(std::nan(""), 1025.0));
  EXPECT_EQ(d, before);
  EXPECT_FALSE(WakeSourceData().Carry(10.0, 1025.0));

  // On the water: the rest a field holds down, over the hull, by the water
  WakeSettings s;
  WakeField f(s);
  f.Centre({0, 0});
  HullAt h;
  h.length = d.hulls[0].length;
  h.beam = d.hulls[0].beam;
  h.draft = d.hulls[0].draft;
  f.Step({h});
  double volume = 0.0;
  for (double x = -1.0; x <= 1.0; x += s.cell)
  {
    for (double y = -1.0; y <= 1.0; y += s.cell)
      volume -= f.Rest({x + s.cell / 2, y + s.cell / 2}) * s.cell * s.cell;
  }
  EXPECT_NEAR(1025.0 * volume,
              16.96 * (1.2 * 0.18) / (1.2 * 0.18 + 1.0 * 0.18), 0.01);
}

//////////////////////////////////////////////////
// The wave resistance of a hull under way, the force of its pressure on
// the slope of the water under it, is Havelock's (1932) for a pressure
// moving on deep water,
//   R / (rho g) = k0^3 / (2 pi) Int |D^(k0 sec^2 t, t)|^2 sec^5 t dt,
// D^ the transform of the hollow, k0 = g / U^2: within 8 % at Froude
// numbers of 0.47 and 0.58, the slope taken spectrally. At 0.35 the cells
// are too coarse for the short waves of the hull's own size: 23 % short.
TEST(WakeField, TheWaveResistanceIsHavelocks)
{
  const double length = 1.2, beam = 0.6, depth = 0.1;
  for (const double speed : {1.6, 2.0})
  {
    const double k0 = kG / (speed * speed);
    double integral = 0.0;
    const int steps = 1000;
    const double h = 0.01;
    for (int it = 0; it < steps; ++it)
    {
      const double t = -kPi / 2 + (it + 0.5) * kPi / steps;
      const double sec = 1.0 / std::cos(t);
      const double k = k0 * sec * sec;
      if (k > 100.0)
        continue;
      std::complex<double> d = 0.0;
      for (double x = -length / 2; x <= length / 2; x += h)
      {
        for (double y = -beam / 2; y <= beam / 2; y += h)
        {
          const double r = std::hypot(2 * x / length, 2 * y / beam);
          if (r >= 1.0)
            continue;
          const double c = std::cos(0.5 * kPi * r);
          d += depth * c * c * h * h *
               std::polar(1.0, -k * (std::cos(t) * x + std::sin(t) * y));
        }
      }
      integral += std::norm(d) * std::pow(sec, 5) * kPi / steps;
    }
    const double havelock = k0 * k0 * k0 / (2 * kPi) * integral;

    WakeSettings s;
    s.cells = 512;
    Voyage run(s);
    run.field.Centre({0, 0});
    run.hull.length = length;
    run.hull.beam = beam;
    run.hull.draft = depth;
    run.hull.centre.Set(-36.0, 0.0);
    const int n = s.cells;
    Fft2 fft(n);
    std::vector<float> height, re(n * n), im(n * n);
    double sum = 0.0;
    int samples = 0;
    for (double end = 5.0 + 35.0 / speed; end < 5.0 + 55.0 / speed;
         end += 2.0)
    {
      run.To(end, speed);
      // The slope east, spectrally, of the heights as stored: the window
      // is periodic, its edges still
      run.field.Heights(height);
      std::copy(height.begin(), height.end(), re.begin());
      std::fill(im.begin(), im.end(), 0.0f);
      fft.Run(re.data(), im.data(), false);
      // Left transposed: the first index is east's wavenumber
      for (int a = 0; a < n; ++a)
      {
        const double kx = 2 * kPi * (a < n / 2 ? a : a - n) / (n * s.cell);
        for (int b = 0; b < n; ++b)
        {
          const std::size_t p = static_cast<std::size_t>(a) * n + b;
          const float r0 = re[p];
          re[p] = static_cast<float>(-kx * im[p]);
          im[p] = static_cast<float>(kx * r0);
        }
      }
      fft.Run(re.data(), im.data(), true);
      const math::Vector2d o = run.field.Origin();
      double force = 0.0;
      for (int j = 0; j < n; ++j)
      {
        for (int i = 0; i < n; ++i)
        {
          const math::Vector2d c = o + math::Vector2d((i + 0.5) * s.cell,
                                                      (j + 0.5) * s.cell);
          const double rest = run.field.Rest(c);
          if (rest == 0.0)
            continue;
          const auto I = std::llround(c.X() / s.cell - 0.5);
          const auto J = std::llround(c.Y() / s.cell - 0.5);
          const std::size_t q =
              static_cast<std::size_t>(((J % n) + n) % n) * n +
              static_cast<std::size_t>(((I % n) + n) % n);
          force += -rest * re[q] / (static_cast<double>(n) * n) *
                   s.cell * s.cell;
        }
      }
      sum += force;
      ++samples;
    }
    const double solver = sum / samples;
    std::cout << speed << " m/s (Froude " << speed / std::sqrt(kG * length)
              << "): R / rho g " << solver << " m^3, Havelock's " << havelock
              << "\n";
    EXPECT_NEAR(solver / havelock, 1.0, 0.08) << speed << " m/s";
  }
}

//////////////////////////////////////////////////
// The heights the physics reads are the wakes', a copy: the same at every
// point, each vehicle leaving its own out, and unchanged as the wakes step
// on. A world's latest are shared by name within the process.
TEST(WakeHeights, AreTheWakesAndAreShared)
{
  Wakes w;
  for (int i = 0; i <= 30 * 8; ++i)
  {
    const double t = i / 30.0;
    w.Update(t, {{1u, Boat(-8.0 + 2.0 * t, 0)}, {2u, Boat(5.0, -6.0 + t)}},
             {0, 0, 0});
  }
  const WakeHeights h(w);
  EXPECT_DOUBLE_EQ(h.Time(), w.Time());
  EXPECT_EQ(h.Fields().size(), 2u);
  int points = 0;
  double most = 0.0;
  for (double x = -30.0; x <= 30.0; x += 0.73)
  {
    for (double y = -20.0; y <= 20.0; y += 0.61)
    {
      for (const std::uint64_t except : {0u, 1u, 2u})
      {
        // The same arithmetic on the same floats, the fields only added in
        // another order: up to the edge of each window and past it
        const double want = w.Height({x, y}, except);
        ASSERT_NEAR(h.Height({x, y}, except), want, 1e-12)
            << x << " " << y << " " << except;
        most = std::max(most, std::abs(want));
        ++points;
      }
    }
  }
  EXPECT_GT(most, 0.01);
  const double here = h.Height({2.0, 1.0}, 0);
  w.Update(8.5, {{1u, Boat(9.0, 0)}, {2u, Boat(5.0, 2.5)}}, {0, 0, 0});
  EXPECT_DOUBLE_EQ(h.Height({2.0, 1.0}, 0), here) << "not a copy";

  EXPECT_EQ(LatestWakeHeights("a"), nullptr);
  auto shared = std::make_shared<const WakeHeights>(w);
  PublishWakeHeights("a", shared);
  EXPECT_EQ(LatestWakeHeights("a"), shared);
  EXPECT_EQ(LatestWakeHeights("b"), nullptr);
  PublishWakeHeights("a", nullptr);
  EXPECT_EQ(LatestWakeHeights("a"), nullptr);
  EXPECT_DOUBLE_EQ(WakeHeights().Height({0, 0}, 0), 0.0);
}

//////////////////////////////////////////////////
// The hulls' text form, for the component; a bad read changes nothing.
TEST(WakeSourceData, TextForm)
{
  WakeSourceData d;
  Hull a;
  a.pose = math::Pose3d(0.1, -0.25, 0.02, 0, 0, 1.0 / 3.0);
  a.length = 1.2;
  a.beam = 1.0 / 7.0;
  a.draft = 0.08;
  Hull b = a;
  b.pose.Pos().Y() = 0.25;
  d.hulls = {a, b};
  std::stringstream text;
  text << d;
  WakeSourceData back;
  text >> back;
  EXPECT_TRUE(text);
  EXPECT_EQ(back, d);

  const std::string five = "5" + [] {
    std::string s;
    for (int i = 0; i < 5; ++i) s += " 0 0 0 0 1 1 1";
    return s;
  }();
  const std::vector<std::string> bads{
      five, "1 0 0 0 0 1 1", "1 0 0 0 0 1 -1 1", "1 0 0 0 0 0 1 1",
      "1 nan 0 0 0 1 1 1", "x", "-1"};
  for (const std::string &bad : bads)
  {
    std::stringstream in(bad);
    WakeSourceData kept = d;
    in >> kept;
    EXPECT_FALSE(in) << bad;
    EXPECT_EQ(kept, d) << "a bad read changed it: " << bad;
  }
  std::stringstream none("0");
  WakeSourceData empty = d;
  none >> empty;
  EXPECT_TRUE(none);
  EXPECT_TRUE(empty.hulls.empty());
}

//////////////////////////////////////////////////
// What a step costs, on this machine, for the README.
TEST(WakeField, Cost)
{
  Voyage run;
  run.field.Centre({0, 0});
  run.hull.length = 1.2;
  run.hull.beam = 0.6;
  run.hull.draft = 0.1;
  run.hull.centre.Set(-10.0, 0.0);
  run.To(1.0, 1.5);
  const auto start = std::chrono::steady_clock::now();
  run.To(11.0, 1.5);
  const double ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - start).count() / 300.0;
  std::cout << "a 256x256 step: " << ms << " ms\n";
  SUCCEED();
}
