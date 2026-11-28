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
// Sea water on the lens, without a world or a renderer: spray, a wave
// over the lens and the sheet it leaves, the salt a drop carries and
// leaves as a stain, the stains in the map, and the watcher that says
// when the sea reaches the lens.

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include "gz/sim/lens_drops/DropMap.hh"
#include "gz/sim/lens_drops/Drops.hh"
#include "gz/sim/lens_drops/Sea.hh"

using namespace gz::sim::lens_drops;

namespace
{
/// \brief Parameters with a drying time and no rain.
Params Dry(double _dryTime)
{
  Params p;
  p.dryTime = _dryTime;
  return p;
}

/// \brief The salt on a lens: in its drops and in its stains.
double Salt(const Drops &_drops)
{
  double sum = 0.0;
  for (const Drop &d : _drops.List())
    sum += d.salt;
  for (const Stain &s : _drops.Stains())
    sum += s.salt;
  return sum;
}

/// \brief One channel of a texel.
float Texel(const DropMap &_map, int _i, int _j, int _c)
{
  return _map.Data()[
      (static_cast<std::size_t>(_j) * _map.Width() + _i) * kMapChannels +
      static_cast<std::size_t>(_c)];
}
}  // namespace

//////////////////////////////////////////////////
// A splash throws as many drops as its amount says, each as salty as the
// water; an amount that is not one throws none; the same seed, the same
// splash.
TEST(Spray, ASplashOfSaltyDrops)
{
  Drops lens(11u, Dry(3600.0));
  EXPECT_EQ(lens.Splash(0.0), 0u);
  EXPECT_EQ(lens.Splash(-1.0), 0u);
  EXPECT_EQ(lens.Splash(std::nan("")), 0u);
  EXPECT_TRUE(lens.Clean());

  const std::uint64_t before = lens.Generation();
  EXPECT_EQ(lens.Splash(0.5), kSplashDrops / 2);
  EXPECT_NE(lens.Generation(), before);
  ASSERT_EQ(lens.List().size(), kSplashDrops / 2);
  for (const Drop &d : lens.List())
  {
    EXPECT_GE(d.radius, kMinRadius);
    EXPECT_LE(d.radius, kSprayRadius);
    EXPECT_DOUBLE_EQ(d.salt, d.radius * d.radius * d.radius);
    EXPECT_GE(d.x, 0.0);
    EXPECT_LE(d.x, 1.0);
  }
  // More than 1 is 1; half as salty, half the salt
  Drops full(11u, Dry(3600.0));
  EXPECT_EQ(full.Splash(7.0, 0.5), kSplashDrops);
  for (const Drop &d : full.List())
    EXPECT_DOUBLE_EQ(d.salt, 0.5 * d.radius * d.radius * d.radius);

  Drops again(11u, Dry(3600.0));
  again.Splash(0.5);
  ASSERT_EQ(again.List().size(), lens.List().size());
  for (std::size_t i = 0; i < lens.List().size(); ++i)
  {
    EXPECT_DOUBLE_EQ(again.List()[i].x, lens.List()[i].x);
    EXPECT_DOUBLE_EQ(again.List()[i].radius, lens.List()[i].radius);
  }
}

//////////////////////////////////////////////////
// A full lens takes no more spray, and never holds more than it can.
TEST(Spray, AFullLensTakesNoMore)
{
  Drops lens(3u, Dry(3600.0));
  for (int i = 0; i < 200; ++i)
  {
    lens.Splash(1.0);
    ASSERT_LE(lens.List().size(), kMaxDrops);
  }
  // Level, still air: small drops stay where they landed, and merging
  // alone does not empty a lens sprayed 200 times
  EXPECT_GT(lens.List().size(), kMaxDrops / 4);
}

//////////////////////////////////////////////////
// Salt is not made or lost while the drops slide, shed beads and merge on
// a lens tipped on its side; only a drop that leaves the image takes its
// salt with it.
TEST(Salt, KeptThroughSlidingAndMerging)
{
  Params p = Dry(3600.0);
  p.slideRadius = 0.005;
  Drops lens(5u, p);
  lens.Splash(1.0);
  const double before = Salt(lens);
  ASSERT_GT(before, 0.0);
  double left = before;
  std::size_t seen = lens.List().size();
  for (int i = 0; i < 600; ++i)
  {
    lens.Step(1.0 / 60.0);
    const double now = Salt(lens);
    // Never more salt than before; less only as drops slide out
    ASSERT_LE(now, left * (1.0 + 1e-12)) << "salt made at step " << i;
    left = now;
    seen = lens.List().size();
  }
  // Merging and shedding did happen: fewer or more drops than thrown
  EXPECT_NE(seen, kSplashDrops);
  // On a level lens nothing slides out, and all the salt is still there
  Environment flat;
  flat.gravityX = 0.0;
  flat.gravityY = 0.0;
  Drops level(5u, Dry(3600.0));
  level.SetEnvironment(flat);
  level.Splash(1.0);
  const double all = Salt(level);
  for (int i = 0; i < 600; ++i)
    level.Step(1.0 / 60.0);
  EXPECT_NEAR(Salt(level), all, 1e-12 * all);
}

//////////////////////////////////////////////////
// A salty drop that dries leaves its salt as a stain where it was, as wide
// as it was; fresh water leaves none; a drop that lands on a stain takes
// the salt up again.
TEST(Salt, ADriedDropLeavesAStainAndWaterTakesItUp)
{
  Environment flat;
  flat.gravityX = 0.0;
  flat.gravityY = 0.0;
  Drops lens(9u, Dry(2.0));
  lens.SetEnvironment(flat);
  // Fresh water first: dries to nothing
  ASSERT_TRUE(lens.Add(0.2, 0.2, 0.02));
  for (int i = 0; i < 200; ++i)
    lens.Step(1.0 / 60.0);
  EXPECT_TRUE(lens.Clean()) << "fresh water left something";

  lens.Splash(0.25);
  const std::vector<Drop> thrown = lens.List();
  const double salt = Salt(lens);
  ASSERT_FALSE(thrown.empty());
  for (int i = 0; i < 200; ++i)
    lens.Step(1.0 / 60.0);
  EXPECT_TRUE(lens.List().empty());
  EXPECT_FALSE(lens.Clean()) << "the stains are something on the lens";
  ASSERT_FALSE(lens.Stains().empty());
  EXPECT_NEAR(Salt(lens), salt, 1e-12 * salt) << "drying lost salt";
  EXPECT_LE(lens.Stains().size(), thrown.size());

  // A big fresh drop on the first stain takes it up, and those beside it
  const Stain first = lens.Stains().front();
  const std::size_t stains = lens.Stains().size();
  ASSERT_TRUE(lens.Add(first.x, first.y, 0.05));
  EXPECT_LT(lens.Stains().size(), stains);
  EXPECT_GE(lens.List().back().salt, first.salt);
  EXPECT_NEAR(Salt(lens), salt, 1e-12 * salt) << "taking up lost salt";

  // A wipe takes the stains too
  lens.Clear();
  EXPECT_TRUE(lens.Clean());
}

//////////////////////////////////////////////////
// Never more stains than the lens keeps, through an hour of spray that
// dries in a second.
TEST(Salt, NeverMoreStainsThanKept)
{
  Environment flat;
  flat.gravityX = 0.0;
  flat.gravityY = 0.0;
  Drops lens(2u, Dry(1.0));
  lens.SetEnvironment(flat);
  for (int i = 0; i < 3600; ++i)
  {
    lens.Splash(1.0);
    for (int k = 0; k < 6; ++k)
      lens.Step(1.0 / 6.0);
    ASSERT_LE(lens.Stains().size(), kMaxStains);
    ASSERT_LE(lens.List().size(), kMaxDrops);
  }
  EXPECT_EQ(lens.Stains().size(), kMaxStains);
}

//////////////////////////////////////////////////
// A wave over the lens takes everything off it, leaves a sheet that
// drains by its time constant whatever the step, and beads; the sheet
// alone makes the lens be drawn again no more than its levels.
TEST(Flood, AWaveLeavesASheetAndBeads)
{
  Drops lens(4u, Dry(3600.0));
  lens.Splash(1.0);
  for (int i = 0; i < 60; ++i)
    lens.Step(1.0 / 60.0);
  lens.Flood();
  EXPECT_DOUBLE_EQ(lens.Sheet(), 1.0);
  EXPECT_EQ(lens.List().size(), kFloodBeads);
  EXPECT_TRUE(lens.Trails().empty());
  EXPECT_TRUE(lens.Stains().empty());
  EXPECT_FALSE(lens.Clean());

  // The same 3 s in steps from 1 ms to 0.5 s: the same sheet
  double whole = 0.0;
  for (const double dt : {1.0 / 60.0, 1e-3, 4e-3, 0.1, 0.5})
  {
    Drops l(4u, Dry(3600.0));
    l.Flood();
    for (double t = 0.0; t < 3.0 - 1e-9; t += dt)
      l.Step(dt);
    if (whole == 0.0)
      whole = l.Sheet();
    EXPECT_NEAR(l.Sheet(), std::exp(-3.0 / kSheetDrain), 0.02) << dt;
    EXPECT_NEAR(l.Sheet(), whole, 0.02) << dt;
  }

  // The sheet alone, no beads kept (none is big enough): drawn again no
  // more than its levels while it drains, and then gone
  Params none = Dry(3600.0);
  none.minRadius = kMaxRadius;
  Drops bare(4u, none);
  bare.Flood();
  ASSERT_TRUE(bare.List().empty());
  std::uint64_t last = bare.Generation();
  int changes = 0;
  for (int i = 0; i < 10000; ++i)
  {
    bare.Step(1e-3);
    if (bare.Generation() != last)
    {
      ++changes;
      last = bare.Generation();
    }
  }
  EXPECT_DOUBLE_EQ(bare.Sheet(), 0.0) << "the sheet never drained";
  EXPECT_TRUE(bare.Clean());
  EXPECT_LE(changes, kSheetLevels + 1);
  EXPECT_GE(changes, kSheetLevels / 2);

  // A reset and a wipe take the sheet too
  lens.Clear();
  EXPECT_DOUBLE_EQ(lens.Sheet(), 0.0);
  lens.Flood();
  lens.Reset(4u);
  EXPECT_TRUE(lens.Clean());
}

//////////////////////////////////////////////////
// In the map a stain is salt in a plane of its own: a ring, thin in the
// middle, strongest near its rim, nothing past it; a stain of half the salt
// is half as strong; stains on one another stop at the thickest. The salt
// is drawn again only for other stains. The sheet lifts the film
// everywhere.
TEST(StainMap, ARingOfSalt)
{
  Params p;
  p.aspect = 1.0;
  p.focus = 1.0;
  DropMap map(200, 200);
  const auto salt = [&map](int _i, int _j)
  {
    return map.Salt()[static_cast<std::size_t>(_j) * map.Width() + _i] / 255.0;
  };
  EXPECT_EQ(map.SaltVersion(), 0u);
  map.Render({}, {}, {}, 0.0, p);
  EXPECT_EQ(map.SaltVersion(), 0u) << "a clean lens drew salt";

  Stain s;
  s.x = 0.5;
  s.y = 0.5;
  s.radius = 0.2;
  s.salt = kStainFull * s.radius * s.radius * s.radius;
  map.Render({}, {}, {s}, 0.0, p);
  EXPECT_EQ(map.SaltVersion(), 1u);
  // At 32.5 texels of 40, 0.8125 of the radius: the ring at its fullest
  // (to 0.4 %), the rest fading out at the rim as 1 - rho^8
  const double rho = 32.5 / 40.0;
  const double ring = (1.0 - kStainRim) * (1.0 - std::pow(rho, 8.0)) +
      kStainRim * 4.0 * ((rho - 0.6) / 0.4) * (1.0 - (rho - 0.6) / 0.4);
  EXPECT_NEAR(salt(100, 100), 1.0 - kStainRim, 0.02);
  EXPECT_NEAR(salt(100 + 32, 100), ring, 0.01);
  EXPECT_GT(salt(100 + 32, 100), 2.0 * salt(100, 100))
      << "no ring near the rim";
  EXPECT_DOUBLE_EQ(salt(100 + 45, 100), 0.0) << "past the rim";
  for (std::size_t k = 0; k < map.Data().size(); ++k)
    ASSERT_FLOAT_EQ(map.Data()[k], 0.0f) << "a stain is not water";

  // The same stains again: not drawn again
  map.Render({}, {}, {s}, 0.0, p);
  EXPECT_EQ(map.SaltVersion(), 1u);

  Stain half = s;
  half.salt *= 0.5;
  map.Render({}, {}, {half}, 0.0, p);
  EXPECT_EQ(map.SaltVersion(), 2u);
  EXPECT_NEAR(salt(100 + 32, 100), 0.5 * ring, 0.01);

  map.Render({}, {}, {s, s, s}, 0.0, p);
  EXPECT_DOUBLE_EQ(salt(100 + 32, 100), 1.0);

  // The sheet: a film over the whole lens; and the stains gone, clean
  map.Render({}, {}, {}, 0.4, p);
  EXPECT_NEAR(Texel(map, 3, 190, 1), 0.4, 1e-6);
  EXPECT_NEAR(Texel(map, 100, 100, 1), 0.4, 1e-6);
  EXPECT_DOUBLE_EQ(salt(100, 100), 0.0);
  EXPECT_EQ(map.SaltVersion(), 4u);
}

//////////////////////////////////////////////////
// The watcher's parameters made safe.
TEST(SeaWatch, ParametersMadeSafe)
{
  SeaParams p;
  p.sprayHeight = -1.0;
  p.spraySpeed = 0.0;
  p.salinity = 3.0;
  const SeaParams safe = Sanitize(p);
  EXPECT_DOUBLE_EQ(safe.sprayHeight, 0.0);
  EXPECT_DOUBLE_EQ(safe.spraySpeed, 0.1);
  EXPECT_DOUBLE_EQ(safe.salinity, 1.0);
  p.sprayHeight = std::nan("");
  p.spraySpeed = std::numeric_limits<double>::infinity();
  p.salinity = std::nan("");
  const SeaParams defaults;
  const SeaParams fixed = Sanitize(p);
  EXPECT_DOUBLE_EQ(fixed.sprayHeight, defaults.sprayHeight);
  EXPECT_DOUBLE_EQ(fixed.spraySpeed, defaults.spraySpeed);
  EXPECT_DOUBLE_EQ(fixed.salinity, defaults.salinity);
  EXPECT_FALSE(SeaWatch().Watching());
  p.sprayHeight = 0.5;
  EXPECT_TRUE(SeaWatch(p).Watching());
}

//////////////////////////////////////////////////
// A lens that goes under and comes out floods once, when it comes out;
// while it stays under or stays out, nothing.
TEST(SeaWatch, AWaveOverTheLensFloodsAsItComesOut)
{
  SeaParams p;
  p.sprayHeight = 0.5;
  p.spraySpeed = 20.0;   // No spray in this test
  SeaWatch watch(p);
  int floods = 0;
  // 0.5 Hz, 0.3 m: under for a part of each of 5 periods
  for (int i = 0; i < 10000; ++i)
  {
    const double t = i * 1e-3;
    const SeaEvent e =
        watch.Step(1e-3, 0.1 + 0.3 * std::sin(2.0 * M_PI * 0.5 * t));
    floods += e.flood ? 1 : 0;
    EXPECT_DOUBLE_EQ(e.splash, 0.0);
  }
  EXPECT_EQ(floods, 5);
  EXPECT_FALSE(watch.Under());
  // Held under: no flood until it is out
  for (int i = 0; i < 100; ++i)
    EXPECT_FALSE(watch.Step(1e-2, -0.2).flood);
  EXPECT_TRUE(watch.Under());
  EXPECT_TRUE(watch.Step(1e-2, 0.05).flood);
  EXPECT_FALSE(watch.Step(1e-2, 0.06).flood);
}

//////////////////////////////////////////////////
// Spray flies when the lens and the water close fast, near the water: by
// the square of the closing speed, to 1; not while they part, not out of
// reach of the water, and no more often than the pause.
TEST(SeaWatch, SprayByTheClosingSpeed)
{
  SeaParams p;
  p.sprayHeight = 0.5;
  p.spraySpeed = 2.0;
  const auto fall = [&p](double _from, double _speed, double _seconds)
  {
    SeaWatch watch(p);
    std::vector<double> splashes;
    for (double t = 0.0; t < _seconds; t += 1e-3)
    {
      const SeaEvent e = watch.Step(1e-3, _from - _speed * t);
      if (e.splash > 0.0)
        splashes.push_back(e.splash);
    }
    return splashes;
  };
  // Closing at 1.5 m/s from 0.45 m: within reach from the start, for
  // 0.3 s, so one splash (the pause is 0.4 s), of (1.5 / 2)^2
  auto s = fall(0.45, 1.5, 0.29);
  ASSERT_EQ(s.size(), 1u);
  EXPECT_NEAR(s[0], 0.5625, 0.02);
  // At 4 m/s: a full splash, no more
  s = fall(0.45, 4.0, 0.1);
  ASSERT_EQ(s.size(), 1u);
  EXPECT_DOUBLE_EQ(s[0], 1.0);
  // Slower than half the spray speed: none
  EXPECT_TRUE(fall(0.45, 0.9, 0.4).empty());
  // Parting at 3 m/s: none
  EXPECT_TRUE(fall(0.05, -3.0, 0.1).empty());
  // Fast, but 2 m up and still out of reach when it stops: none
  EXPECT_TRUE(fall(3.0, 3.0, 0.8).empty());
  // Hovering 0.2 m up with a long fast fall behind it, 2 s: splashes no
  // more often than the pause (a sawtooth closing at 1.5 m/s)
  SeaWatch watch(p);
  int count = 0;
  for (int i = 0; i < 2000; ++i)
  {
    const double phase = std::fmod(i * 1e-3, 0.1);
    count += watch.Step(1e-3, 0.3 - 1.5 * phase).splash > 0.0 ? 1 : 0;
  }
  EXPECT_LE(count, 5);
}

//////////////////////////////////////////////////
// The same motion in steps of 0.5 ms to 20 ms gives the same floods and
// the same splashes; a time or a height that is not one is forgotten, not
// taken for a jump.
TEST(SeaWatch, TheStepSizeDoesNotMatter)
{
  SeaParams p;
  p.sprayHeight = 0.5;
  p.spraySpeed = 1.5;
  int floods0 = -1;
  int splashes0 = -1;
  for (const double dt : {5e-4, 1e-3, 4e-3, 1e-2, 2e-2})
  {
    SeaWatch watch(p);
    int floods = 0;
    int splashes = 0;
    for (double t = 0.0; t < 20.0; t += dt)
    {
      const SeaEvent e =
          watch.Step(dt, 0.15 + 0.35 * std::sin(2.0 * M_PI * 0.4 * t));
      floods += e.flood ? 1 : 0;
      splashes += e.splash > 0.0 ? 1 : 0;
    }
    if (floods0 < 0)
    {
      floods0 = floods;
      splashes0 = splashes;
      EXPECT_EQ(floods, 8);
      EXPECT_GT(splashes, 0);
    }
    EXPECT_EQ(floods, floods0) << dt;
    EXPECT_NEAR(splashes, splashes0, 1) << dt;
  }

  SeaWatch watch(p);
  watch.Step(1e-3, 2.0);
  // A jump of 2 m in a millisecond would be a huge closing speed: the bad
  // value between them makes the watcher forget where the lens was
  EXPECT_DOUBLE_EQ(watch.Step(1e-3, std::nan("")).splash, 0.0);
  EXPECT_DOUBLE_EQ(watch.Step(1e-3, 0.1).splash, 0.0);
  EXPECT_DOUBLE_EQ(watch.Step(0.0, 0.1).splash, 0.0);
  EXPECT_DOUBLE_EQ(watch.Step(1e-3, 0.1).splash, 0.0);
}
