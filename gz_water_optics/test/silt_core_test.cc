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
// The silt's clouds, without a world.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <random>
#include <sstream>

#include "gz/sim/water_optics/Silt.hh"

using namespace gz;
using namespace sim;
using water_optics::SiltBehaviour;
using water_optics::SiltClouds;
using water_optics::SiltData;
using water_optics::SiltPuff;
using water_optics::WashOnSeabed;

namespace
{
constexpr double kPi15 = 5.568327996831708;
}

//////////////////////////////////////////////////
// A puff's density is its sediment over the volume of its Gaussian.
TEST(Silt, DensityIsAmountOverVolume)
{
  SiltPuff p;
  p.radius = 0.5;
  p.amount = 2.0;
  EXPECT_NEAR(p.Density(), 2.0 / (kPi15 * 0.125), 1e-12);
  p.radius = 0.0;
  EXPECT_DOUBLE_EQ(p.Density(), 0.0);
}

//////////////////////////////////////////////////
// What is not sediment at a place is refused.
TEST(Silt, EmitRefusesNonsense)
{
  SiltClouds c;
  const double nan = std::nan("");
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(c.Emit({0, 0, 0}, 0.0));
  EXPECT_FALSE(c.Emit({0, 0, 0}, -1.0));
  EXPECT_FALSE(c.Emit({0, 0, 0}, nan));
  EXPECT_FALSE(c.Emit({0, 0, 0}, inf));
  EXPECT_FALSE(c.Emit({nan, 0, 0}, 1.0));
  EXPECT_FALSE(c.Emit({0, inf, 0}, 1.0));
  EXPECT_TRUE(c.Puffs().empty());
  EXPECT_TRUE(c.Emit({1, 2, 3}, 1.0));
  ASSERT_EQ(c.Puffs().size(), 1u);
  EXPECT_EQ(c.Puffs()[0].centre, math::Vector3d(1, 2, 3));
  // Time that is not time changes nothing
  c.Step(0.0);
  c.Step(-1.0);
  c.Step(nan);
  EXPECT_DOUBLE_EQ(c.Puffs()[0].age, 0.0);
  EXPECT_DOUBLE_EQ(c.Puffs()[0].amount, 1.0);
}

//////////////////////////////////////////////////
// A cloud spreads as a diffusing one (radius^2 grows 4 D t), rises by what
// its fading rise adds up to, and loses its sediment to 1/e in the settle
// time; spreading alone loses none.
TEST(Silt, SpreadsRisesAndSettles)
{
  SiltBehaviour b;
  b.settleTime = 20.0;
  b.spread = 0.03;
  b.rise = 0.1;
  b.startRadius = 0.2;
  SiltClouds c;
  c.SetBehaviour(b);
  ASSERT_TRUE(c.Emit({0, 0, -5}, 3.0));
  c.Step(20.0);
  ASSERT_EQ(c.Puffs().size(), 1u);
  const auto &p = c.Puffs()[0];
  EXPECT_NEAR(p.radius * p.radius, 0.04 + 4.0 * 0.03 * 20.0, 1e-9);
  EXPECT_NEAR(p.amount, 3.0 / std::exp(1.0), 1e-9);
  EXPECT_NEAR(p.centre.Z(), -5.0 + 0.1 * 5.0 * (1.0 - std::exp(-4.0)), 1e-9);
  EXPECT_DOUBLE_EQ(p.centre.X(), 0.0);
  EXPECT_DOUBLE_EQ(p.age, 20.0);
}

//////////////////////////////////////////////////
// The same 10 s in steps from 0.1 ms to 10 s, and in uneven steps, leave
// the same cloud: nothing depends on the step.
TEST(Silt, TheStepSizeDoesNotMatter)
{
  const auto run = [](const std::function<double(int)> &_dt)
  {
    SiltClouds c;
    c.Emit({1, 2, -6}, 2.0);
    double t = 0;
    for (int i = 0; t < 10.0 - 1e-12; ++i)
    {
      const double dt = std::min(_dt(i), 10.0 - t);
      c.Step(dt);
      t += dt;
    }
    return c.Puffs().at(0);
  };
  const SiltPuff whole = run([](int) { return 10.0; });
  std::mt19937 gen(7);
  std::uniform_real_distribution<double> jitter(0.0005, 0.02);
  for (const double dt : {1e-4, 1e-3, 4e-3, 0.01, 1.0 / 60, 0.1, 1.0, -1.0})
  {
    const SiltPuff p = dt > 0.0 ?
        run([dt](int) { return dt; }) :
        run([&](int) { return jitter(gen); });
    EXPECT_NEAR(p.radius, whole.radius, 1e-9 * whole.radius) << dt;
    EXPECT_NEAR(p.amount, whole.amount, 1e-9 * whole.amount) << dt;
    EXPECT_NEAR(p.centre.Z(), whole.centre.Z(), 1e-9) << dt;
    EXPECT_NEAR(p.age, 10.0, 1e-9) << dt;
  }
}

//////////////////////////////////////////////////
// Sediment stirred up inside a young cloud joins it, keeping the sediment
// and moving the centre by its share; farther off, or into an old cloud,
// it is a cloud of its own.
TEST(Silt, JoinsTheYoungCloudItLandsIn)
{
  SiltClouds c;
  c.Emit({0, 0, 0}, 1.0);
  c.Emit({0.1, 0, 0}, 3.0);
  ASSERT_EQ(c.Puffs().size(), 1u);
  EXPECT_DOUBLE_EQ(c.Puffs()[0].amount, 4.0);
  EXPECT_NEAR(c.Puffs()[0].centre.X(), 0.075, 1e-12);

  c.Emit({5, 0, 0}, 1.0);
  ASSERT_EQ(c.Puffs().size(), 2u) << "joined a cloud 5 m away";

  // Old clouds take no more: 4 s on, the same place is a new cloud
  c.Step(4.0);
  const std::size_t before = c.Puffs().size();
  c.Emit({5, 0, c.Puffs()[1].centre.Z()}, 1.0);
  EXPECT_EQ(c.Puffs().size(), before + 1);

  // Joining makes a cloud young again by the share it adds: a 2 s old
  // cloud of 1 taking 1 more is 1 s old
  SiltClouds young;
  young.Emit({0, 0, 0}, 1.0);
  young.Step(2.0);
  ASSERT_DOUBLE_EQ(young.Puffs()[0].age, 2.0);
  young.Emit({0, 0, 0}, young.Puffs()[0].amount);
  ASSERT_EQ(young.Puffs().size(), 1u);
  EXPECT_NEAR(young.Puffs()[0].age, 1.0, 1e-12);

  // Inside is within three quarters of the radius: just inside joins,
  // just outside is a cloud of its own
  for (const double at : {0.74, 0.76})
  {
    SiltClouds edge;
    edge.Emit({0, 0, 0}, 1.0);
    edge.Emit({at * edge.Puffs()[0].radius, 0, 0}, 1.0);
    EXPECT_EQ(edge.Puffs().size(), at < 0.75 ? 1u : 2u)
        << at << " of the radius away";
  }
}

//////////////////////////////////////////////////
// Never more than the cap. Full, a puff with more sediment than the
// thinnest cloud takes its place; one with less joins the nearest, so no
// sediment is thrown away.
TEST(Silt, NeverMoreThanTheCap)
{
  SiltClouds c;
  for (int i = 0; i < 8; ++i)
    c.Emit({10.0 * i, 0, 0}, 1.0 + i);
  ASSERT_EQ(c.Puffs().size(), 8u);
  // More than the thinnest (1.0, at x = 0): it replaces it
  c.Emit({500, 0, 0}, 1.5);
  ASSERT_EQ(c.Puffs().size(), 8u);
  bool found = false;
  double total = 0;
  for (const auto &p : c.Puffs())
  {
    found = found || p.centre.X() == 500.0;
    EXPECT_NE(p.centre.X(), 0.0) << "the thinnest cloud is still there";
    total += p.amount;
  }
  EXPECT_TRUE(found);
  // Less than the thinnest now (1.5): it joins the nearest, at x = 70
  c.Emit({72, 0, 0}, 0.5);
  ASSERT_EQ(c.Puffs().size(), 8u);
  double after = 0;
  for (const auto &p : c.Puffs())
    after += p.amount;
  EXPECT_NEAR(after, total + 0.5, 1e-12) << "sediment was thrown away";

  // An hour of puffs all over, in 4 ms steps: still within the cap, and
  // a setting of the cap out of range is held to 1 to 8
  SiltBehaviour b;
  b.max = 100;
  c.SetBehaviour(b);
  EXPECT_EQ(c.Behaviour().max, 8u);
  std::mt19937 gen(3);
  std::uniform_real_distribution<double> where(-50.0, 50.0);
  for (int i = 0; i < 900000; ++i)
  {
    if (i % 25 == 0)
      c.Emit({where(gen), where(gen), -6.0}, 0.2);
    c.Step(0.004);
    ASSERT_LE(c.Puffs().size(), 8u);
  }
  b.max = 0;
  c.SetBehaviour(b);
  EXPECT_EQ(c.Behaviour().max, 1u);
  EXPECT_LE(c.Puffs().size(), 1u);
}

//////////////////////////////////////////////////
// A cloud too thin to see is gone, and with nothing stirred up the water
// clears.
TEST(Silt, ThinCloudsGo)
{
  SiltClouds c;
  c.Emit({0, 0, 0}, 1.0);
  for (int i = 0; i < 600 && !c.Puffs().empty(); ++i)
    c.Step(1.0);
  EXPECT_TRUE(c.Puffs().empty()) << "a cloud is still there after 10 min";
  c.Emit({0, 0, 0}, 1.0);
  c.Clear();
  EXPECT_TRUE(c.Puffs().empty());
}

//////////////////////////////////////////////////
// Behaviour that is not a positive number keeps its default.
TEST(Silt, BadBehaviourKeepsDefaults)
{
  const SiltBehaviour defaults;
  SiltBehaviour b;
  b.settleTime = -3.0;
  b.spread = std::nan("");
  b.rise = -1.0;
  b.startRadius = 0.0;
  b.minDensity = std::numeric_limits<double>::infinity();
  SiltClouds c;
  c.SetBehaviour(b);
  EXPECT_DOUBLE_EQ(c.Behaviour().settleTime, defaults.settleTime);
  EXPECT_DOUBLE_EQ(c.Behaviour().spread, defaults.spread);
  EXPECT_DOUBLE_EQ(c.Behaviour().rise, defaults.rise);
  EXPECT_DOUBLE_EQ(c.Behaviour().startRadius, defaults.startRadius);
  EXPECT_DOUBLE_EQ(c.Behaviour().minDensity, defaults.minDensity);
  // No rise at all is a behaviour, not a mistake
  b = defaults;
  b.rise = 0.0;
  c.SetBehaviour(b);
  EXPECT_DOUBLE_EQ(c.Behaviour().rise, 0.0);
}

//////////////////////////////////////////////////
// A wash pointing down within its reach stirs the seabed where it meets
// it, by the speed squared and less the farther it is; up, sideways, too
// far, from under the seabed, or with a number that is not one, nothing.
TEST(Silt, WashOnSeabed)
{
  const math::Vector3d nozzle(3, 4, -5.4);
  const auto down = WashOnSeabed(nozzle, {0, 0, -1}, 1.0, -6.0, 1.5, 2.0);
  EXPECT_EQ(down.where, math::Vector3d(3, 4, -6));
  EXPECT_NEAR(down.rate, 2.0 * (1.0 - 0.6 / 1.5), 1e-12);
  // Half speed, a quarter of it; the sign of the speed does not matter
  // here (the caller turns the wash round)
  const auto half = WashOnSeabed(nozzle, {0, 0, -1}, -0.5, -6.0, 1.5, 2.0);
  EXPECT_NEAR(half.rate, 0.25 * down.rate, 1e-12);
  // Past full speed is full speed
  EXPECT_NEAR(WashOnSeabed(nozzle, {0, 0, -1}, 3.0, -6.0, 1.5, 2.0).rate,
              down.rate, 1e-12);
  // Slanted: farther along the wash, and landing off to the side
  const math::Vector3d slant = math::Vector3d(0.6, 0, -0.8);
  const auto s = WashOnSeabed(nozzle, slant, 1.0, -6.0, 1.5, 2.0);
  EXPECT_NEAR(s.where.X(), 3.0 + 0.6 * 0.75, 1e-12);
  EXPECT_DOUBLE_EQ(s.where.Z(), -6.0);
  EXPECT_NEAR(s.rate, 2.0 * (1.0 - 0.75 / 1.5), 1e-12);

  EXPECT_DOUBLE_EQ(
      WashOnSeabed(nozzle, {0, 0, 1}, 1.0, -6.0, 1.5, 2.0).rate, 0.0);
  EXPECT_DOUBLE_EQ(
      WashOnSeabed(nozzle, {1, 0, 0}, 1.0, -6.0, 1.5, 2.0).rate, 0.0);
  EXPECT_DOUBLE_EQ(
      WashOnSeabed({3, 4, -4}, {0, 0, -1}, 1.0, -6.0, 1.5, 2.0).rate, 0.0);
  EXPECT_DOUBLE_EQ(
      WashOnSeabed({3, 4, -7}, {0, 0, -1}, 1.0, -6.0, 1.5, 2.0).rate, 0.0);
  EXPECT_DOUBLE_EQ(
      WashOnSeabed(nozzle, {0, 0, -1}, 0.0, -6.0, 1.5, 2.0).rate, 0.0);
  const double nan = std::nan("");
  EXPECT_DOUBLE_EQ(
      WashOnSeabed(nozzle, {0, 0, -1}, nan, -6.0, 1.5, 2.0).rate, 0.0);
  EXPECT_DOUBLE_EQ(
      WashOnSeabed(nozzle, {0, 0, -1}, 1.0, nan, 1.5, 2.0).rate, 0.0);
  EXPECT_DOUBLE_EQ(
      WashOnSeabed(nozzle, {0, 0, -1}, 1.0, -6.0, 0.0, 2.0).rate, 0.0);
}

//////////////////////////////////////////////////
// The silt survives the component's text form; more than 8 clouds is not
// silt.
TEST(Silt, TextForm)
{
  SiltClouds c;
  c.Emit({0.1, -2.5, -6.0 / 7.0}, 1.0 / 3.0);
  c.Emit({40, 0, 0}, 2.0);
  c.Step(0.37);
  SiltData d;
  d.puffs = c.Puffs();
  d.colour.Set(0.3, 0.2, 0.1);
  std::stringstream text;
  text << d;
  SiltData back;
  text >> back;
  EXPECT_TRUE(text);
  EXPECT_EQ(back, d);

  // Silt that differs in any one thing is not the same silt (a centre or
  // a colour within 1e-6 is the same, as gz-math compares them)
  for (int field = 0; field < 5; ++field)
  {
    SiltData other = d;
    auto &p = other.puffs[0];
    switch (field)
    {
      case 0: p.centre.X() += 1e-3; break;
      case 1: p.radius += 1e-3; break;
      case 2: p.amount += 1e-3; break;
      case 3: p.age += 1e-3; break;
      default: other.colour.Z() += 1e-3; break;
    }
    EXPECT_NE(other, d) << "field " << field;
  }

  std::stringstream many("0.5 0.5 0.5 9");
  many >> back;
  EXPECT_FALSE(many);
  EXPECT_EQ(back, d) << "a bad read changed the silt";

  water_optics::SiltEmissionData e;
  e.where.Set(1.0 / 3.0, 2, -3);
  e.rate = 0.7;
  std::stringstream et;
  et << e;
  water_optics::SiltEmissionData eb;
  et >> eb;
  EXPECT_EQ(eb, e);
}
