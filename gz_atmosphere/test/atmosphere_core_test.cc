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
// The air's optics, without a world.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <sstream>
#include <string>

#include "gz/sim/atmosphere/Atmosphere.hh"

using namespace gz;
using namespace sim;
using namespace atmosphere;

//////////////////////////////////////////////////
// Fog loses light so that 2 % of a thing's contrast is left at the
// visibility, by its definition; no visibility is no fog.
TEST(Atmosphere, FogByKoschmieder)
{
  EXPECT_NEAR(FogExtinction(1000.0), 3.912023e-3, 1e-9);
  AtmosphereData air;
  air.extinction = FogExtinction(250.0);
  EXPECT_NEAR(Transmittance(air, 250.0), 0.02, 1e-12);
  EXPECT_NEAR(VisibilityOf(air.extinction), 250.0, 1e-9);
  EXPECT_DOUBLE_EQ(Transmittance(air, 0.0), 1.0);
  EXPECT_DOUBLE_EQ(Transmittance(air, -5.0), 1.0);

  EXPECT_DOUBLE_EQ(FogExtinction(0.0), 0.0);
  EXPECT_DOUBLE_EQ(FogExtinction(-10.0), 0.0);
  EXPECT_DOUBLE_EQ(FogExtinction(std::nan("")), 0.0);
  EXPECT_TRUE(std::isinf(VisibilityOf(0.0)));
  EXPECT_TRUE(std::isinf(VisibilityOf(-1.0)));
}

//////////////////////////////////////////////////
// Rain hides far things by 0.312 R^0.67 per km: 25 mm/h leaves about
// 1.4 km of visibility, and more rain less.
TEST(Atmosphere, RainHidesFarThings)
{
  EXPECT_NEAR(RainExtinction(25.0), 0.312e-3 * std::pow(25.0, 0.67), 1e-12);
  EXPECT_NEAR(VisibilityOf(RainExtinction(25.0)), 1451.0, 5.0);
  EXPECT_LT(RainExtinction(5.0), RainExtinction(50.0));
  EXPECT_DOUBLE_EQ(RainExtinction(0.0), 0.0);
  EXPECT_DOUBLE_EQ(RainExtinction(-3.0), 0.0);
  EXPECT_DOUBLE_EQ(RainExtinction(std::nan("")), 0.0);
}

//////////////////////////////////////////////////
// How thick the rain is drawn: the square root of the rain, to 0.5.
TEST(Atmosphere, StreakChance)
{
  EXPECT_DOUBLE_EQ(StreakChance(0.0), 0.0);
  EXPECT_DOUBLE_EQ(StreakChance(-1.0), 0.0);
  EXPECT_DOUBLE_EQ(StreakChance(std::nan("")), 0.0);
  EXPECT_NEAR(StreakChance(25.0), 0.25, 1e-12);
  EXPECT_NEAR(StreakChance(100.0), 0.5, 1e-12);
  EXPECT_DOUBLE_EQ(StreakChance(1000.0), 0.5);
}

//////////////////////////////////////////////////
// What a world asks for becomes the air: clear by default; the fog's and
// the rain's extinction add; the generation is left alone.
TEST(Atmosphere, Resolve)
{
  AtmosphereData out;
  out.generation = 7;
  std::string error, warning;
  ASSERT_TRUE(Resolve(AtmosphereSpec(), out, error, warning)) << error;
  EXPECT_DOUBLE_EQ(out.extinction, 0.0);
  EXPECT_DOUBLE_EQ(out.visibility, 0.0);
  EXPECT_DOUBLE_EQ(out.rainRate, 0.0);
  EXPECT_EQ(out.generation, 7u);
  EXPECT_TRUE(warning.empty()) << warning;

  AtmosphereSpec spec;
  spec.visibility = 400.0;
  spec.rainRate = 10.0;
  spec.fogColour.Set(0.5, 0.6, 0.7);
  ASSERT_TRUE(Resolve(spec, out, error, warning)) << error;
  EXPECT_NEAR(out.extinction, FogExtinction(400.0) + RainExtinction(10.0),
              1e-15);
  EXPECT_EQ(out.fogColour, math::Vector3d(0.5, 0.6, 0.7));
  EXPECT_EQ(out.generation, 7u);
}

//////////////////////////////////////////////////
// What is not weather is refused, and leaves the air as it was; a colour
// and a rain out of range are held to it, with a warning.
TEST(Atmosphere, ResolveRefusesAndClamps)
{
  AtmosphereSpec good;
  good.visibility = 400.0;
  AtmosphereData out;
  std::string error, warning;
  ASSERT_TRUE(Resolve(good, out, error, warning));
  const AtmosphereData before = out;

  const double nan = std::nan("");
  const double inf = std::numeric_limits<double>::infinity();
  for (const double v : {-1.0, nan, inf})
  {
    AtmosphereSpec bad = good;
    bad.visibility = v;
    EXPECT_FALSE(Resolve(bad, out, error, warning)) << v;
    EXPECT_NE(error.find("<visibility>"), std::string::npos) << error;
    bad = good;
    bad.rainRate = v;
    EXPECT_FALSE(Resolve(bad, out, error, warning)) << v;
    EXPECT_NE(error.find("<rain_rate>"), std::string::npos) << error;
    EXPECT_TRUE(SameAir(out, before)) << "a refused spec changed the air";
  }
  AtmosphereSpec bad = good;
  bad.fogColour.Set(0.5, nan, 0.5);
  EXPECT_FALSE(Resolve(bad, out, error, warning));
  EXPECT_NE(error.find("<fog_colour>"), std::string::npos) << error;

  AtmosphereSpec wide = good;
  wide.fogColour.Set(1.5, -0.2, 0.5);
  wide.rainRate = 5000.0;
  ASSERT_TRUE(Resolve(wide, out, error, warning)) << error;
  EXPECT_EQ(out.fogColour, math::Vector3d(1.0, 0.0, 0.5));
  EXPECT_DOUBLE_EQ(out.rainRate, kMaxRainRate);
  EXPECT_NE(warning.find("<fog_colour>"), std::string::npos) << warning;
  EXPECT_NE(warning.find("<rain_rate>"), std::string::npos) << warning;
}

//////////////////////////////////////////////////
// The air survives the component's text form, and two airs compare by
// what they are, their generation apart.
TEST(Atmosphere, TextFormAndSameAir)
{
  AtmosphereSpec spec;
  spec.visibility = 1000.0 / 3.0;
  spec.rainRate = 12.5;
  spec.fogColour.Set(0.1, 0.2, 1.0 / 3.0);
  AtmosphereData d;
  std::string error, warning;
  ASSERT_TRUE(Resolve(spec, d, error, warning));
  d.generation = 42;
  std::stringstream text;
  text << d;
  AtmosphereData back;
  text >> back;
  EXPECT_TRUE(text);
  EXPECT_TRUE(back == d);

  AtmosphereData other = d;
  other.generation = 43;
  EXPECT_TRUE(SameAir(other, d));
  EXPECT_TRUE(other != d);
  other.rainRate = 13.0;
  EXPECT_FALSE(SameAir(other, d));
}
