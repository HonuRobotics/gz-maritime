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
// The glare's maths, without a world or a renderer: the parameters made
// safe, where the sun falls in a camera's image, and when there is
// anything to draw.

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "gz/sim/camera_effects/Glare.hh"

using namespace gz;
using namespace sim::camera_effects;

namespace
{
/// \brief A camera 4:3 with a horizontal field of view of 1.2 rad.
constexpr double kHfov = 1.2;
constexpr double kAspect = 4.0 / 3.0;

/// \brief Towards a sun at an azimuth and an elevation, rad.
math::Vector3d Towards(double _azimuth, double _elevation)
{
  return math::Vector3d(std::cos(_elevation) * std::cos(_azimuth),
                        std::cos(_elevation) * std::sin(_azimuth),
                        std::sin(_elevation));
}
}  // namespace

//////////////////////////////////////////////////
// The parameters made safe.
TEST(Glare, ParametersMadeSafe)
{
  GlareParams p;
  p.veil = 4.0;
  p.bloom = -1.0;
  p.flare = 0.25;
  p.threshold = 0.0;
  GlareParams safe = Sanitize(p);
  EXPECT_DOUBLE_EQ(safe.veil, 1.0);
  EXPECT_DOUBLE_EQ(safe.bloom, 0.0);
  EXPECT_DOUBLE_EQ(safe.flare, 0.25);
  EXPECT_DOUBLE_EQ(safe.threshold, 0.1);
  const double nan = std::nan("");
  p.veil = p.bloom = p.flare = p.threshold = nan;
  const GlareParams defaults;
  safe = Sanitize(p);
  EXPECT_DOUBLE_EQ(safe.veil, defaults.veil);
  EXPECT_DOUBLE_EQ(safe.bloom, defaults.bloom);
  EXPECT_DOUBLE_EQ(safe.flare, defaults.flare);
  EXPECT_DOUBLE_EQ(safe.threshold, defaults.threshold);
}

//////////////////////////////////////////////////
// A camera looking along +x: the sun straight ahead is the middle of the
// image; up, it is nearer the top; to the camera's left, nearer the left
// edge; at half the field of view it is on the edge.
TEST(Glare, TheSunInALevelCamerasImage)
{
  const math::Quaterniond level = math::Quaterniond::Identity;
  SunInImage s = ProjectSun(level, Towards(0.0, 0.0), kHfov, kAspect);
  EXPECT_NEAR(s.u, 0.5, 1e-12);
  EXPECT_NEAR(s.v, 0.5, 1e-12);
  EXPECT_NEAR(s.facing, 1.0, 1e-12);
  EXPECT_TRUE(s.inFrame);

  // Any length will do
  s = ProjectSun(level, Towards(0.0, 0.0) * 1.5e11, kHfov, kAspect);
  EXPECT_NEAR(s.u, 0.5, 1e-12);
  EXPECT_NEAR(s.facing, 1.0, 1e-12);

  // 0.2 rad up: above the middle by tan(0.2) over the image's full height
  // in tangent, 2 tan(hfov / 2) / aspect
  s = ProjectSun(level, Towards(0.0, 0.2), kHfov, kAspect);
  const double tanV = std::tan(kHfov / 2.0) / kAspect;
  EXPECT_NEAR(s.u, 0.5, 1e-12);
  EXPECT_NEAR(s.v, 0.5 - std::tan(0.2) / (2.0 * tanV), 1e-12);
  EXPECT_LT(s.v, 0.5);
  EXPECT_NEAR(s.facing, std::cos(0.2), 1e-12);

  // To the left by half the field of view: the left edge
  s = ProjectSun(level, Towards(kHfov / 2.0, 0.0), kHfov, kAspect);
  EXPECT_NEAR(s.u, 0.0, 1e-9);
  EXPECT_NEAR(s.v, 0.5, 1e-12);
  // A little farther: out of the image, and still in front
  s = ProjectSun(level, Towards(kHfov / 2.0 + 0.1, 0.0), kHfov, kAspect);
  EXPECT_LT(s.u, 0.0);
  EXPECT_FALSE(s.inFrame);
  EXPECT_GT(s.facing, 0.0);
  // To the right
  s = ProjectSun(level, Towards(-0.3, 0.0), kHfov, kAspect);
  EXPECT_GT(s.u, 0.5);
  EXPECT_TRUE(s.inFrame);
}

//////////////////////////////////////////////////
// The sun beside or behind the camera is not in the image; a camera turned
// towards the sun has it in the middle, however it got there.
TEST(Glare, TheSunBehindAndACameraTurned)
{
  const math::Quaterniond level = math::Quaterniond::Identity;
  SunInImage s = ProjectSun(level, Towards(M_PI, 0.0), kHfov, kAspect);
  EXPECT_NEAR(s.facing, -1.0, 1e-12);
  EXPECT_FALSE(s.inFrame);
  EXPECT_DOUBLE_EQ(s.u, 0.5);
  EXPECT_DOUBLE_EQ(s.v, 0.5);
  s = ProjectSun(level, Towards(M_PI / 2.0, 0.0), kHfov, kAspect);
  EXPECT_NEAR(s.facing, 0.0, 1e-12);
  EXPECT_FALSE(s.inFrame);

  // Yawed 2 rad and pitched up 0.3 rad (a negative pitch about y), with a
  // sun at that azimuth and elevation
  const math::Quaterniond turned(0.0, -0.3, 2.0);
  s = ProjectSun(turned, Towards(2.0, 0.3), kHfov, kAspect);
  EXPECT_NEAR(s.u, 0.5, 1e-9);
  EXPECT_NEAR(s.v, 0.5, 1e-9);
  EXPECT_NEAR(s.facing, 1.0, 1e-12);

  // Rolled a quarter turn to its right: a sun that was up is now to the
  // image's left
  const math::Quaterniond rolled(M_PI / 2.0, 0.0, 0.0);
  s = ProjectSun(rolled, Towards(0.0, 0.2), kHfov, kAspect);
  EXPECT_LT(s.u, 0.5);
  EXPECT_NEAR(s.v, 0.5, 1e-9);
}

//////////////////////////////////////////////////
// What is not a sun or not a camera gives no sun.
TEST(Glare, NoSunFromNonsense)
{
  const math::Quaterniond level = math::Quaterniond::Identity;
  const double nan = std::nan("");
  for (const SunInImage &s : {
      ProjectSun(level, math::Vector3d::Zero, kHfov, kAspect),
      ProjectSun(level, math::Vector3d(nan, 0, 0), kHfov, kAspect),
      ProjectSun(level, Towards(0.0, 0.0), 0.0, kAspect),
      ProjectSun(level, Towards(0.0, 0.0), M_PI, kAspect),
      ProjectSun(level, Towards(0.0, 0.0), nan, kAspect),
      ProjectSun(level, Towards(0.0, 0.0), kHfov, 0.0),
      ProjectSun(level, Towards(0.0, 0.0), kHfov, nan)})
  {
    EXPECT_DOUBLE_EQ(s.facing, 0.0);
    EXPECT_FALSE(s.inFrame);
  }
}

//////////////////////////////////////////////////
// Bloom needs no sun; veil and flare need one in front of the camera that
// is on; with none of the three there is nothing to draw.
TEST(Glare, WhenThereIsSomethingToDraw)
{
  SunInImage ahead;
  ahead.facing = 0.9;
  SunInImage behind;
  behind.facing = -0.5;
  GlareParams p;
  p.veil = 0.3;
  p.bloom = 0.0;
  p.flare = 0.0;
  EXPECT_TRUE(GlareDraws(p, ahead, 1.0));
  EXPECT_FALSE(GlareDraws(p, behind, 1.0));
  EXPECT_FALSE(GlareDraws(p, ahead, 0.0)) << "a sun that is off";
  p.veil = 0.0;
  p.flare = 0.2;
  EXPECT_TRUE(GlareDraws(p, ahead, 1.0));
  p.flare = 0.0;
  EXPECT_FALSE(GlareDraws(p, ahead, 1.0));
  p.bloom = 0.1;
  EXPECT_TRUE(GlareDraws(p, behind, 0.0));
}
