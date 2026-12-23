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
// The camera pipeline's maths, without a world or a renderer: the
// parameters made safe, a body's turning as a camera's rates, the rolling
// shutter's skew, and when there is anything to do.

#include <gtest/gtest.h>

#include <bitset>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

#include "gz/sim/camera_effects/Pipeline.hh"

using namespace gz;
using namespace sim::camera_effects;

//////////////////////////////////////////////////
// The parameters made safe.
TEST(Pipeline, ParametersMadeSafe)
{
  PipelineParams p;
  p.whiteBalance.Set(-1.0, 20.0, 0.5);
  p.exposure = 10.0;
  p.vignette = 2.0;
  p.noise = -0.5;
  p.readoutTime = 1.0;
  p.compression = 7.0;
  PipelineParams safe = Sanitize(p);
  EXPECT_EQ(safe.whiteBalance, math::Vector3d(0.0, 8.0, 0.5));
  EXPECT_DOUBLE_EQ(safe.exposure, 6.0);
  EXPECT_DOUBLE_EQ(safe.vignette, 1.0);
  EXPECT_DOUBLE_EQ(safe.noise, 0.0);
  EXPECT_DOUBLE_EQ(safe.readoutTime, 0.1);
  EXPECT_DOUBLE_EQ(safe.compression, 1.0);

  const double nan = std::nan("");
  p.whiteBalance.Set(nan, 2.0, std::numeric_limits<double>::infinity());
  p.exposure = p.vignette = p.noise = p.readoutTime = p.compression = nan;
  safe = Sanitize(p);
  EXPECT_EQ(safe.whiteBalance, math::Vector3d(1.0, 2.0, 1.0));
  EXPECT_DOUBLE_EQ(safe.exposure, 0.0);
  EXPECT_DOUBLE_EQ(safe.vignette, 0.0);
  EXPECT_DOUBLE_EQ(safe.noise, 0.0);
  EXPECT_DOUBLE_EQ(safe.readoutTime, 0.0);
  EXPECT_DOUBLE_EQ(safe.compression, 0.0);
}

//////////////////////////////////////////////////
// A body's turning as its camera's: about the world's z, a level camera
// yaws; a camera pointing up rolls instead; about the camera's left, the
// nose goes down, a negative pitch.
TEST(Pipeline, RatesInTheCamerasFrame)
{
  const math::Quaterniond level = math::Quaterniond::Identity;
  CameraRates r = RatesInCamera({0, 0, 1.5}, level);
  EXPECT_NEAR(r.yaw, 1.5, 1e-12);
  EXPECT_NEAR(r.pitch, 0.0, 1e-12);
  EXPECT_NEAR(r.roll, 0.0, 1e-12);

  // Looking straight up: the world's z is the camera's axis
  const math::Quaterniond up(0.0, -M_PI / 2.0, 0.0);
  r = RatesInCamera({0, 0, 1.5}, up);
  EXPECT_NEAR(r.roll, 1.5, 1e-12);
  EXPECT_NEAR(r.yaw, 0.0, 1e-12);

  // About +y, a level camera's left: a right-handed turn takes +x towards
  // -z, the nose down
  r = RatesInCamera({0, 0.7, 0}, level);
  EXPECT_NEAR(r.pitch, -0.7, 1e-12);

  // Yawed a quarter turn: the world's x is now the camera's right
  const math::Quaterniond left(0.0, 0.0, M_PI / 2.0);
  r = RatesInCamera({1.0, 0, 0}, left);
  EXPECT_NEAR(r.pitch, 1.0, 1e-12);
  EXPECT_NEAR(r.roll, 0.0, 1e-12);

  r = RatesInCamera({std::nan(""), 0, 0}, level);
  EXPECT_DOUBLE_EQ(r.yaw, 0.0);
  EXPECT_DOUBLE_EQ(r.pitch, 0.0);
  EXPECT_DOUBLE_EQ(r.roll, 0.0);
}

//////////////////////////////////////////////////
// The skew of a rolling shutter: a camera yawing at 2 rad/s read in 30 ms
// has turned 0.06 rad from its first row to its last, which moves the
// image's middle by 0.06 / (2 tan(hfov / 2)) of its width; pitching, the
// same over its height; rolling, the rows turn by the angle itself. A
// global shutter, or a camera that is not one, has none.
TEST(Pipeline, RollingShutterSkew)
{
  const double hfov = 1.2;
  const double aspect = 4.0 / 3.0;
  CameraRates rates;
  rates.yaw = 2.0;
  ShutterSkew s = RollingShutter(rates, 0.03, hfov, aspect);
  EXPECT_NEAR(s.across, 0.06 / (2.0 * std::tan(0.6)), 1e-12);
  EXPECT_DOUBLE_EQ(s.down, 0.0);
  EXPECT_DOUBLE_EQ(s.turn, 0.0);
  // The other way: the other way
  rates.yaw = -2.0;
  EXPECT_NEAR(RollingShutter(rates, 0.03, hfov, aspect).across, -s.across,
              1e-12);

  rates = CameraRates();
  rates.pitch = 1.0;
  rates.roll = 4.0;
  s = RollingShutter(rates, 0.02, hfov, aspect);
  EXPECT_NEAR(s.down, 0.02 / (2.0 * std::tan(0.6) / aspect), 1e-12);
  EXPECT_NEAR(s.turn, 0.08, 1e-12);

  rates.yaw = 5.0;
  const double nan = std::nan("");
  for (const ShutterSkew &none : {
      RollingShutter(rates, 0.0, hfov, aspect),
      RollingShutter(rates, -0.01, hfov, aspect),
      RollingShutter(rates, nan, hfov, aspect),
      RollingShutter(rates, 0.02, 0.0, aspect),
      RollingShutter(rates, 0.02, M_PI, aspect),
      RollingShutter(rates, 0.02, hfov, 0.0)})
  {
    EXPECT_DOUBLE_EQ(none.across, 0.0);
    EXPECT_DOUBLE_EQ(none.down, 0.0);
    EXPECT_DOUBLE_EQ(none.turn, 0.0);
  }
}

//////////////////////////////////////////////////
// With every parameter at its default the image comes out as it went in:
// nothing to do. Any one of them is something; a rolling shutter only
// while the camera turns.
TEST(Pipeline, WhenThereIsSomethingToDo)
{
  const ShutterSkew still;
  EXPECT_FALSE(PipelineDraws(PipelineParams(), still));
  PipelineParams p;
  p.readoutTime = 0.03;
  EXPECT_FALSE(PipelineDraws(p, still)) << "a rolling shutter, not turning";
  ShutterSkew turning;
  turning.across = 0.01;
  EXPECT_TRUE(PipelineDraws(p, turning));
  turning = ShutterSkew();
  turning.turn = -0.01;
  EXPECT_TRUE(PipelineDraws(PipelineParams(), turning));

  p = PipelineParams();
  p.whiteBalance.Set(1.0, 1.0, 0.9);
  EXPECT_TRUE(PipelineDraws(p, still));
  p = PipelineParams();
  p.exposure = -0.5;
  EXPECT_TRUE(PipelineDraws(p, still));
  p = PipelineParams();
  p.vignette = 0.1;
  EXPECT_TRUE(PipelineDraws(p, still));
  p = PipelineParams();
  p.noise = 0.1;
  EXPECT_TRUE(PipelineDraws(p, still));
  p = PipelineParams();
  p.compression = 0.1;
  EXPECT_TRUE(PipelineDraws(p, still));
}

//////////////////////////////////////////////////
// The noise's key: two cameras never share it, whatever their seeds, and
// every seed is its own; the same camera and seed give the same key.
TEST(Pipeline, EachCameraAndSeedItsOwnNoise)
{
  const std::string left = "boat::zed::left";
  const std::string right = "boat::zed::right";
  EXPECT_EQ(NoiseKey(left, 1u), NoiseKey(left, 1u));
  EXPECT_NE(NoiseKey(left, 1u), NoiseKey(right, 1u));
  EXPECT_NE(NoiseKey(left, 1u), NoiseKey(left, 1001u));
  EXPECT_NE(NoiseKey(left, 1u), NoiseKey(left, 2u));
  // Not a shift: neighbouring seeds and names spread over the 32 bits
  int bits = 0;
  for (std::uint32_t seed = 0u; seed < 64u; ++seed)
  {
    bits += static_cast<int>(std::bitset<32>(
        NoiseKey(left, seed) ^ NoiseKey(left, seed + 1u)).count());
  }
  EXPECT_NEAR(bits / 64.0, 16.0, 3.0);

  // lowbias32, as the shader has it
  EXPECT_EQ(0u, Mix32(0u));
  EXPECT_NE(Mix32(1u), Mix32(2u));

  // The frame's number: its stamp in ms
  EXPECT_EQ(0u, NoiseFrame(0.0));
  EXPECT_EQ(17u, NoiseFrame(0.017));
  EXPECT_EQ(17u, NoiseFrame(0.0167));
  EXPECT_EQ(0u, NoiseFrame(-1.0));
  EXPECT_EQ(0u, NoiseFrame(std::nan("")));
}
