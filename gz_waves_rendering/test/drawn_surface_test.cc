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

#include <gtest/gtest.h>

#include <unistd.h>

#include <cstddef>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <gz/msgs/image.pb.h>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/sim/TestFixture.hh>
#include <sdf/Element.hh>

#include "gz/sim/components/Wavefield.hh"
#include "gz/sim/waves/Eval.hh"
#include "gz/sim/waves/WaveSimulation.hh"
#include "gz/sim/waves/Wavefield.hh"

#include "DrawnSea.hh"

namespace gsw = gz::sim::waves;
using gz::sim::waves_rendering_test::Compare;
using gz::sim::waves_rendering_test::Comparison;
using gz::sim::waves_rendering_test::DepthFrame;
using gz::sim::waves_rendering_test::Frame;
using gz::sim::waves_rendering_test::gFoam;
using gz::sim::waves_rendering_test::Images;
using gz::sim::waves_rendering_test::kCells;
using gz::sim::waves_rendering_test::kFoamyEngine;
using gz::sim::waves_rendering_test::kTile;
using gz::sim::waves_rendering_test::MiddleGrey;
using gz::sim::waves_rendering_test::Recipe;
using gz::sim::waves_rendering_test::RegisterEngines;
using gz::sim::waves_rendering_test::Seen;

namespace
{
/// \brief The image topic of the depth camera of
/// test/worlds/drawn_surface.sdf, which looks straight down over the world
/// origin from 60 m: the View of the tests.
constexpr char kDepthTopic[] = "/drawn_surface/depth";

/// \brief The sea is compared at the frames from this time on [s].
constexpr double kCompareFrom = 2.0;

/// \brief How many frames are compared: enough that a sea drawn a step late
/// in some frames only is caught.
constexpr std::size_t kFrames = 5;
}  // namespace

//////////////////////////////////////////////////
/// The surface the renderer draws is the one the wave field says is drawn,
/// at the time of the frame: what a boat floats on is what the camera sees.
/// The shader samples the height texture at texel centres; half a texel off,
/// the drawn sea sits half a grid cell from the field, which on this sea is
/// 7 cm of height. The sea is drawn at the time of the scene; drawn at the
/// simulation thread's time it can be a step late, 7 mm here.
TEST(WaterVisual, DrawsTheSurfaceOfTheWaveField)
{
  RegisterEngines();
  gsw::WavefieldData field = Recipe();

  // The world has no wave system: the recipe goes on the world here, and
  // the water visual builds its engine from it as it does from any other.
  gz::sim::ServerConfig config;
  config.SetSdfFile(std::string(TEST_WORLD_DIR) + "/drawn_surface.sdf");
  config.SetHeadlessRendering(true);
  gz::sim::TestFixture fixture(config);
  bool recipeSet = false;
  fixture.OnConfigure(
    [&](const gz::sim::Entity &_world,
        const std::shared_ptr<const sdf::Element> &,
        gz::sim::EntityComponentManager &_ecm,
        gz::sim::EventManager &)
    {
      _ecm.CreateComponent(_world, gz::sim::components::Wavefield(field));
      recipeSet = true;
    }).Finalize();
  ASSERT_TRUE(recipeSet) << "the world did not load";

  Images images(kDepthTopic, kCompareFrom, kFrames);
  const std::vector<gz::msgs::Image> frames = images.Wait(*fixture.Server());
  if (frames.empty())
    GTEST_SKIP() << "no depth image: this machine cannot render";
  ASSERT_EQ(frames.size(), kFrames);

  // The engine the renderer builds from the same recipe, at each frame's
  // time.
  field.simulation = gsw::CreateWaveSimulation(field.algorithm, field.params);
  ASSERT_NE(field.simulation, nullptr);
  for (const gz::msgs::Image &image : frames)
  {
    const Frame frame = DepthFrame(image);
    SCOPED_TRACE(frame.time);
    gsw::Advance(field, frame.time);
    const std::vector<gz::math::Vector3d> seen = Seen(frame);
    const Comparison same = Compare(seen, field, frame.time);
    const Comparison halfCellOff = Compare(seen, field, frame.time,
        0.5 * kTile / static_cast<double>(kCells));
    std::cout << "t = " << frame.time << " s: sea rms " << same.seaRms
              << " m over " << same.pixels << " pixels; drawn minus field rms "
              << same.differenceRms << " m, against "
              << halfCellOff.differenceRms
              << " m for a field half a cell off\n";

    ASSERT_GT(same.pixels, 1000);
    // A sea, not flat water.
    EXPECT_GT(same.seaRms, 0.15);
    // About 0.1 mm here; 2 mm still tells a step late, 7 mm.
    EXPECT_LT(same.differenceRms, 0.002);
    // The comparison tells half a cell.
    EXPECT_GT(halfCellOff.differenceRms, 3.0 * same.differenceRms);
  }
}

//////////////////////////////////////////////////
/// \brief Mean grey of the middle of a colour frame of the foamy sea.
/// \param[in] _foam The folding metric the field hands out everywhere.
/// \param[out] _grey The mean, 0 to 255.
/// \return False if no frame came: this machine cannot render.
bool FoamySea(double _foam, double &_grey)
{
  gFoam = _foam;
  const gsw::WavefieldData field = Recipe(kFoamyEngine);
  gz::sim::ServerConfig config;
  config.SetSdfFile(std::string(TEST_WORLD_DIR) + "/drawn_foam.sdf");
  config.SetHeadlessRendering(true);
  gz::sim::TestFixture fixture(config);
  fixture.OnConfigure(
    [&](const gz::sim::Entity &_world,
        const std::shared_ptr<const sdf::Element> &,
        gz::sim::EntityComponentManager &_ecm,
        gz::sim::EventManager &)
    {
      _ecm.CreateComponent(_world, gz::sim::components::Wavefield(field));
    }).Finalize();

  // The camera draws two frames a second: the third one.
  Images images("/drawn_foam/image", 1.0, 1);
  const std::vector<gz::msgs::Image> frames =
      images.Wait(*fixture.Server(), 10);
  if (frames.empty())
    return false;
  _grey = MiddleGrey(frames.front());
  return true;
}

//////////////////////////////////////////////////
/// The renderer draws the foam the engine hands out through Foam(): a sea
/// folded through everywhere is foam white, one that folds nowhere is not.
/// Uploading no foam would draw the two alike.
TEST(WaterVisual, DrawsTheEnginesFoam)
{
  RegisterEngines();
  double flat = 0.0, folded = 0.0;
  if (!FoamySea(1.0, flat))
    GTEST_SKIP() << "no image: this machine cannot render";
  ASSERT_TRUE(FoamySea(0.0, folded));
  std::cout << "mean grey: " << flat << " folding nowhere, " << folded
            << " folded through\n";
  EXPECT_GT(folded, flat + 20.0) << "the foam was not drawn";
}

//////////////////////////////////////////////////
/// The test uses a fixed topic, so each process takes a partition of its
/// own: two copies run at the same time do not hear each other.
int main(int _argc, char **_argv)
{
  ::testing::InitGoogleTest(&_argc, _argv);
  const std::string partition =
      "gz_waves_rendering_test_" + std::to_string(::getpid());
  ::setenv("GZ_PARTITION", partition.c_str(), 1);
  return RUN_ALL_TESTS();
}
