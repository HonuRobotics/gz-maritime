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

// The water visual without a usable Ogre bridge: the library is looked for
// once in a process, so each fault is a process of its own, told apart by
// BRIDGE_FAULT, the error the fault must give.
#include <gtest/gtest.h>

#include <gz/msgs/image.pb.h>

#include <unistd.h>

#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/sim/TestFixture.hh>
#include <sdf/Element.hh>

#include "gz/sim/components/Wavefield.hh"
#include "gz/sim/waves/Wavefield.hh"

#include "DrawnSea.hh"
#include "ServerLog.hh"

using gz::sim::waves_rendering_test::Images;
using gz::sim::waves_rendering_test::Recipe;
using gz::sim::waves_rendering_test::RegisterEngines;
using gz::sim::waves_rendering_test::ServerLog;

namespace
{
/// \brief What the server logs, kept from main on.
std::shared_ptr<ServerLog> gLog;
}  // namespace

//////////////////////////////////////////////////
/// Without the bridge the visual cannot upload the waves. It says so once,
/// with the reason, and the world keeps running: its camera still draws.
TEST(WaterVisualBridgeFault, ReportsAndKeepsRunning)
{
  RegisterEngines();
  const gz::sim::waves::WavefieldData field = Recipe();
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

  Images images("/drawn_surface/depth", 1.0, 4);
  ASSERT_TRUE(images.Subscribed());
  const std::vector<gz::msgs::Image> frames = images.Wait(*fixture.Server());
  if (frames.empty())
    GTEST_SKIP() << "no depth image: this machine cannot render";

  EXPECT_EQ(4u, frames.size());
  EXPECT_EQ(1u, gLog->Count(BRIDGE_FAULT));
  EXPECT_EQ(1u, gLog->Count("heightmap texture failed to initialize"));
  EXPECT_EQ(0u, gLog->Count("first Field upload"));
}

//////////////////////////////////////////////////
/// The test uses a fixed topic, so each process takes a partition of its
/// own. The server's log is kept for the test to read.
int main(int _argc, char **_argv)
{
  ::testing::InitGoogleTest(&_argc, _argv);
  const std::string partition =
      "gz_waves_rendering_test_" + std::to_string(::getpid());
  ::setenv("GZ_PARTITION", partition.c_str(), 1);
  gLog = ServerLog::Keep();
  return RUN_ALL_TESTS();
}
