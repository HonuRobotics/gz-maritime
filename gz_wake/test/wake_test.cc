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
// The Wake plugin in a running world: it puts a vehicle's hulls on its
// model, from the start, for a vehicle spawned later, and after a reset.
#include <gtest/gtest.h>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/entity_factory.pb.h>

#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <thread>

#include <gz/common/Filesystem.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Model.hh>
#include <gz/transport/Node.hh>

#include "gz/sim/components/WakeSource.hh"

using namespace gz;
using namespace sim;

namespace
{
/// \brief A transport partition of this process's own, set before any
/// node is made, so copies of the test run at once do not hear each other.
const bool kOwnPartition = []
{
  const std::string partition = "gz_wake_test_" + std::to_string(getpid());
  return setenv("GZ_PARTITION", partition.c_str(), 1) == 0;
}();

/// \brief A world, run step by step, with every model's hulls read after
/// each step.
class Sim
{
  public: explicit Sim(const std::string &_world)
    : fixture(common::joinPaths(TEST_WORLD_DIR, _world))
  {
    this->fixture.OnPostUpdate(
        [this](const UpdateInfo &, const EntityComponentManager &_ecm)
        {
          std::map<std::string, wake::WakeSourceData> found;
          std::map<std::string, bool> models;
          _ecm.Each<components::Model, components::Name>(
              [&](const Entity &_e, const components::Model *,
                  const components::Name *_n) -> bool
              {
                models[_n->Data()] = true;
                if (const auto *w = _ecm.Component<components::WakeSource>(_e))
                  found[_n->Data()] = w->Data();
                return true;
              });
          const std::lock_guard<std::mutex> lock(this->mutex);
          this->sources = found;
          this->models = models;
        }).Finalize();
  }

  public: void Steps(int _n) { this->fixture.Server()->Run(true, _n, false); }

  public: TestFixture fixture;
  public: std::mutex mutex;
  public: std::map<std::string, wake::WakeSourceData> sources;
  public: std::map<std::string, bool> models;
};
}  // namespace

//////////////////////////////////////////////////
// The plugin puts each hull on its model: where it is at the waterline, its
// heading only, its size. A hull that is not a size is left out, and so are
// the ones past the fourth; a plugin with no hull, and a model without the
// plugin, leave no wake.
TEST(WakeSystem, PutsTheHullsOnTheModel)
{
  ASSERT_TRUE(kOwnPartition);
  Sim run("wake.sdf");
  run.Steps(3);
  const std::lock_guard<std::mutex> lock(run.mutex);
  ASSERT_EQ(run.sources.count("catamaran"), 1u);
  const auto &cat = run.sources.at("catamaran").hulls;
  ASSERT_EQ(cat.size(), 2u);
  EXPECT_EQ(cat[0].pose, math::Pose3d(0, 0.25, 0.02, 0, 0, 0))
      << "a hull's roll and pitch were kept";
  EXPECT_EQ(cat[1].pose, math::Pose3d(0, -0.25, 0.02, 0, 0, 0.05));
  EXPECT_DOUBLE_EQ(cat[0].length, 1.2);
  EXPECT_DOUBLE_EQ(cat[0].beam, 0.15);
  EXPECT_DOUBLE_EQ(cat[0].draft, 0.08);

  ASSERT_EQ(run.sources.count("mixed"), 1u);
  ASSERT_EQ(run.sources.at("mixed").hulls.size(), 1u);
  EXPECT_DOUBLE_EQ(run.sources.at("mixed").hulls[0].beam, 1.0);

  ASSERT_EQ(run.sources.count("many"), 1u);
  ASSERT_EQ(run.sources.at("many").hulls.size(), 4u) << "five hulls kept";
  EXPECT_DOUBLE_EQ(run.sources.at("many").hulls[3].length, 4.0);

  EXPECT_EQ(run.sources.count("bare"), 0u);
  EXPECT_EQ(run.sources.count("plain"), 0u);
  EXPECT_EQ(run.models.count("plain"), 1u);
}

//////////////////////////////////////////////////
// A vehicle spawned while the world runs leaves a wake too.
TEST(WakeSystem, AVehicleSpawnedLaterToo)
{
  ASSERT_TRUE(kOwnPartition);
  Sim run("wake.sdf");
  run.Steps(3);
  const std::string sdf = R"(<?xml version="1.0"?><sdf version="1.9">
    <model name="late"><pose>20 0 0 0 0 0</pose>
      <link name="body"><inertial><mass>1</mass></inertial></link>
      <plugin filename="gz-maritime-wake-system" name="gz::sim::maritime::Wake">
        <hull><length>4.9</length><beam>0.5</beam><draft>0.2</draft></hull>
      </plugin>
    </model></sdf>)";
  msgs::EntityFactory req;
  req.set_sdf(sdf);
  transport::Node node;
  bool created = false;
  std::function<void(const msgs::Boolean &, const bool)> cb =
      [&created](const msgs::Boolean &_rep, const bool _ok)
      { created = _ok && _rep.data(); };
  ASSERT_TRUE(node.Request("/world/wake/create", req, cb));
  bool found = false;
  for (int i = 0; i < 400 && !found; ++i)
  {
    run.Steps(1);
    const std::lock_guard<std::mutex> lock(run.mutex);
    found = run.sources.count("late") == 1u;
  }
  EXPECT_TRUE(created);
  ASSERT_TRUE(found) << "the vehicle spawned later has no hulls";
  const std::lock_guard<std::mutex> lock(run.mutex);
  ASSERT_EQ(run.sources.at("late").hulls.size(), 1u);
  EXPECT_DOUBLE_EQ(run.sources.at("late").hulls[0].length, 4.9);
}

//////////////////////////////////////////////////
// After a reset the hulls are still there.
TEST(WakeSystem, AResetKeepsTheHulls)
{
  ASSERT_TRUE(kOwnPartition);
  Sim run("wake.sdf");
  run.Steps(10);
  run.fixture.Server()->ResetAll();
  run.Steps(3);
  const std::lock_guard<std::mutex> lock(run.mutex);
  ASSERT_EQ(run.sources.count("catamaran"), 1u);
  EXPECT_EQ(run.sources.at("catamaran").hulls.size(), 2u);
}
