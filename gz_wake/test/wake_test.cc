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
#include <set>
#include <string>
#include <thread>

#include <gz/common/Filesystem.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport/Node.hh>

#include "gz/sim/components/WakeSource.hh"
#include "gz/sim/wake/WakeHeights.hh"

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

  // No draft: the hollows hold the vehicle's weight, both its links, in its
  // water
  ASSERT_EQ(run.sources.count("weighed"), 1u);
  const auto &weighed = run.sources.at("weighed").hulls;
  ASSERT_EQ(weighed.size(), 2u);
  EXPECT_NEAR(1000.0 * wake::kHollowVolume * 2 * 1.2 * 0.18 *
              weighed[0].draft, 16.96, 1e-9);
  EXPECT_DOUBLE_EQ(weighed[1].draft, weighed[0].draft);
  // A draft for one hull only: the other is left out
  ASSERT_EQ(run.sources.count("halfdrafted"), 1u);
  ASSERT_EQ(run.sources.at("halfdrafted").hulls.size(), 1u);
  EXPECT_DOUBLE_EQ(run.sources.at("halfdrafted").hulls[0].draft, 0.05);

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

namespace
{
/// \brief The wake_waves world, its passer moved along x at 2 m/s by the
/// test, and the wake heights the wake system published read after every
/// step.
class Felt
{
  public: Felt()
    : fixture(common::joinPaths(TEST_WORLD_DIR, "wake_waves.sdf"))
  {
    this->fixture.OnPreUpdate(
        [this](const UpdateInfo &_info, EntityComponentManager &_ecm)
        {
          if (this->passer == kNullEntity)
          {
            this->passer = _ecm.EntityByComponents(
                components::Name("passer"), components::Model());
          }
          const double t =
              std::chrono::duration<double>(_info.simTime).count();
          _ecm.SetComponentData<components::Pose>(
              this->passer, math::Pose3d(-15.0 + 2.0 * t, 0, 2, 0, 0, 0));
          _ecm.SetChanged(this->passer, components::Pose::typeId,
                          ComponentState::PeriodicChange);
        }).OnPostUpdate(
        [this](const UpdateInfo &_info, const EntityComponentManager &)
        {
          this->time = std::chrono::duration<double>(_info.simTime).count();
          this->heights = wake::LatestWakeHeights("wake_waves");
        }).Finalize();
  }

  public: void Steps(int _n) { this->fixture.Server()->Run(true, _n, false); }

  public: TestFixture fixture;
  public: Entity passer{kNullEntity};
  public: double time{0.0};
  public: std::shared_ptr<const wake::WakeHeights> heights;
};
}  // namespace

//////////////////////////////////////////////////
// The wake system publishes, at every step of the wakes and no more often,
// their heights stepped to the one before: a wake behind the passer at the
// water's level, which the passer itself does not feel, and nothing where
// nobody has been. A reset takes the wakes away.
TEST(WakeWaves, PublishesTheHeightsForThePhysics)
{
  ASSERT_TRUE(kOwnPartition);
  Felt run;
  run.Steps(1);
  ASSERT_NE(run.passer, kNullEntity);
  // 10 s: the passer at x = 5
  run.Steps(2500);
  ASSERT_NE(run.heights, nullptr) << "nothing published";
  // Stepped to the start of the step before: two steps of the wakes behind,
  // at most
  EXPECT_LE(run.heights->Time(), run.time);
  EXPECT_GE(run.heights->Time(), run.time - 2.0 / 30.0 - 1e-9);
  // and a step later, a step on
  const double before = run.heights->Time();
  run.Steps(9);
  EXPECT_NEAR(run.heights->Time() - before, 1.0 / 30.0, 1e-9);
  // Published once a step of the wakes, not at every physics step: over
  // 0.12 s, 30 physics steps, three or four times
  std::set<double> published;
  int copies = 0;
  const wake::WakeHeights *last = run.heights.get();
  for (int i = 0; i < 30; ++i)
  {
    run.Steps(1);
    published.insert(run.heights->Time());
    copies += run.heights.get() != last;
    last = run.heights.get();
  }
  EXPECT_LE(copies, 4) << "published at every physics step";
  EXPECT_LE(published.size(), 4u);
  EXPECT_GE(published.size(), 3u);
  ASSERT_EQ(run.heights->Fields().size(), 1u);
  double behind = 0.0, own = 0.0;
  for (double x = -6.0; x < 3.0; x += 0.05)
  {
    behind = std::max(behind, std::abs(run.heights->Height({x, 1.5}, 0)));
    own = std::max(own,
                   std::abs(run.heights->Height({x, 1.5}, run.passer)));
  }
  EXPECT_GT(behind, 0.005) << "no wake behind the passer";
  EXPECT_DOUBLE_EQ(own, 0.0) << "the passer feels its own wake";
  EXPECT_DOUBLE_EQ(run.heights->Height({-200, 0}, 0), 0.0);

  // A reset (gz-sim applies it in the second run after it is asked for):
  // still water
  run.fixture.Server()->ResetAll();
  run.Steps(1);
  run.Steps(1);
  const auto after = wake::LatestWakeHeights("wake_waves");
  ASSERT_NE(after, nullptr);
  EXPECT_TRUE(after->Fields().empty());
  double most = 0.0;
  for (double x = -16.0; x < 8.0; x += 0.1)
    most = std::max(most, std::abs(after->Height({x, 1.5}, 0)));
  // and a second on, the passer back at its start, nothing where it was
  run.Steps(250);
  ASSERT_NE(run.heights, nullptr);
  for (double x = -3.0; x < 6.0; x += 0.1)
    most = std::max(most, std::abs(run.heights->Height({x, 1.5}, 0)));
  EXPECT_LT(most, 1e-4) << "the wake outlived the reset";
}

//////////////////////////////////////////////////
// The wakes the physics feels do not depend on how fast the thread steps
// them: two runs feel the same.
TEST(WakeWaves, TheSameRunFeelsTheSameWakes)
{
  ASSERT_TRUE(kOwnPartition);
  std::vector<std::vector<double>> seen(2);
  for (auto &s : seen)
  {
    Felt run;
    for (int k = 0; k < 6; ++k)
    {
      run.Steps(400);
      ASSERT_NE(run.heights, nullptr);
      for (double x = -12.0; x < 8.0; x += 0.37)
        s.push_back(run.heights->Height({x, 1.2}, 0));
    }
  }
  ASSERT_EQ(seen[0].size(), seen[1].size());
  for (std::size_t i = 0; i < seen[0].size(); ++i)
    ASSERT_EQ(seen[0][i], seen[1][i]) << i;
}

