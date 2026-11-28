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
// The atmosphere system in a world: the recipe, the set topic, the ground
// truth and a reset.
#include <gtest/gtest.h>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/param.pb.h>
#include <gz/msgs/world_control.pb.h>

#include <unistd.h>

#include <chrono>
#include <cstdlib>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <gz/common/Filesystem.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/sim/Util.hh>
#include <gz/transport/Node.hh>

#include "gz/sim/atmosphere/Atmosphere.hh"
#include "gz/sim/components/AtmosphereOptics.hh"

using namespace gz;
using namespace sim;

namespace
{
/// \brief A transport partition of this process's own, set before any
/// node is made, so copies of the test run at once do not hear each other.
const bool kOwnPartition = []
{
  const std::string partition =
      "gz_atmosphere_test_" + std::to_string(getpid());
  return setenv("GZ_PARTITION", partition.c_str(), 1) == 0;
}();

/// \brief A world, run step by step, with the air read after each step.
class Sim
{
  public: explicit Sim(const std::string &_world)
    : fixture(common::joinPaths(TEST_WORLD_DIR, _world))
  {
    this->fixture.OnPostUpdate(
        [this](const UpdateInfo &, const EntityComponentManager &_ecm)
        {
          const Entity world = worldEntity(_ecm);
          const auto *a = _ecm.Component<components::AtmosphereOptics>(world);
          const std::lock_guard<std::mutex> lock(this->mutex);
          this->has = a != nullptr;
          if (a)
          {
            this->air = a->Data();
            this->changed = _ecm.ComponentState(
                world, components::AtmosphereOptics::typeId) !=
                ComponentState::NoChange;
            if (this->changed)
              ++this->writes;
          }
        }).Finalize();
  }

  public: void Steps(int _n) { this->fixture.Server()->Run(true, _n, false); }

  public: TestFixture fixture;
  public: std::mutex mutex;
  public: bool has{false};
  public: bool changed{false};
  public: int writes{0};
  public: atmosphere::AtmosphereData air;
};

/// \brief A message of numbers and texts.
msgs::Param Message(
    const std::vector<std::pair<std::string, double>> &_numbers,
    const std::vector<std::pair<std::string, std::string>> &_texts = {})
{
  msgs::Param msg;
  for (const auto &[key, value] : _numbers)
  {
    auto &v = (*msg.mutable_params())[key];
    v.set_type(msgs::Any::DOUBLE);
    v.set_double_value(value);
  }
  for (const auto &[key, value] : _texts)
  {
    auto &v = (*msg.mutable_params())[key];
    v.set_type(msgs::Any::STRING);
    v.set_string_value(value);
  }
  return msg;
}

/// \brief Publish once the subscriber is there, let it arrive, and step
/// so it is applied.
void Send(Sim &_run, transport::Node &_node, const std::string &_topic,
          const msgs::Param &_msg)
{
  auto pub = _node.Advertise<msgs::Param>(_topic);
  for (int i = 0; i < 100 && !pub.HasConnections(); ++i)
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  ASSERT_TRUE(pub.HasConnections()) << "nobody listens on " << _topic;
  pub.Publish(_msg);
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  _run.Steps(3);
}
}  // namespace

//////////////////////////////////////////////////
// The world file's air is on the world, resolved, and written once: not
// again while nothing changes.
TEST(AtmosphereSystem, TheRecipeIsWrittenOnce)
{
  ASSERT_TRUE(kOwnPartition);
  Sim run("atmosphere.sdf");
  run.Steps(50);
  ASSERT_TRUE(run.has) << "no Atmosphere component on the world";
  EXPECT_DOUBLE_EQ(run.air.visibility, 500.0);
  EXPECT_DOUBLE_EQ(run.air.rainRate, 10.0);
  EXPECT_EQ(run.air.fogColour, math::Vector3d(0.6, 0.65, 0.7));
  EXPECT_NEAR(run.air.extinction,
              atmosphere::FogExtinction(500.0) +
                  atmosphere::RainExtinction(10.0), 1e-15);
  EXPECT_EQ(run.air.generation, 1u);
  EXPECT_LE(run.writes, 1) << "the component is written while nothing "
                           << "changes";
  EXPECT_FALSE(run.changed);
}

//////////////////////////////////////////////////
// The set topic changes the air, all of a message or none of it; a message
// that leaves the air as it is does not count as a change.
TEST(AtmosphereSystem, TheSetTopic)
{
  ASSERT_TRUE(kOwnPartition);
  Sim run("atmosphere.sdf");
  run.Steps(2);
  ASSERT_TRUE(run.has);
  transport::Node node;
  const std::string topic = "/world/air/atmosphere/set";

  Send(run, node, topic, Message({{"visibility", 100.0}}));
  EXPECT_DOUBLE_EQ(run.air.visibility, 100.0);
  EXPECT_DOUBLE_EQ(run.air.rainRate, 10.0) << "a key not sent changed";
  EXPECT_EQ(run.air.generation, 2u);
  EXPECT_NEAR(run.air.extinction,
              atmosphere::FogExtinction(100.0) +
                  atmosphere::RainExtinction(10.0), 1e-15);

  // Numbers as text, and the colour
  Send(run, node, topic,
       Message({}, {{"rain_rate", "40"}, {"fog_colour", "0.2 0.3 0.4"}}));
  EXPECT_DOUBLE_EQ(run.air.rainRate, 40.0);
  EXPECT_EQ(run.air.fogColour, math::Vector3d(0.2, 0.3, 0.4));
  EXPECT_EQ(run.air.generation, 3u);

  // All or nothing: a good visibility with rain that is not rain, an
  // unknown key, a colour of two numbers, a colour that is a number
  const auto before = run.air;
  Send(run, node, topic, Message({{"visibility", 50.0}, {"rain_rate", -1.0}}));
  Send(run, node, topic, Message({{"visibility", 50.0}, {"wind", 3.0}}));
  Send(run, node, topic, Message({{"visibility", 50.0}},
                                 {{"fog_colour", "0.2 0.3"}}));
  Send(run, node, topic, Message({{"visibility", 50.0}, {"fog_colour", 0.5}}));
  Send(run, node, topic, Message({}, {{"visibility", "far"}}));
  EXPECT_TRUE(run.air == before) << "a bad message changed the air";

  // The same air again is no change
  Send(run, node, topic, Message({{"visibility", 100.0}, {"rain_rate", 40.0}}));
  EXPECT_EQ(run.air.generation, before.generation);

  // Back to clear air
  Send(run, node, topic, Message({{"visibility", 0.0}, {"rain_rate", 0.0}}));
  EXPECT_DOUBLE_EQ(run.air.extinction, 0.0);
  EXPECT_EQ(run.air.generation, before.generation + 1);
}

//////////////////////////////////////////////////
// The ground truth says what the air is, and says so after a change.
TEST(AtmosphereSystem, GroundTruth)
{
  ASSERT_TRUE(kOwnPartition);
  Sim run("atmosphere.sdf");
  transport::Node node;
  std::mutex m;
  msgs::Param last;
  int count = 0;
  std::function<void(const msgs::Param &)> cb = [&](const msgs::Param &_msg)
  {
    const std::lock_guard<std::mutex> lock(m);
    last = _msg;
    ++count;
  };
  node.Subscribe("/world/air/atmosphere_info", cb);
  for (int i = 0; i < 200; ++i)
  {
    run.Steps(1);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    const std::lock_guard<std::mutex> lock(m);
    if (count > 0)
      break;
  }
  {
    const std::lock_guard<std::mutex> lock(m);
    ASSERT_GT(count, 0) << "no ground truth in 2 s";
    EXPECT_DOUBLE_EQ(last.params().at("visibility").double_value(), 500.0);
    EXPECT_DOUBLE_EQ(last.params().at("rain_rate").double_value(), 10.0);
    EXPECT_NEAR(last.params().at("extinction").double_value(),
                run.air.extinction, 1e-15);
    EXPECT_EQ(last.params().at("generation").int_value(), 1);
    EXPECT_FALSE(last.params().at("fog_colour").string_value().empty());
  }
  Send(run, node, "/world/air/atmosphere/set", Message({{"rain_rate", 0.0}}));
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  const std::lock_guard<std::mutex> lock(m);
  EXPECT_DOUBLE_EQ(last.params().at("rain_rate").double_value(), 0.0);
  EXPECT_EQ(last.params().at("generation").int_value(), 2);
}

//////////////////////////////////////////////////
// A world file with a visibility that is not one has clear air, all of it
// (its rain is not kept), until a good message comes.
TEST(AtmosphereSystem, ABadWorldFileIsClearAir)
{
  ASSERT_TRUE(kOwnPartition);
  Sim run("atmosphere_bad.sdf");
  run.Steps(2);
  ASSERT_TRUE(run.has);
  EXPECT_DOUBLE_EQ(run.air.extinction, 0.0);
  EXPECT_DOUBLE_EQ(run.air.rainRate, 0.0);
  transport::Node node;
  Send(run, node, "/world/airbad/atmosphere/set",
       Message({{"visibility", 300.0}}));
  EXPECT_DOUBLE_EQ(run.air.visibility, 300.0);
}

//////////////////////////////////////////////////
// Without the system the world has no air of its own.
TEST(AtmosphereSystem, WithoutTheSystemNoComponent)
{
  ASSERT_TRUE(kOwnPartition);
  Sim run("atmosphere_none.sdf");
  run.Steps(3);
  EXPECT_FALSE(run.has);
}

//////////////////////////////////////////////////
// A reset brings back the world file's air.
TEST(AtmosphereSystem, ResetBringsBackTheWorldFile)
{
  ASSERT_TRUE(kOwnPartition);
  Sim run("atmosphere.sdf");
  run.Steps(2);
  transport::Node node;
  Send(run, node, "/world/air/atmosphere/set",
       Message({{"visibility", 50.0}, {"rain_rate", 0.0}}));
  ASSERT_DOUBLE_EQ(run.air.visibility, 50.0);

  msgs::WorldControl control;
  control.mutable_reset()->set_all(true);
  msgs::Boolean reply;
  bool result{false};
  std::thread request([&]
  {
    node.Request("/world/air/control", control, 5000, reply, result);
  });
  for (int i = 0; i < 100; ++i)
  {
    run.Steps(1);
    {
      const std::lock_guard<std::mutex> lock(run.mutex);
      if (run.air.visibility == 500.0)
        break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  request.join();
  EXPECT_TRUE(result);
  EXPECT_DOUBLE_EQ(run.air.visibility, 500.0);
  EXPECT_DOUBLE_EQ(run.air.rainRate, 10.0);
}
