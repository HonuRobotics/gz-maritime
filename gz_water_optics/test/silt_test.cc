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
// The silt systems in a world: thrusters stir the seabed up, the topic
// does, and the clouds settle.
#include <gtest/gtest.h>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/entity_factory.pb.h>
#include <gz/msgs/param.pb.h>

#include <unistd.h>

#include <chrono>
#include <cmath>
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

#include "gz/sim/components/Silt.hh"
#include "gz/sim/water_optics/Silt.hh"

using namespace gz;
using namespace sim;

namespace
{
/// \brief A transport partition of this process's own, set before any
/// node is made, so copies of the test run at once do not hear each other.
const bool kOwnPartition = []
{
  const std::string partition = "gz_silt_test_" + std::to_string(getpid());
  return setenv("GZ_PARTITION", partition.c_str(), 1) == 0;
}();

/// \brief A world, run step by step, with the silt read after each step.
class Sim
{
  public: explicit Sim(const std::string &_world)
    : fixture(common::joinPaths(TEST_WORLD_DIR, _world))
  {
    this->fixture.OnPostUpdate(
        [this](const UpdateInfo &, const EntityComponentManager &_ecm)
        {
          const auto *s =
              _ecm.Component<components::Silt>(worldEntity(_ecm));
          const std::lock_guard<std::mutex> lock(this->mutex);
          this->has = s != nullptr;
          if (s)
            this->silt = s->Data();
        }).Finalize();
  }

  public: void Steps(int _n) { this->fixture.Server()->Run(true, _n, false); }

  /// \brief The cloud nearest a point on the ground, if within 2 m.
  public: const water_optics::SiltPuff *Near(double _x, double _y) const
  {
    const water_optics::SiltPuff *best = nullptr;
    for (const auto &p : this->silt.puffs)
    {
      const double d = std::hypot(p.centre.X() - _x, p.centre.Y() - _y);
      if (d < 2.0 && (!best || p.amount > best->amount))
        best = &p;
    }
    return best;
  }

  public: TestFixture fixture;
  public: std::mutex mutex;
  public: bool has{false};
  public: water_optics::SiltData silt;
};

/// \brief A message of numbers.
msgs::Param Numbers(
    const std::vector<std::pair<std::string, double>> &_values)
{
  msgs::Param msg;
  for (const auto &[key, value] : _values)
  {
    auto &v = (*msg.mutable_params())[key];
    v.set_type(msgs::Any::DOUBLE);
    v.set_double_value(value);
  }
  return msg;
}

/// \brief Publish once the subscriber is there, then let it arrive.
void Send(transport::Node &_node, const std::string &_topic,
          const msgs::Param &_msg)
{
  auto pub = _node.Advertise<msgs::Param>(_topic);
  for (int i = 0; i < 100 && !pub.HasConnections(); ++i)
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  ASSERT_TRUE(pub.HasConnections()) << "nobody listens on " << _topic;
  pub.Publish(_msg);
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
}
}  // namespace

//////////////////////////////////////////////////
// A propeller turning over the seabed within its reach stirs up a cloud
// under it, in the sediment's colour; one 4 m up does not, and one whose
// wash goes up does not.
TEST(SiltSystem, AThrusterNearTheSeabedStirsItUp)
{
  ASSERT_TRUE(kOwnPartition);
  Sim run("silt.sdf");
  // 2 s: the joints are up to speed in the first steps
  run.Steps(500);
  ASSERT_TRUE(run.has) << "no Silt component on the world";
  EXPECT_EQ(run.silt.colour, math::Vector3d(0.4, 0.3, 0.2));
  const auto *low = run.Near(0, 0);
  ASSERT_NE(low, nullptr) << "nothing stirred up under the low thruster";
  // Stirred at 2 (1 - 0.4 / 1.5) = 1.47 a second, settling in 5 s: after
  // 2 s, between 1.5 and 2.9 of it in the water. Its <axis> is not a unit
  // vector, and that changes nothing: it is a direction.
  EXPECT_GT(low->amount, 1.5);
  EXPECT_LT(low->amount, 2.94);
  // On the seabed, 7 m down, and risen a little since
  EXPECT_GT(low->centre.Z(), -7.01);
  EXPECT_LT(low->centre.Z(), -6.5);
  EXPECT_EQ(run.Near(20, 0), nullptr) << "a thruster 4 m up stirred silt";
  EXPECT_EQ(run.Near(40, 0), nullptr) << "a wash going up stirred silt";
}

//////////////////////////////////////////////////
// A vehicle spawned while the world runs stirs the seabed up too.
TEST(SiltSystem, AThrusterSpawnedLaterStirsItUpToo)
{
  ASSERT_TRUE(kOwnPartition);
  Sim run("silt.sdf");
  run.Steps(50);
  ASSERT_EQ(run.Near(60, 0), nullptr);
  const std::string sdf = R"(<?xml version="1.0"?><sdf version="1.9">
    <model name="late"><pose>60 0 -6.6 0 0 0</pose>
      <joint name="hold" type="fixed"><parent>world</parent><child>body</child></joint>
      <link name="body"><inertial><mass>1</mass></inertial></link>
      <link name="prop"><inertial><mass>0.1</mass><inertia><ixx>0.001</ixx><iyy>0.001</iyy><izz>0.001</izz></inertia></inertial></link>
      <joint name="spin" type="revolute"><parent>body</parent><child>prop</child><axis><xyz>0 0 1</xyz></axis></joint>
      <plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController">
        <joint_name>spin</joint_name><initial_velocity>50</initial_velocity>
      </plugin>
      <plugin filename="gz-maritime-silt-system" name="gz::sim::maritime::SiltWash">
        <seabed_z>-7</seabed_z>
        <nozzle><link>prop</link><joint>spin</joint><full_speed>50</full_speed></nozzle>
      </plugin>
    </model></sdf>)";
  msgs::EntityFactory req;
  req.set_sdf(sdf);
  transport::Node node;
  bool created = false;
  std::function<void(const msgs::Boolean &, const bool)> cb =
      [&created](const msgs::Boolean &_rep, const bool _ok)
      { created = _ok && _rep.data(); };
  ASSERT_TRUE(node.Request("/world/silt/create", req, cb));
  for (int i = 0; i < 400 && !run.Near(60, 0); ++i)
    run.Steps(5);
  EXPECT_TRUE(created);
  const auto *late = run.Near(60, 0);
  ASSERT_NE(late, nullptr) << "nothing under the thruster spawned later";
  EXPECT_GT(late->amount, 0.0);
}

//////////////////////////////////////////////////
// The topic stirs sediment up where it says, takes every cloud away, and
// ignores what is not a place and an amount; the state topic counts the
// clouds; left alone the water clears.
TEST(SiltSystem, TheTopicStirsAndClears)
{
  ASSERT_TRUE(kOwnPartition);
  Sim run("silt_quiet.sdf");
  run.Steps(5);
  ASSERT_TRUE(run.has);
  EXPECT_TRUE(run.silt.puffs.empty());
  EXPECT_EQ(run.silt.colour, math::Vector3d(0.55, 0.48, 0.36))
      << "a colour out of range was taken";

  transport::Node node;
  std::mutex stateMutex;
  int count = -1;
  std::function<void(const msgs::Param &)> onState =
      [&](const msgs::Param &_m)
      {
        const std::lock_guard<std::mutex> lock(stateMutex);
        const auto it = _m.params().find("count");
        if (it != _m.params().end())
          count = it->second.int_value();
      };
  node.Subscribe("/world/siltquiet/silt/state", onState);

  const std::string topic = "/world/siltquiet/silt/emit";
  Send(node, topic, Numbers({{"x", 3}, {"y", -2}, {"z", -6}, {"amount", 1}}));
  run.Steps(5);
  ASSERT_EQ(run.silt.puffs.size(), 1u);
  EXPECT_NEAR(run.silt.puffs[0].centre.X(), 3.0, 1e-9);
  EXPECT_NEAR(run.silt.puffs[0].centre.Y(), -2.0, 1e-9);
  EXPECT_NEAR(run.silt.puffs[0].amount, 1.0, 0.01);

  // Not a place and an amount: ignored, all of it
  Send(node, topic, Numbers({{"x", 30}, {"y", 0}, {"amount", 1}}));
  Send(node, topic, Numbers({{"x", 30}, {"y", 0}, {"z", 0}, {"amount", -1}}));
  msgs::Param text = Numbers({{"x", 30}, {"y", 0}, {"z", 0}});
  auto &bad = (*text.mutable_params())["amount"];
  bad.set_type(msgs::Any::STRING);
  bad.set_string_value("lots");
  Send(node, topic, text);
  run.Steps(5);
  EXPECT_EQ(run.silt.puffs.size(), 1u);
  EXPECT_EQ(run.Near(30, 0), nullptr);

  // A number as text is a number
  msgs::Param asText = Numbers({{"x", 30}, {"y", 0}, {"z", -6}});
  auto &amount = (*asText.mutable_params())["amount"];
  amount.set_type(msgs::Any::STRING);
  amount.set_string_value("0.5");
  Send(node, topic, asText);
  run.Steps(130);
  EXPECT_NE(run.Near(30, 0), nullptr);
  {
    const std::lock_guard<std::mutex> lock(stateMutex);
    EXPECT_EQ(count, 2) << "the state topic does not count the clouds";
  }

  Send(node, topic, Numbers({{"clear", 1}}));
  run.Steps(5);
  EXPECT_TRUE(run.silt.puffs.empty());
  // Said at once, 20 ms after the last state, not half a second on
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  {
    const std::lock_guard<std::mutex> lock(stateMutex);
    EXPECT_EQ(count, 0) << "the water cleared and nobody was told";
  }

  // Left alone, a cloud settles away: 1 of sediment, 5 s to 1/e
  Send(node, topic, Numbers({{"x", 0}, {"y", 0}, {"z", -6}, {"amount", 1}}));
  run.Steps(250);
  ASSERT_EQ(run.silt.puffs.size(), 1u);
  EXPECT_NEAR(run.silt.puffs[0].amount, std::exp(-1.0 / 5.0), 0.02);
  for (int i = 0; i < 200 && !run.silt.puffs.empty(); ++i)
    run.Steps(250);
  EXPECT_TRUE(run.silt.puffs.empty()) << "the water never cleared";
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  {
    const std::lock_guard<std::mutex> lock(stateMutex);
    EXPECT_EQ(count, 0);
  }
}

//////////////////////////////////////////////////
// A reset takes every cloud away, and the thrusters stir the seabed up
// again from nothing.
TEST(SiltSystem, AResetClearsTheWater)
{
  ASSERT_TRUE(kOwnPartition);
  Sim run("silt.sdf");
  run.Steps(500);
  const auto *low = run.Near(0, 0);
  ASSERT_NE(low, nullptr);
  const double before = low->amount;
  ASSERT_GT(before, 1.5);
  run.fixture.Server()->ResetAll();
  run.Steps(5);
  low = run.Near(0, 0);
  if (low)
    EXPECT_LT(low->amount, 0.1 * before) << "the clouds outlived the reset";
  run.Steps(250);
  EXPECT_NE(run.Near(0, 0), nullptr)
      << "the thruster stopped stirring after the reset";
}
