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
// A GUI can miss the world's water: the first state may come before the
// plugin's library registered the component, and an unchanged component is
// not sent again. The plugin then asks the world's state service and draws
// the water it finds there. The tests stand in for the server: the world
// they render has no water optics, and they answer the service themselves.
// As in a GUI, no scene broadcaster runs in the process (the test's server
// configuration, GZ_SIM_SERVER_CONFIG_PATH, leaves it out): Gazebo adds one
// to every world, and it would answer some of the requests in the test's
// place.
#include <gtest/gtest.h>

#include <gz/msgs/image.pb.h>
#include <gz/msgs/serialized_map.pb.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/transport/Node.hh>

#include "OwnPartition.hh"

using namespace gz;
using namespace sim;

namespace
{
/// \brief The water of the tests: coastal, Jerlov 3C.
const char kWaterOptics[] = R"(
    <plugin filename="gz-maritime-water-optics-system"
            name="gz::sim::maritime::WaterOptics">
      <jerlov>3C</jerlov>
    </plugin>)";

/// \brief The renderer's model.
const char kRenderer[] = R"(
    <include>
      <uri>model://underwater_optics</uri>
    </include>)";

/// \brief A camera 3 m deep that looks along +x at a plate 2.5 m away, on
/// the left of the image, and a wall 6 m away.
/// \param[in] _content The world's other plugins and models.
/// \return The world, called "uwstate".
std::string Scene(const std::string &_content)
{
  return R"(<?xml version="1.0"?>
<sdf version="1.9">
  <world name="uwstate">
    <physics name="p" type="ignored">
      <max_step_size>0.01</max_step_size>
      <real_time_factor>0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system"
            name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.3 0.5 0.7 1</background>
    </scene>
    <light type="directional" name="sun">
      <direction>-0.3 0.2 -1</direction>
      <diffuse>0.8 0.8 0.8 1</diffuse>
    </light>
    <model name="wall">
      <static>true</static>
      <pose>6 0 -2 0 0 0</pose>
      <link name="l"><visual name="v">
        <geometry><box><size>0.2 30 20</size></box></geometry>
        <material>
          <ambient>0.7 0.6 0.5 1</ambient><diffuse>0.7 0.6 0.5 1</diffuse>
        </material>
      </visual></link>
    </model>
    <model name="plate">
      <static>true</static>
      <pose>2.5 1.2 -3 0 0 0</pose>
      <link name="l"><visual name="v">
        <geometry><box><size>0.05 1.4 1.4</size></box></geometry>
        <material>
          <ambient>0.9 0.9 0.9 1</ambient><diffuse>0.9 0.9 0.9 1</diffuse>
        </material>
      </visual></link>
    </model>
    <model name="rig">
      <static>true</static>
      <link name="under">
        <pose>0 0 -3 0 0 0</pose>
        <sensor name="cam" type="camera">
          <topic>uwstate/under</topic>
          <update_rate>10</update_rate>
          <always_on>1</always_on>
          <camera>
            <horizontal_fov>1.2</horizontal_fov>
            <image><width>160</width><height>120</height></image>
            <clip><near>0.1</near><far>60</far></clip>
          </camera>
        </sensor>
      </link>
    </model>)" + _content + R"(
  </world>
</sdf>)";
}

/// \brief The state of a world called "uwstate" that has the water of the
/// tests and nothing else, as its state service would give it.
/// \return The state.
msgs::SerializedStepMap StateWithWater()
{
  ServerConfig config;
  config.SetSdfString(std::string(R"(<?xml version="1.0"?>
<sdf version="1.9">
  <world name="uwstate">)") + kWaterOptics + R"(
  </world>
</sdf>)");
  TestFixture fixture(config);
  msgs::SerializedStepMap state;
  fixture.OnPostUpdate([&state](const UpdateInfo &,
      const EntityComponentManager &_ecm)
  {
    state.Clear();
    _ecm.State(*state.mutable_state(), {}, {}, true);
  });
  fixture.Finalize();
  fixture.Server()->Run(true, 2, false);
  return state;
}

/// \brief The camera's frames from one running world.
class Rendered
{
  /// \brief Constructor.
  /// \param[in] _sdf The world.
  public: explicit Rendered(const std::string &_sdf)
  {
    std::function<void(const msgs::Image &)> cb =
        [this](const msgs::Image &_m)
        {
          const std::lock_guard<std::mutex> lock(this->mutex);
          this->frames.push_back(_m.data());
        };
    this->node.Subscribe("/uwstate/under", cb);
    ServerConfig config;
    config.SetSdfString(_sdf);
    this->server = std::make_unique<Server>(config);
  }

  /// \brief A few steps of the world. The test steps it: a server on a
  /// thread of its own can hang when it is destroyed (gz-sim 10.5, in its
  /// Sensors system).
  public: void Step()
  {
    this->server->Run(true, 5, false);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }

  /// \brief How many frames have come.
  /// \return The count.
  public: std::size_t Count()
  {
    const std::lock_guard<std::mutex> lock(this->mutex);
    return this->frames.size();
  }

  /// \brief Step until some more frames have come.
  /// \param[in] _n How many more.
  /// \return The pixels of the last of them; empty if they did not come,
  /// which without any frame at all means that nothing renders here.
  public: std::string Next(const std::size_t _n)
  {
    const std::size_t have = this->Count();
    for (int i = 0; i < 3000; ++i)
    {
      const std::size_t now = this->Count();
      if (now >= have + _n)
      {
        const std::lock_guard<std::mutex> lock(this->mutex);
        return this->frames.back();
      }
      // Nothing at all in 500 steps: nothing renders here
      if (i == 100 && now == 0)
        return {};
      this->Step();
    }
    return {};
  }

  /// \brief The node of the camera's topic.
  private: transport::Node node;

  /// \brief The server.
  private: std::unique_ptr<Server> server;

  /// \brief Protects the frames.
  private: std::mutex mutex;

  /// \brief The pixels of each frame, in the order they came.
  private: std::vector<std::string> frames;
};

/// \brief The view of a world: its fourth frame, the first ones left for
/// the renderer to settle.
/// \param[in] _sdf The world.
/// \return The pixels; empty if nothing renders here.
std::string View(const std::string &_sdf)
{
  Rendered world(_sdf);
  return world.Next(4);
}

/// \brief How many pixels of two views differ.
/// \param[in] _a One view.
/// \param[in] _b The other.
/// \return The count, in channels.
std::size_t Differing(const std::string &_a, const std::string &_b)
{
  std::size_t n = _a.size() > _b.size() ? _a.size() - _b.size() :
      _b.size() - _a.size();
  for (std::size_t i = 0; i < _a.size() && i < _b.size(); ++i)
    n += _a[i] != _b[i];
  return n;
}
}  // namespace

//////////////////////////////////////////////////
// The plugin asks the state once and draws the water it brings: the view is
// that of a world with the same water on its own.
TEST(UnderwaterRenderingState, DrawsTheWaterOfTheWorldsState)
{
  const std::string water = View(Scene(std::string(kWaterOptics) + kRenderer));
  if (water.empty())
    GTEST_SKIP() << "nothing rendered: no GPU?";
  const std::string air = View(Scene(""));
  ASSERT_EQ(water.size(), air.size());
  // The water veils the whole view.
  ASSERT_GT(Differing(water, air), water.size() / 2);

  const msgs::SerializedStepMap state = StateWithWater();
  std::atomic<int> asked{0};
  std::function<bool(msgs::SerializedStepMap &)> answer =
      [&](msgs::SerializedStepMap &_reply)
      {
        ++asked;
        _reply = state;
        return true;
      };
  transport::Node node;
  ASSERT_TRUE(node.Advertise("/world/uwstate/state", answer));

  const std::string pulled = View(Scene(kRenderer));
  EXPECT_EQ(1, asked);
  EXPECT_EQ(0u, Differing(water, pulled))
      << "the water of the state was not drawn";
}

//////////////////////////////////////////////////
// While the state does not come the plugin draws nothing, the view as in
// air, and asks again, at most once a second; once it comes it draws the
// water.
TEST(UnderwaterRenderingState, AsksAgainUntilTheStateComes)
{
  const std::string water = View(Scene(std::string(kWaterOptics) + kRenderer));
  if (water.empty())
    GTEST_SKIP() << "nothing rendered: no GPU?";
  const std::string air = View(Scene(""));

  const msgs::SerializedStepMap state = StateWithWater();
  std::atomic<int> asked{0};
  std::atomic<bool> comes{false};
  std::function<bool(msgs::SerializedStepMap &)> answer =
      [&](msgs::SerializedStepMap &_reply)
      {
        ++asked;
        if (!comes)
          return false;
        _reply = state;
        return true;
      };
  transport::Node node;
  ASSERT_TRUE(node.Advertise("/world/uwstate/state", answer));

  using Clock = std::chrono::steady_clock;
  const auto start = Clock::now();
  const auto seconds = [&start]()
  {
    return std::chrono::duration<double>(Clock::now() - start).count();
  };
  Rendered world(Scene(kRenderer));
  EXPECT_EQ(0u, Differing(air, world.Next(4))) << "drawn without the water";
  while (asked < 3 && seconds() < 20.0)
    world.Step();
  ASSERT_EQ(3, asked) << "it did not ask again";
  // The second and the third each a second after the one before.
  EXPECT_GE(seconds(), 2.0);
  EXPECT_EQ(0u, Differing(air, world.Next(1))) << "drawn without the water";

  comes = true;
  while (asked < 4 && seconds() < 40.0)
    world.Step();
  ASSERT_EQ(4, asked);
  EXPECT_EQ(0u, Differing(water, world.Next(4)))
      << "the water of the state was not drawn";
  EXPECT_EQ(4, asked) << "asked again with the water there";
}
