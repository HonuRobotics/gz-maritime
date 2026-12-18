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

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/entity_factory.pb.h>
#include <gz/msgs/fluid_pressure.pb.h>
#include <gz/msgs/Utility.hh>

#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/common/Filesystem.hh>
#include <gz/transport/Node.hh>

#include <gz/sim/components/Gravity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/sim/Util.hh>
#include <spdlog/sinks/base_sink.h>

using namespace gz;
using namespace sim;

namespace
{
/// \brief Default pressure of the air on the surface, Pa.
constexpr double kSurfacePressure{101325.0};

/// \brief Default density of the water, kg/m^3.
constexpr double kDensity{1000.0};

/// \brief What the server logs, kept for the tests to read: the errors and
/// warnings of the system show nowhere else from outside.
class Log : public spdlog::sinks::base_sink<std::mutex>
{
  /// \brief How many messages so far contain a text.
  /// \param[in] _part The text to look for.
  /// \return The count.
  public: std::size_t Count(const std::string &_part)
  {
    const std::lock_guard<std::mutex> lock(this->mutex_);
    std::size_t n{0};
    for (const auto &line : this->lines)
      n += line.find(_part) != std::string::npos;
    return n;
  }

  // Documentation inherited
  protected: void sink_it_(const spdlog::details::log_msg &_msg) override
  {
    this->lines.emplace_back(_msg.payload.data(), _msg.payload.size());
  }

  // Documentation inherited
  protected: void flush_() override {}

  /// \brief The messages.
  private: std::vector<std::string> lines;
};

/// \brief The sink every test reads, added in main.
std::shared_ptr<Log> gLog;

/// \brief Every message published on a topic, in order.
class Readings
{
  /// \brief Subscribe.
  /// \param[in] _topic Topic.
  public: explicit Readings(const std::string &_topic)
  {
    this->node.Subscribe(_topic, &Readings::OnMsg, this);
  }

  /// \brief Wait for a number of messages.
  /// \param[in] _count How many to wait for.
  /// \return The messages so far, fewer than asked if they never came.
  public: std::vector<msgs::FluidPressure> Wait(std::size_t _count)
  {
    for (int i = 0; i < 250; ++i)
    {
      {
        const std::lock_guard<std::mutex> lock(this->mutex);
        if (this->msgs.size() >= _count)
          return this->msgs;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    const std::lock_guard<std::mutex> lock(this->mutex);
    return this->msgs;
  }

  /// \brief Handler.
  /// \param[in] _msg Message.
  private: void OnMsg(const msgs::FluidPressure &_msg)
  {
    const std::lock_guard<std::mutex> lock(this->mutex);
    this->msgs.push_back(_msg);
  }

  /// \brief Transport node.
  private: transport::Node node;

  /// \brief Guards the messages.
  private: std::mutex mutex;

  /// \brief The messages.
  private: std::vector<msgs::FluidPressure> msgs;
};

/// \brief A test world, and the magnitude of its gravity.
class PressureWorld
{
  /// \brief Load a test world, with a seed so its noise repeats.
  /// \param[in] _file World file name.
  public: explicit PressureWorld(const std::string &_file)
    : PressureWorld(Config(_file))
  {
  }

  /// \brief Load a world.
  /// \param[in] _config The server configuration.
  public: explicit PressureWorld(const ServerConfig &_config)
    : fixture(_config)
  {
    this->fixture.OnPostUpdate([this](const UpdateInfo &,
        const EntityComponentManager &_ecm)
    {
      if (const auto *g = _ecm.Component<components::Gravity>(
          worldEntity(_ecm)))
      {
        this->gravity = g->Data().Length();
      }
    });
    this->fixture.Finalize();
  }

  /// \brief Run some steps.
  /// \param[in] _steps Steps.
  /// \return True on success.
  public: bool Run(std::size_t _steps)
  {
    return this->fixture.Server()->Run(true, _steps, false);
  }

  /// \brief The pressure the world has at a depth.
  /// \param[in] _depth m below the surface.
  /// \param[in] _density Density of its water, kg/m^3.
  /// \param[in] _surfacePressure Pressure of the air on its surface, Pa.
  /// \return Pa.
  public: double At(double _depth, double _density = kDensity,
                    double _surfacePressure = kSurfacePressure) const
  {
    return _surfacePressure + _density * this->gravity * _depth;
  }

  /// \brief The server configuration of a test world.
  /// \param[in] _file World file name.
  /// \return The configuration.
  private: static ServerConfig Config(const std::string &_file)
  {
    ServerConfig config;
    config.SetSdfFile(common::joinPaths(TEST_WORLD_DIR, _file));
    config.SetSeed(1u);
    return config;
  }

  /// \brief The fixture.
  public: TestFixture fixture;

  /// \brief Magnitude of the world's gravity after the last step, m/s^2.
  public: double gravity{0.0};
};

/// \brief A value in a header.
/// \param[in] _header Header.
/// \param[in] _key Its key, such as frame_id or seq.
/// \return The value, empty if none.
std::string HeaderValue(const msgs::Header &_header, const std::string &_key)
{
  for (const auto &d : _header.data())
  {
    if (d.key() == _key && d.value_size() > 0)
      return d.value(0);
  }
  return {};
}

/// \brief The simulation time a reading is stamped with.
/// \param[in] _msg The reading.
/// \return Seconds.
double Stamp(const msgs::FluidPressure &_msg)
{
  return msgs::Convert(_msg.header().stamp()).count() * 1e-9;
}

/// \brief A world of fresh water with one static sensor 10 m down that
/// publishes every step on /plain/pressure, under the plugin blocks given.
/// \param[in] _plugins The water pressure plugin blocks.
/// \return The server configuration.
ServerConfig PlainWorld(const std::string &_plugins)
{
  ServerConfig config;
  config.SetSdfString(R"(<?xml version="1.0"?>
<sdf version="1.9" xmlns:gz="http://gazebosim.org/schema">
  <world name="plain">
    <physics name="fast" type="dart">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>0</real_time_factor>
    </physics>
    )" + _plugins + R"(
    <model name="deep">
      <static>true</static>
      <pose>0 0 -10 0 0 0</pose>
      <link name="link">
        <sensor name="pressure" type="custom" gz:type="water_pressure">
          <topic>/plain/pressure</topic>
        </sensor>
      </link>
    </model>
  </world>
</sdf>)");
  return config;
}

/// \brief A water pressure plugin block.
/// \param[in] _inner What goes inside it.
/// \param[in] _filename The library, as the world names it.
/// \return The block.
std::string Plugin(const std::string &_inner,
    const std::string &_filename = "gz-maritime-water-pressure-system")
{
  return "<plugin filename=\"" + _filename +
         "\" name=\"gz::sim::maritime::WaterPressure\">" + _inner +
         "</plugin>";
}
}  // namespace

/////////////////////////////////////////////////
/// A sensor 10 m down reads the air on the surface plus the weight of 10 m
/// of water, at its rate, stamped with its frame id.
TEST(WaterPressure, ReadsTheDepth)
{
  Readings readings("/deep/pressure");
  PressureWorld world("water_pressure.sdf");
  // One second, at 50 Hz.
  ASSERT_TRUE(world.Run(500));

  const auto msgs = readings.Wait(50);
  ASSERT_GT(world.gravity, 9.0);
  EXPECT_NEAR(50.0, static_cast<double>(msgs.size()), 1.0);
  ASSERT_FALSE(msgs.empty());
  EXPECT_NEAR(world.At(10.0), msgs.back().pressure(), 1e-6);
  EXPECT_DOUBLE_EQ(0.0, msgs.back().variance());
  EXPECT_EQ("deep/pressure", HeaderValue(msgs.back().header(), "frame_id"));
  EXPECT_GT(Stamp(msgs.back()), 0.0);
}

/////////////////////////////////////////////////
/// A sensor above the water reads the air on the surface.
TEST(WaterPressure, AboveTheWater)
{
  Readings readings("/above/pressure");
  PressureWorld world("water_pressure.sdf");
  ASSERT_TRUE(world.Run(10));

  const auto msgs = readings.Wait(10);
  ASSERT_EQ(10u, msgs.size());
  EXPECT_NEAR(kSurfacePressure, msgs.back().pressure(), 1e-6);
}

/////////////////////////////////////////////////
/// The standard <noise> under <gz:water_pressure> spreads the pressure by
/// its standard deviation around the true one, and gives the variance.
TEST(WaterPressure, NoiseFromTheSensorsOwnBlock)
{
  Readings readings("/noisy/pressure");
  PressureWorld world("water_pressure.sdf");
  ASSERT_TRUE(world.Run(2000));

  const auto msgs = readings.Wait(2000);
  ASSERT_EQ(2000u, msgs.size());
  double sum{0.0};
  double sumSq{0.0};
  for (const auto &msg : msgs)
  {
    const double e = msg.pressure() - world.At(10.0);
    sum += e;
    sumSq += e * e;
    EXPECT_DOUBLE_EQ(2500.0, msg.variance());
  }
  const double n = static_cast<double>(msgs.size());
  const double mean = sum / n;
  EXPECT_NEAR(0.0, mean, 5.0);
  EXPECT_NEAR(50.0, std::sqrt(sumSq / n - mean * mean), 5.0);
}

/////////////////////////////////////////////////
/// A sensor in a nested model is found, at the depth its chain of poses
/// puts it, with a topic and a frame id from its scoped name.
TEST(WaterPressure, NestedModel)
{
  Readings readings("/world/water_pressure/model/outer/model/inner/link/link"
                    "/sensor/pressure/water_pressure");
  PressureWorld world("water_pressure.sdf");
  ASSERT_TRUE(world.Run(10));

  const auto msgs = readings.Wait(10);
  ASSERT_EQ(10u, msgs.size());
  EXPECT_NEAR(world.At(6.0), msgs.back().pressure(), 1e-6);
  EXPECT_EQ("outer::inner::link::pressure", HeaderValue(msgs.back().header(), "frame_id"));
}

/////////////////////////////////////////////////
/// The world sets the density of its water, where its surface is and the
/// pressure on it, and the reading takes the world's own gravity.
TEST(WaterPressure, WorldParameters)
{
  Readings readings("/sea/pressure");
  PressureWorld world("sea.sdf");
  ASSERT_TRUE(world.Run(10));

  const auto msgs = readings.Wait(10);
  ASSERT_EQ(10u, msgs.size());
  EXPECT_NEAR(9.81, world.gravity, 1e-9);
  EXPECT_NEAR(world.At(5.0, 1025.0, 100000.0), msgs.back().pressure(), 1e-6);
}

/////////////////////////////////////////////////
/// A sensor follows its link: one falling freely from the surface is
/// 0.5 g t^2 down.
TEST(WaterPressure, FollowsItsLink)
{
  Readings readings("/sinking/pressure");
  PressureWorld world("water_pressure.sdf");
  ASSERT_TRUE(world.Run(500));

  const auto msgs = readings.Wait(500);
  ASSERT_EQ(500u, msgs.size());
  const double t = Stamp(msgs.back());
  EXPECT_NEAR(1.0, t, 1e-9);
  const double depth = 0.5 * world.gravity * t * t;
  // The physics integrates in steps, so the depth is off by a step's worth.
  EXPECT_NEAR(world.At(depth), msgs.back().pressure(),
              0.01 * (world.At(depth) - kSurfacePressure));
}

/////////////////////////////////////////////////
/// A sensor on a model spawned while the world runs is found and read, even
/// with the water pressure system listed before the one that spawns it.
TEST(WaterPressure, SpawnedAtRunTime)
{
  Readings readings("/spawned/pressure");
  PressureWorld world("water_pressure.sdf");
  ASSERT_TRUE(world.Run(10));

  msgs::EntityFactory req;
  req.set_sdf(R"(<?xml version="1.0"?>
<sdf version="1.9" xmlns:gz="http://gazebosim.org/schema">
  <model name="spawned">
    <static>true</static>
    <link name="link">
      <sensor name="pressure" type="custom" gz:type="water_pressure">
        <topic>/spawned/pressure</topic>
      </sensor>
    </link>
  </model>
</sdf>)");
  req.set_allow_renaming(false);
  req.mutable_pose()->mutable_position()->set_z(-3.0);
  transport::Node node;
  msgs::Boolean rep;
  bool result{false};
  ASSERT_TRUE(node.Request("/world/water_pressure/create", req, 5000, rep,
                           result));
  ASSERT_TRUE(result && rep.data());

  ASSERT_TRUE(world.Run(100));
  const auto msgs = readings.Wait(1);
  ASSERT_FALSE(msgs.empty()) << "the spawned sensor never published";
  EXPECT_NEAR(world.At(3.0), msgs.back().pressure(), 1e-6);
}

/////////////////////////////////////////////////
/// A density that is not a finite number above zero, or a surface z or
/// pressure that is not a finite number, is an error that names the
/// parameter, and the default stays.
TEST(WaterPressure, RefusesBadParameters)
{
  struct Case
  {
    std::string name;
    std::string value;
  };
  const std::vector<Case> cases{
      {"density", "heavy"}, {"density", "-1000"}, {"density", "0"},
      {"density", "nan"}, {"density", "inf"}, {"surface_z", "inf"},
      {"surface_z", "2 m"}, {"surface_pressure", "nan"},
      {"surface_pressure", "air"}};
  for (const auto &c : cases)
  {
    SCOPED_TRACE("<" + c.name + ">" + c.value);
    const std::string tag = "<" + c.name + "> [" + c.value + "]";
    const std::size_t before = gLog->Count(tag);
    Readings readings("/plain/pressure");
    PressureWorld world(PlainWorld(
        Plugin("<" + c.name + ">" + c.value + "</" + c.name + ">")));
    ASSERT_TRUE(world.Run(1));

    const auto msgs = readings.Wait(1);
    ASSERT_EQ(1u, msgs.size());
    EXPECT_NEAR(world.At(10.0), msgs.back().pressure(), 1e-6);
    EXPECT_EQ(before + 1, gLog->Count(tag));
  }
}

/////////////////////////////////////////////////
/// The system loaded twice in a world, under two spellings of its library,
/// is warned about once; loaded once, not at all.
TEST(WaterPressure, WarnsOnASecondCopy)
{
  const std::string warning = "loads this system more than once";
  const std::size_t before = gLog->Count(warning);
  {
    PressureWorld world(PlainWorld(Plugin("")));
    ASSERT_TRUE(world.Run(1));
  }
  EXPECT_EQ(before, gLog->Count(warning));

  Readings readings("/plain/pressure");
  PressureWorld world(PlainWorld(Plugin("") +
      Plugin("", "libgz-maritime-water-pressure-system.so")));
  ASSERT_TRUE(world.Run(1));
  EXPECT_EQ(before + 1, gLog->Count(warning));
  // Each copy publishes.
  EXPECT_EQ(2u, readings.Wait(2).size());
}

/////////////////////////////////////////////////
/// A reset world starts the stamps again and the readings go on, of the
/// poses the reset put back.
TEST(WaterPressure, Reset)
{
  Readings deep("/deep/pressure");
  Readings sinking("/sinking/pressure");
  PressureWorld world("water_pressure.sdf");
  ASSERT_TRUE(world.Run(100));
  world.fixture.Server()->ResetAll();
  ASSERT_TRUE(world.Run(50));

  // Where the stamps go back: the first reading after the reset.
  auto restart = [](const std::vector<msgs::FluidPressure> &_msgs)
  {
    std::size_t at{0};
    for (std::size_t i = 1; i < _msgs.size(); ++i)
    {
      if (Stamp(_msgs[i]) < Stamp(_msgs[i - 1]))
      {
        EXPECT_EQ(0u, at) << "the stamps went back twice";
        at = i;
      }
    }
    return at;
  };

  // 0.2 s at 50 Hz, then at least 0.04 s again.
  const auto deepMsgs = deep.Wait(13);
  ASSERT_GE(deepMsgs.size(), 13u);
  const std::size_t d = restart(deepMsgs);
  ASSERT_GT(d, 0u) << "the stamps never went back";
  EXPECT_NEAR(0.2, Stamp(deepMsgs[d - 1]), 1e-9);
  EXPECT_NEAR(0.002, Stamp(deepMsgs[d]), 1e-9);
  EXPECT_NEAR(0.02, Stamp(deepMsgs[d + 1]), 1e-9);
  EXPECT_EQ("0", HeaderValue(deepMsgs[d].header(), "seq"));
  EXPECT_NEAR(world.At(10.0), deepMsgs.back().pressure(), 1e-6);

  // The sinking sensor falls from the surface again.
  const auto sinkingMsgs = sinking.Wait(140);
  ASSERT_GE(sinkingMsgs.size(), 140u);
  const std::size_t s = restart(sinkingMsgs);
  ASSERT_GE(s, 100u) << "the stamps never went back";
  EXPECT_NEAR(0.002, Stamp(sinkingMsgs[s]), 1e-9);
  EXPECT_LT(sinkingMsgs[s].pressure(), sinkingMsgs[s - 1].pressure());
  EXPECT_LT(sinkingMsgs.back().pressure(), sinkingMsgs[s - 1].pressure());
  EXPECT_GT(sinkingMsgs.back().pressure(), sinkingMsgs[s].pressure());
}

/////////////////////////////////////////////////
/// A model removed while the world runs takes its sensor with it; the
/// others go on.
TEST(WaterPressure, RemovedModel)
{
  Readings deep("/deep/pressure");
  Readings above("/above/pressure");
  PressureWorld world("water_pressure.sdf");
  // At 50 Hz: readings at 0.002 s and 0.02 s, none due before 0.04 s.
  ASSERT_TRUE(world.Run(10));
  ASSERT_TRUE(world.fixture.Server()->RequestRemoveEntity("deep"));
  // Ten more readings, had it stayed.
  ASSERT_TRUE(world.Run(100));

  EXPECT_EQ(110u, above.Wait(110).size());
  const auto msgs = deep.Wait(3);
  ASSERT_EQ(2u, msgs.size());
  EXPECT_NEAR(0.02, Stamp(msgs.back()), 1e-9);
}

/////////////////////////////////////////////////
/// A sensor publishes only while somebody listens: a subscriber that comes
/// late gets the first reading the sensor sent, at the next step.
TEST(WaterPressure, PublishesOnlyWhileListened)
{
  PressureWorld world("water_pressure.sdf");
  ASSERT_TRUE(world.Run(50));

  Readings readings("/above/pressure");
  ASSERT_TRUE(world.Run(10));
  const auto msgs = readings.Wait(10);
  ASSERT_EQ(10u, msgs.size());
  EXPECT_EQ("0", HeaderValue(msgs.front().header(), "seq"));
  EXPECT_NEAR(0.102, Stamp(msgs.front()), 1e-9);
}

/////////////////////////////////////////////////
/// Each run of the test keeps to a partition of its own, so its fixed topics
/// stay apart from any other simulation on the machine, and keeps the
/// server's warnings and errors for the tests to read.
int main(int _argc, char **_argv)
{
  ::testing::InitGoogleTest(&_argc, _argv);
  const std::string partition =
      "gz_water_pressure_test_" + std::to_string(::getpid());
  ::setenv("GZ_PARTITION", partition.c_str(), 1);
  common::Console::SetVerbosity(2);
  gLog = std::make_shared<Log>();
  common::Console::Root().RawLogger().sinks().push_back(gLog);
  return RUN_ALL_TESTS();
}
