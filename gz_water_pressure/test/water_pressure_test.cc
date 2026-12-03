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
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <gz/common/Filesystem.hh>
#include <gz/transport/Node.hh>

#include <gz/sim/components/Gravity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/sim/Util.hh>

using namespace gz;
using namespace sim;

namespace
{
/// \brief Default pressure of the air on the surface, Pa.
constexpr double kSurfacePressure{101325.0};

/// \brief Default density of the water, kg/m^3.
constexpr double kDensity{1000.0};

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
  /// \brief Load a world, with a seed so its noise repeats.
  /// \param[in] _file World file name.
  public: explicit PressureWorld(const std::string &_file)
    : fixture(Config(_file))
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

/// \brief The frame id in a header.
/// \param[in] _header Header.
/// \return The frame id, empty if none.
std::string FrameId(const msgs::Header &_header)
{
  for (const auto &d : _header.data())
  {
    if (d.key() == "frame_id" && d.value_size() > 0)
      return d.value(0);
  }
  return {};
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
  EXPECT_EQ("deep/pressure", FrameId(msgs.back().header()));
  EXPECT_GT(msgs::Convert(msgs.back().header().stamp()).count(), 0);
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
  EXPECT_EQ("outer::inner::link::pressure", FrameId(msgs.back().header()));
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
  const double t =
      msgs::Convert(msgs.back().header().stamp()).count() * 1e-9;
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
/// Each run of the test keeps to a partition of its own, so its fixed topics
/// stay apart from any other simulation on the machine.
int main(int _argc, char **_argv)
{
  ::testing::InitGoogleTest(&_argc, _argv);
  const std::string partition =
      "gz_water_pressure_test_" + std::to_string(::getpid());
  ::setenv("GZ_PARTITION", partition.c_str(), 1);
  return RUN_ALL_TESTS();
}
