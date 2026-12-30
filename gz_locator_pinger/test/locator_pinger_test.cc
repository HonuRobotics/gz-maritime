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
#include <gz/msgs/entity.pb.h>
#include <gz/msgs/entity_factory.pb.h>
#include <gz/msgs/param.pb.h>
#include <gz/msgs/pose.pb.h>
#include <gz/msgs/Utility.hh>

#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <utility>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <gz/common/Filesystem.hh>
#include <gz/common/TempDirectory.hh>
#include <gz/math/Helpers.hh>
#include <gz/transport/Node.hh>

#include <gz/sim/ServerConfig.hh>
#include <gz/sim/TestFixture.hh>

using namespace gz;
using namespace sim;

namespace
{
/// \brief The step of the test worlds, s.
constexpr double kStep{0.004};

/// \brief Full path of a test world.
/// \param[in] _file World file name, or an absolute path.
/// \return The path.
std::string World(const std::string &_file)
{
  // A path of its own, such as a copy in a temporary directory, as is.
  if (!_file.empty() && _file.front() == '/')
    return _file;
  return common::joinPaths(TEST_WORLD_DIR, _file);
}

/// \brief Steps for a span of simulation time.
/// \param[in] _seconds s.
/// \return Steps.
std::size_t Steps(double _seconds)
{
  return static_cast<std::size_t>(std::lround(_seconds / kStep));
}

/// \brief Every message published on a topic, in order.
class Readings
{
  /// \brief Subscribe.
  /// \param[in] _topic Topic.
  public: explicit Readings(const std::string &_topic)
  {
    this->node.Subscribe(_topic, &Readings::OnMsg, this);
  }

  /// \brief The messages so far.
  /// \return A copy.
  public: std::vector<msgs::Param> All()
  {
    const std::lock_guard<std::mutex> lock(this->mutex);
    return this->msgs;
  }

  /// \brief Forget the messages so far.
  public: void Clear()
  {
    const std::lock_guard<std::mutex> lock(this->mutex);
    this->msgs.clear();
  }

  /// \brief Wait for messages in flight, then count them.
  /// \return The count.
  public: std::size_t Count()
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    return this->All().size();
  }

  /// \brief Handler.
  /// \param[in] _msg Message.
  private: void OnMsg(const msgs::Param &_msg)
  {
    const std::lock_guard<std::mutex> lock(this->mutex);
    this->msgs.push_back(_msg);
  }

  /// \brief Node.
  private: transport::Node node;

  /// \brief Guards the messages.
  private: std::mutex mutex;

  /// \brief The messages.
  private: std::vector<msgs::Param> msgs;
};

/// \brief A double from a message.
/// \param[in] _msg Message.
/// \param[in] _key Key.
/// \return The value, NaN when missing.
double Get(const msgs::Param &_msg, const std::string &_key)
{
  const auto it = _msg.params().find(_key);
  if (it == _msg.params().end())
    return NAN;
  return it->second.double_value();
}

/// \brief A boolean from a message.
/// \param[in] _msg Message.
/// \param[in] _key Key.
/// \return The value, false when missing.
bool GetBool(const msgs::Param &_msg, const std::string &_key)
{
  const auto it = _msg.params().find(_key);
  return it != _msg.params().end() && it->second.bool_value();
}

/// \brief Seconds of a header stamp.
/// \param[in] _msg Message.
/// \return s.
double Stamp(const msgs::Param &_msg)
{
  return _msg.header().stamp().sec() + 1e-9 * _msg.header().stamp().nsec();
}

/// \brief Send a gz.msgs.Param with one number.
/// \param[in] _topic Topic.
/// \param[in] _key Key.
/// \param[in] _value Value.
void Send(const std::string &_topic, const std::string &_key, double _value)
{
  transport::Node node;
  auto pub = node.Advertise<msgs::Param>(_topic);
  for (int i = 0; i < 50 && !pub.HasConnections(); ++i)
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  msgs::Param msg;
  auto &any = (*msg.mutable_params())[_key];
  any.set_type(msgs::Any::DOUBLE);
  any.set_double_value(_value);
  pub.Publish(msg);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
}

/// \brief A world under test.
class PingerWorld
{
  /// \brief Load a world.
  /// \param[in] _file World file name.
  public: explicit PingerWorld(const std::string &_file)
    : fixture(World(_file))
  {
    this->fixture.Finalize();
  }

  /// \brief Load a world with a seed for gz-math's generator, as
  /// `gz sim --seed` gives one: the receivers' noise draws from it.
  /// \param[in] _file World file name.
  /// \param[in] _seed The seed.
  public: PingerWorld(const std::string &_file, unsigned int _seed)
    : fixture(Config(_file, _seed))
  {
    this->fixture.Finalize();
  }

  /// \brief A server configuration with a seed.
  /// \param[in] _file World file name.
  /// \param[in] _seed The seed.
  /// \return The configuration.
  private: static ServerConfig Config(const std::string &_file,
                                      unsigned int _seed)
  {
    ServerConfig config;
    config.SetSdfFile(World(_file));
    config.SetSeed(_seed);
    return config;
  }

  /// \brief Run a span of simulation time.
  /// \param[in] _seconds s.
  /// \return True on success.
  public: bool Run(double _seconds)
  {
    return this->fixture.Server()->Run(true, Steps(_seconds), false);
  }

  /// \brief The fixture.
  public: TestFixture fixture;
};
}

/// \brief Ask the world a service while it runs a moment: the server's own
/// thread serves it, so it must be stepping.
/// \param[in,out] _world The world.
/// \param[in] _service The service.
/// \param[in] _req The request.
/// \return True if the world took it.
template <typename Request>
bool Ask(PingerWorld &_world, const std::string &_service,
         const Request &_req)
{
  transport::Node node;
  msgs::Boolean rep;
  bool result{false};
  std::thread runner([&]() { _world.Run(0.1); });
  const bool answered = node.Request(_service, _req, 5000, rep, result);
  runner.join();
  return answered && result && rep.data();
}

/// \brief Remove a model from the pingers world.
/// \param[in,out] _world The world.
/// \param[in] _name The model.
/// \return True if the world took it.
bool Remove(PingerWorld &_world, const std::string &_name)
{
  msgs::Entity req;
  req.set_name(_name);
  req.set_type(msgs::Entity::MODEL);
  return Ask(_world, "/world/pingers/remove", req);
}

/// \brief Move a model of the pingers world.
/// \param[in,out] _world The world.
/// \param[in] _name The model.
/// \param[in] _x World x, m.
/// \param[in] _y World y, m.
/// \param[in] _z World z, m.
/// \param[in] _yaw rad.
/// \return True if the world took it.
bool Move(PingerWorld &_world, const std::string &_name, double _x,
          double _y, double _z, double _yaw)
{
  msgs::Pose req;
  req.set_name(_name);
  req.mutable_position()->set_x(_x);
  req.mutable_position()->set_y(_y);
  req.mutable_position()->set_z(_z);
  req.mutable_orientation()->set_w(std::cos(_yaw / 2));
  req.mutable_orientation()->set_z(std::sin(_yaw / 2));
  return Ask(_world, "/world/pingers/set_pose", req);
}

//////////////////////////////////////////////////
/// One reading per ping, from the pinger's direction in the receiver's
/// frame, after the travel time at the speed of sound.
TEST(LocatorPingerWorld, OneReadingPerPingFromThePingersDirection)
{
  Readings listener("/listener");
  PingerWorld world("pingers.sdf");
  ASSERT_TRUE(world.Run(5.0));
  const auto readings = listener.All();

  // Pings at 0, 1, 2, 3 and 4 s, each 0.1 s on its way.
  ASSERT_EQ(5u, readings.size());
  for (std::size_t i = 0; i < readings.size(); ++i)
  {
    const auto &r = readings[i];
    EXPECT_NEAR(GZ_PI / 2, Get(r, "bearing"), 1e-6);
    EXPECT_NEAR(0.0, Get(r, "elevation"), 1e-6);
    EXPECT_NEAR(150.0, Get(r, "range"), 1e-6);
    EXPECT_DOUBLE_EQ(30000.0, Get(r, "frequency"));
    EXPECT_NEAR(-20.0 * std::log10(150.0), Get(r, "amplitude"), 1e-6);
    EXPECT_TRUE(GetBool(r, "valid"));
    EXPECT_NEAR(static_cast<double>(i), Get(r, "emit_time"), 1e-9);
    // Stamped when the sound got there, 150 m at 1500 m/s, not at the
    // step that noticed it.
    EXPECT_NEAR(0.1, Stamp(r) - Get(r, "emit_time"), 1e-9);
    ASSERT_GT(r.header().data_size(), 0);
    EXPECT_EQ("listener/receiver", r.header().data(0).value(0));
  }
}

//////////////////////////////////////////////////
/// Out of band, out of range, out of the water and out of the field of
/// view, nothing is heard.
TEST(LocatorPingerWorld, BandMaxRangeWaterAndFieldOfView)
{
  Readings blinkered("/blinkered");
  Readings deaf("/deaf");
  Readings far("/far");
  Readings dry("/dry");
  PingerWorld world("pingers.sdf");
  ASSERT_TRUE(world.Run(3.0));
  EXPECT_EQ(0u, deaf.Count());
  EXPECT_EQ(0u, far.Count());
  EXPECT_EQ(0u, dry.Count());
  EXPECT_EQ(0u, blinkered.Count());
}

//////////////////////////////////////////////////
/// A receiver retuned on its set topic hears the band it moved to, and
/// reports neither the range nor the time the ping was sent, not having
/// been asked to; a pinger switched off on its set topic falls silent.
TEST(LocatorPingerWorld, SetTopicsRetuneAndSwitchOff)
{
  Readings deaf("/deaf");
  Readings listener("/listener");
  PingerWorld world("pingers.sdf");
  ASSERT_TRUE(world.Run(1.0));
  EXPECT_EQ(0u, deaf.Count());

  Send("/deaf/set", "frequency", 30000);
  ASSERT_TRUE(world.Run(2.0));
  EXPECT_EQ(2u, deaf.Count());
  for (const auto &r : deaf.All())
  {
    // 20 m north of the pinger, unturned: the pinger is to starboard.
    EXPECT_NEAR(-GZ_PI / 2, Get(r, "bearing"), 1e-6);
    EXPECT_TRUE(std::isnan(Get(r, "range")));
    EXPECT_TRUE(std::isnan(Get(r, "emit_time")));
  }

  Send("/world/pingers/locator_pinger/buoy/set", "active", 0);
  ASSERT_TRUE(world.Run(0.5));
  listener.Clear();
  ASSERT_TRUE(world.Run(3.0));
  EXPECT_EQ(0u, listener.Count());
}

//////////////////////////////////////////////////
/// The world publishes every pinger, where it is and how it is set.
TEST(LocatorPingerWorld, PingersGroundTruth)
{
  Readings truth("/world/pingers/locator_pinger/pingers");
  PingerWorld world("pingers.sdf");
  ASSERT_TRUE(world.Run(0.5));
  const auto all = truth.All();
  ASSERT_FALSE(all.empty());
  const auto &last = all.back();
  ASSERT_EQ(1, last.children_size());
  const auto &pinger = last.children(0);
  EXPECT_EQ("buoy", pinger.params().at("name").string_value());
  EXPECT_NEAR(0.0, Get(pinger, "x"), 1e-9);
  EXPECT_NEAR(-2.0, Get(pinger, "z"), 1e-9);
  EXPECT_DOUBLE_EQ(30000.0, Get(pinger, "frequency"));
  EXPECT_DOUBLE_EQ(500.0, Get(pinger, "max_range"));
  EXPECT_TRUE(GetBool(pinger, "active"));
}

//////////////////////////////////////////////////
/// The world publishes every receiver, its name, topic and band.
TEST(LocatorPingerWorld, ReceiversList)
{
  Readings list("/world/pingers/locator_pinger/receivers");
  PingerWorld world("pingers.sdf");
  ASSERT_TRUE(world.Run(0.5));
  const auto all = list.All();
  ASSERT_FALSE(all.empty());
  const auto &last = all.back();
  ASSERT_EQ(5, last.children_size());
  bool deaf{false};
  for (const auto &r : last.children())
  {
    const auto &p = r.params();
    if (p.at("topic").string_value() != "/deaf")
      continue;
    deaf = true;
    EXPECT_EQ("pingers::deaf::link::receiver", p.at("name").string_value());
    EXPECT_DOUBLE_EQ(40000.0, p.at("frequency").double_value());
    EXPECT_DOUBLE_EQ(1000.0, p.at("bandwidth").double_value());
  }
  EXPECT_TRUE(deaf);
}

//////////////////////////////////////////////////
/// A paused world still lists its pingers and receivers, so a GUI opened
/// before play finds them.
TEST(LocatorPingerWorld, ListsWhilePaused)
{
  Readings pingers("/world/pingers/locator_pinger/pingers");
  Readings receivers("/world/pingers/locator_pinger/receivers");
  Readings listener("/listener");
  PingerWorld world("pingers.sdf");
  // Paused and in the background: a paused run does not count steps.
  ASSERT_TRUE(world.fixture.Server()->Run(false, 0, true));
  for (int i = 0; i < 100 &&
       (pingers.All().empty() || receivers.All().empty()); ++i)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  world.fixture.Server()->Stop();
  ASSERT_GT(pingers.Count(), 0u);
  ASSERT_GT(receivers.Count(), 0u);
  EXPECT_EQ(1, pingers.All().back().children_size());
  EXPECT_EQ(5, receivers.All().back().children_size());
  // Nothing pings while paused.
  EXPECT_EQ(0u, listener.Count());
}

//////////////////////////////////////////////////
/// A pinger that takes the name of another is refused: the world lists two
/// pingers, not three.
TEST(LocatorPingerWorld, APingersNameIsItsOwn)
{
  Readings truth("/world/two_pingers/locator_pinger/pingers");
  PingerWorld world("two_pingers.sdf");
  ASSERT_TRUE(world.Run(0.1));
  ASSERT_GT(truth.Count(), 0u);
  EXPECT_EQ(2, truth.All().back().children_size());
}

//////////////////////////////////////////////////
/// A receiver on a model spawned while the world runs is found and hears.
TEST(LocatorPingerWorld, ReceiverSpawnedAtRunTime)
{
  Readings spawned("/spawned");
  PingerWorld world("pingers.sdf");
  ASSERT_TRUE(world.Run(0.2));

  const std::string sdf = R"(
    <sdf version="1.9" xmlns:gz="http://gazebosim.org/schema">
    <model name="spawned">
      <static>true</static>
      <pose>-30 0 -2 0 0 0</pose>
      <link name="link">
        <sensor name="receiver" type="custom" gz:type="acoustic_receiver">
          <topic>/spawned</topic>
        </sensor>
      </link>
    </model>
    </sdf>)";
  transport::Node node;
  msgs::EntityFactory req;
  req.set_sdf(sdf);
  msgs::Boolean rep;
  bool result{false};
  // The service is served by the server thread, so run it in the background.
  std::thread runner([&]() { world.Run(0.1); });
  ASSERT_TRUE(node.Request("/world/pingers/create", req, 5000, rep, result));
  runner.join();
  EXPECT_TRUE(result && rep.data());

  ASSERT_TRUE(world.Run(3.0));
  const auto readings = spawned.All();
  ASSERT_GE(readings.size(), 2u);
  // The pinger is 30 m ahead.
  EXPECT_NEAR(0.0, Get(readings.back(), "bearing"), 1e-6);
}

//////////////////////////////////////////////////
/// Two pingers on one period ping in turn, and are heard in turn; moved onto
/// the same offset they arrive together and spoil each other.
TEST(LocatorPingerWorld, InTurnThenOverlapping)
{
  Readings middle("/middle");
  PingerWorld world("two_pingers.sdf");
  ASSERT_TRUE(world.Run(3.0));
  auto readings = middle.All();
  // Pings at 0, 0.5, 1, 1.5, 2 and 2.5 s, alternately a and b.
  ASSERT_EQ(6u, readings.size());
  for (std::size_t i = 0; i < readings.size(); ++i)
  {
    EXPECT_TRUE(GetBool(readings[i], "valid"));
    EXPECT_NEAR(0.5 * static_cast<double>(i),
                Get(readings[i], "emit_time"), 1e-9);
    // a is to the south, b to the north.
    EXPECT_NEAR(i % 2 == 0 ? -GZ_PI / 2 : GZ_PI / 2,
                Get(readings[i], "bearing"), 1e-6);
  }

  Send("/world/two_pingers/locator_pinger/pinger_b/set", "offset", 0);
  ASSERT_TRUE(world.Run(0.5));
  middle.Clear();
  ASSERT_TRUE(world.Run(2.0));
  readings = middle.All();
  ASSERT_EQ(4u, readings.size());
  for (const auto &r : readings)
    EXPECT_FALSE(GetBool(r, "valid"));
}

//////////////////////////////////////////////////
/// Two pings overlap when the later one arrives while the earlier one still
/// sounds, on the times the sound gets there, not on the 4 ms steps that
/// notice it.
TEST(LocatorPingerWorld, OverlapIsOnArrivalTimes)
{
  Readings middle("/middle");
  PingerWorld world("two_pingers.sdf");
  const std::string a = "/world/two_pingers/locator_pinger/pinger_a/set";
  const std::string b = "/world/two_pingers/locator_pinger/pinger_b/set";

  // The readings of two seconds, once a change has settled.
  auto next = [&]()
  {
    EXPECT_TRUE(world.Run(0.5));
    middle.Clear();
    EXPECT_TRUE(world.Run(2.0));
    middle.Count();
    return middle.All();
  };
  auto valid = [](const std::vector<msgs::Param> &_readings)
  {
    std::size_t count{0};
    for (const auto &r : _readings)
      count += GetBool(r, "valid") ? 1 : 0;
    return count;
  };

  // 0.13 ms apart, inside one step, with 4 ms pulses: on top of each other.
  Send(b, "offset", 0.00013);
  auto readings = next();
  ASSERT_EQ(4u, readings.size());
  EXPECT_EQ(0u, valid(readings));
  EXPECT_NEAR(0.00013, Stamp(readings[1]) - Stamp(readings[0]), 1e-9);

  // 3.7 ms apart, noticed in two steps, still inside the 4 ms pulse.
  Send(b, "offset", 0.0037);
  readings = next();
  ASSERT_EQ(4u, readings.size());
  EXPECT_EQ(0u, valid(readings));

  // The earlier ping, a's, now lasts 1 ms and is over when b's arrives:
  // both are heard, however long b's lasts.
  Send(a, "pulse_length", 0.001);
  readings = next();
  ASSERT_EQ(4u, readings.size());
  EXPECT_EQ(4u, valid(readings));
}

//////////////////////////////////////////////////
/// A seeded run repeats: the world's `<seed>` drives the dropouts and the
/// outliers, and gz-math's seed, `gz sim --seed`, the noise, as for every
/// other sensor. The same two seeds hear the same pings with the same
/// values; another `<seed>` hears other pings; another gz-math seed hears
/// the same pings with other noise.
TEST(LocatorPingerWorld, SeededRunsRepeat)
{
  // What a run hears: when each ping was sent, and its bearing.
  using Run = std::vector<std::pair<double, double>>;
  auto run = [](const std::string &_file, unsigned int _seed = 5)
  {
    Readings readings("/seeded");
    {
      PingerWorld world(_file, _seed);
      EXPECT_TRUE(world.Run(10.0));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    Run out;
    for (const auto &r : readings.All())
    {
      out.emplace_back(Get(r, "emit_time"), Get(r, "bearing"));
      // The amplitude follows the same seed.
      out.emplace_back(Get(r, "emit_time"), Get(r, "amplitude"));
    }
    return out;
  };

  const Run first = run("seeded.sdf");
  const Run second = run("seeded.sdf");
  ASSERT_FALSE(first.empty());
  EXPECT_EQ(first, second);

  // Half the 40 pings are lost on average at 150 m of a 200 m max range whose
  // dropout starts half way, and the bearings are noisy.
  EXPECT_GT(first.size(), 2u * 5u);
  EXPECT_LT(first.size(), 2u * 35u);
  double spread{0.0};
  double loud{0.0};
  for (std::size_t i = 0; i + 1 < first.size(); i += 2)
  {
    spread = std::max(spread,
        std::abs(std::abs(first[i].second) - GZ_PI));
    // With its noise the amplitude no longer gives the 150 m away.
    loud = std::max(loud, std::abs(first[i + 1].second +
                                   20.0 * std::log10(150.0)));
  }
  EXPECT_GT(spread, 0.0);
  EXPECT_GT(loud, 0.5);

  // Another seed, the same world otherwise.
  std::ifstream in(World("seeded.sdf"));
  std::stringstream text;
  text << in.rdbuf();
  std::string sdf = text.str();
  const auto at = sdf.find("<seed>11</seed>");
  ASSERT_NE(std::string::npos, at);
  sdf.replace(at, 15, "<seed>12</seed>");
  const std::string other = common::joinPaths(
      common::tempDirectoryPath(), "locator_pinger_seeded_12.sdf");
  std::ofstream(other) << sdf;
  const Run third = run(other);
  EXPECT_NE(first, third);

  // Another gz-math seed, the same <seed>: the same pings heard, which the
  // world's seed decides, with other noise.
  const Run fourth = run("seeded.sdf", 6);
  ASSERT_EQ(first.size(), fourth.size());
  bool sameTimes = true;
  bool otherValues = false;
  for (std::size_t i = 0; i < first.size(); ++i)
  {
    sameTimes = sameTimes && first[i].first == fourth[i].first;
    otherValues = otherValues || first[i].second != fourth[i].second;
  }
  EXPECT_TRUE(sameTimes);
  EXPECT_TRUE(otherValues);
}

//////////////////////////////////////////////////
/// A dynamic bias steps with the time since the receiver's last reading:
/// with no spread and no fixed bias, the amplitude less the true one is the
/// bias, which starts at zero, then moves between two readings 0.25 s
/// apart by gz-sensors' sigma * sqrt(-tau / 2 * expm1(-2 * dt / tau)),
/// 0.3 * sqrt(50 * 0.005) = 0.15 dB. A step taken with the physics step
/// instead, 4 ms, would move it by 0.019 dB, and none by nothing.
TEST(LocatorPingerWorld, DynamicBiasDriftsBetweenReadings)
{
  Readings drifting("/drifting");
  {
    PingerWorld world("drifting.sdf", 5);
    ASSERT_TRUE(world.Run(10.0));
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  const auto readings = drifting.All();
  ASSERT_GT(readings.size(), 30u);

  const double truth = -20.0 * std::log10(100.0);
  std::vector<double> bias;
  for (const auto &r : readings)
    bias.push_back(Get(r, "amplitude") - truth);

  // The first reading has no time step, so no bias yet.
  EXPECT_NEAR(0.0, bias.front(), 1e-9);

  // Every later one has moved, by small steps.
  double sumSquares{0.0};
  for (std::size_t i = 1; i < bias.size(); ++i)
  {
    EXPECT_NE(0.0, bias[i]) << "reading " << i;
    const double step = bias[i] - bias[i - 1];
    EXPECT_LT(std::abs(step), 0.75) << "reading " << i;
    sumSquares += step * step;
  }
  const double rms = std::sqrt(sumSquares / (bias.size() - 1));
  EXPECT_GT(rms, 0.1);
  EXPECT_LT(rms, 0.2);
}

//////////////////////////////////////////////////
/// A world reset starts the pings again from time zero and drops the pings
/// still on their way: none sent before the reset arrives after it.
TEST(LocatorPingerWorld, ResetDropsPingsOnTheirWay)
{
  Readings listener("/listener");
  PingerWorld world("pingers.sdf");
  // Pings at 0, 1 and 2 s; the one sent at 2 s is still on its way, 0.1 s
  // from the receiver.
  ASSERT_TRUE(world.Run(2.05));
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  ASSERT_EQ(2u, listener.Count());
  listener.Clear();

  world.fixture.Server()->ResetAll();
  ASSERT_TRUE(world.Run(2.5));
  std::this_thread::sleep_for(std::chrono::milliseconds(200));

  // After the reset: the pings sent at 0, 1 and 2 s, once each, and not
  // the one sent at 2 s before it.
  const auto readings = listener.All();
  ASSERT_EQ(3u, readings.size());
  for (std::size_t i = 0; i < readings.size(); ++i)
  {
    EXPECT_NEAR(static_cast<double>(i), Get(readings[i], "emit_time"), 1e-6);
    const auto &stamp = readings[i].header().stamp();
    EXPECT_NEAR(i + 0.1, stamp.sec() + stamp.nsec() * 1e-9, 1e-6);
  }
}

//////////////////////////////////////////////////
/// A pinger on a model spawned while the world runs pings, is heard, and is
/// listed. It is 100 m north of the listener, which faces north, and pings
/// half a period after the buoy.
TEST(LocatorPingerWorld, PingerSpawnedAtRunTime)
{
  Readings listener("/listener");
  Readings truth("/world/pingers/locator_pinger/pingers");
  PingerWorld world("pingers.sdf");
  ASSERT_TRUE(world.Run(0.2));

  const std::string sdf = R"(
    <sdf version="1.9">
    <model name="late">
      <static>true</static>
      <pose>150 100 0 0 0 0</pose>
      <link name="link"/>
      <plugin filename="gz-maritime-locator-pinger-system"
              name="gz::sim::maritime::LocatorPinger">
        <pose>0 0 -2 0 0 0</pose>
        <frequency>30000</frequency>
        <period>1</period>
        <offset>0.5</offset>
      </plugin>
    </model>
    </sdf>)";
  msgs::EntityFactory req;
  req.set_sdf(sdf);
  ASSERT_TRUE(Ask(world, "/world/pingers/create", req));
  ASSERT_TRUE(world.Run(3.0));
  listener.Count();

  // Its pings, sent at 0.5, 1.5 and 2.5 s: dead ahead, 100 m away.
  int late{0};
  for (const auto &r : listener.All())
  {
    const double sent = Get(r, "emit_time");
    if (std::abs(sent - std::round(sent)) < 0.25)
      continue;
    ++late;
    EXPECT_NEAR(0.0, Get(r, "bearing"), 1e-6);
    EXPECT_NEAR(100.0, Get(r, "range"), 1e-6);
  }
  EXPECT_GE(late, 2);

  // And the world lists it.
  const auto lists = truth.All();
  ASSERT_FALSE(lists.empty());
  bool listed{false};
  for (const auto &p : lists.back().children())
    listed = listed || p.params().at("name").string_value() == "late";
  EXPECT_EQ(2, lists.back().children_size());
  EXPECT_TRUE(listed);
}

//////////////////////////////////////////////////
/// A pinger whose model is removed pings no more and is no longer listed;
/// the receivers carry on.
TEST(LocatorPingerWorld, RemovedPingerFallsSilent)
{
  Readings listener("/listener");
  Readings truth("/world/pingers/locator_pinger/pingers");
  PingerWorld world("pingers.sdf");
  // Pings at 0 and 1 s, both arrived.
  ASSERT_TRUE(world.Run(1.5));
  ASSERT_EQ(2u, listener.Count());

  ASSERT_TRUE(Remove(world, "buoy"));
  truth.Clear();
  ASSERT_TRUE(world.Run(2.5));

  // Nothing sent after the removal.
  for (const auto &r : listener.All())
    EXPECT_LT(Get(r, "emit_time"), 1.5);
  EXPECT_EQ(2u, listener.Count());
  ASSERT_GT(truth.Count(), 0u);
  EXPECT_EQ(0, truth.All().back().children_size());
}

//////////////////////////////////////////////////
/// A receiver whose model is removed is forgotten: no more readings and
/// no longer listed, while the others stay.
TEST(LocatorPingerWorld, RemovedReceiverIsForgotten)
{
  Readings listener("/listener");
  Readings list("/world/pingers/locator_pinger/receivers");
  PingerWorld world("pingers.sdf");
  // The ping at 0 s, arrived.
  ASSERT_TRUE(world.Run(0.5));
  ASSERT_EQ(1u, listener.Count());

  ASSERT_TRUE(Remove(world, "listener"));
  list.Clear();
  ASSERT_TRUE(world.Run(2.5));

  EXPECT_EQ(1u, listener.Count());
  ASSERT_GT(list.Count(), 0u);
  const auto lists = list.All();
  const auto &last = lists.back();
  EXPECT_EQ(4, last.children_size());
  for (const auto &r : last.children())
    EXPECT_NE("/listener", r.params().at("topic").string_value());
}

//////////////////////////////////////////////////
/// A pinger moves with its model and a receiver hears in its frame as it
/// moves. The buoy, moved 150 m north, is then 212 m from the listener at
/// 45 degrees to port; the listener, turned back to face east, has it at
/// 135 degrees.
TEST(LocatorPingerWorld, PingersAndReceiversMove)
{
  Readings listener("/listener");
  PingerWorld world("pingers.sdf");
  ASSERT_TRUE(world.Run(1.5));
  // The buoy floats at 0, its pinger 2 m under it; the listener is 2 m down.
  ASSERT_TRUE(Move(world, "buoy", 0.0, 150.0, 0.0, 0.0));
  ASSERT_TRUE(world.Run(1.9));
  ASSERT_TRUE(Move(world, "listener", 150.0, 0.0, -2.0, 0.0));
  ASSERT_TRUE(world.Run(1.9));
  listener.Count();

  const double diagonal = 150.0 * std::sqrt(2.0);
  int checked{0};
  for (const auto &r : listener.All())
  {
    const double sent = Get(r, "emit_time");
    SCOPED_TRACE(sent);
    double bearing{GZ_PI / 2};
    double range{150.0};
    if (sent > 3.5)
    {
      bearing = 3 * GZ_PI / 4;
      range = diagonal;
    }
    else if (sent > 1.5)
    {
      bearing = GZ_PI / 4;
      range = diagonal;
    }
    EXPECT_NEAR(bearing, Get(r, "bearing"), 1e-6);
    EXPECT_NEAR(range, Get(r, "range"), 1e-6);
    // The stamp is when it arrived, after the new distance.
    EXPECT_NEAR(sent + range / 1500.0, Stamp(r), 1e-6);
    ++checked;
  }
  // Pings at 0 to 5 s.
  EXPECT_EQ(6, checked);
}

//////////////////////////////////////////////////
/// The tests use fixed topics, so each process takes a partition of its
/// own: two copies run at the same time do not hear each other.
int main(int _argc, char **_argv)
{
  ::testing::InitGoogleTest(&_argc, _argv);
  const std::string partition =
      "gz_locator_pinger_test_" + std::to_string(::getpid());
  ::setenv("GZ_PARTITION", partition.c_str(), 1);
  return RUN_ALL_TESTS();
}
