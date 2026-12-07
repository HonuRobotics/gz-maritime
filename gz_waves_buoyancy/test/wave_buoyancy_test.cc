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

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/common/Filesystem.hh>
#include <gz/math/Helpers.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/entity.pb.h>
#include <gz/msgs/entity_plugin_v.pb.h>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/World.hh>
#include <gz/transport/Node.hh>
#include <spdlog/sinks/base_sink.h>

#include "gz/sim/components/WaveCoupling.hh"
#include "gz/sim/components/Wavefield.hh"
#include "gz/sim/waves/Eval.hh"

using namespace gz;
using namespace sim;

namespace
{
/// \brief The step of the test worlds, s.
constexpr double kStep{0.002};

/// \brief Where the box's centre rests on still water: half its 0.4 m
/// height above a draft of 200 / 1025 m.
const double kRest{0.2 - 200.0 / 1025.0};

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

/// \brief One model at one step.
struct Sample
{
  /// \brief Simulation time, s.
  public: double t{0.0};

  /// \brief The model's world pose.
  public: math::Pose3d pose;

  /// \brief The drawn surface over the model's origin, world z.
  public: double eta{0.0};

  /// \brief The surface's slope along x there.
  public: double slope{0.0};
};

/// \brief Correlation of two series.
/// \param[in] _a One.
/// \param[in] _b The other.
/// \return Pearson's correlation.
double Correlation(const std::vector<double> &_a,
                   const std::vector<double> &_b)
{
  const double n = static_cast<double>(_a.size());
  double sa{0}, sb{0}, saa{0}, sbb{0}, sab{0};
  for (std::size_t i = 0; i < _a.size(); ++i)
  {
    sa += _a[i];
    sb += _b[i];
    saa += _a[i] * _a[i];
    sbb += _b[i] * _b[i];
    sab += _a[i] * _b[i];
  }
  const double va = saa / n - (sa / n) * (sa / n);
  const double vb = sbb / n - (sb / n) * (sb / n);
  return (sab / n - (sa / n) * (sb / n)) / std::sqrt(va * vb);
}

/// \brief Standard deviation of a series.
/// \param[in] _a The series.
/// \return Its standard deviation.
double Deviation(const std::vector<double> &_a)
{
  const double n = static_cast<double>(_a.size());
  double s{0}, ss{0};
  for (double v : _a)
  {
    s += v;
    ss += v * v;
  }
  return std::sqrt(std::max(0.0, ss / n - (s / n) * (s / n)));
}

/// \brief A world under test, its models sampled every step.
class WaveWorld
{
  /// \brief Load a world.
  /// \param[in] _file World file name.
  public: explicit WaveWorld(const std::string &_file)
    : fixture(common::joinPaths(TEST_WORLD_DIR, _file))
  {
    this->fixture.OnPostUpdate(
        [this](const UpdateInfo &_info, const EntityComponentManager &_ecm)
        {
          const Entity world = _ecm.EntityByComponents(components::World());
          this->coupled = _ecm.EntityHasComponentType(world,
              components::WaveCoupling::typeId);
          const auto *field = _ecm.Component<components::Wavefield>(world);
          const double t =
              std::chrono::duration<double>(_info.simTime).count();
          _ecm.Each<components::Model, components::Name>(
              [&](const Entity &_model, const components::Model *,
                  const components::Name *_name) -> bool
              {
                Sample s;
                s.t = t;
                s.pose = worldPose(_model, _ecm);
                if (field)
                {
                  const double x = s.pose.Pos().X();
                  const double y = s.pose.Pos().Y();
                  s.eta = waves::SurfaceHeight(field->Data(), x, y, t);
                  s.slope =
                      (waves::SurfaceHeight(field->Data(), x + 0.05, y, t) -
                       waves::SurfaceHeight(field->Data(), x - 0.05, y, t)) /
                      0.1;
                }
                this->samples[_name->Data()].push_back(s);
                return true;
              });
        });
    this->fixture.Finalize();
  }

  /// \brief Run a span of simulation time.
  /// \param[in] _seconds s.
  /// \return True on success.
  public: bool Run(double _seconds)
  {
    return this->fixture.Server()->Run(
        true, static_cast<std::size_t>(std::lround(_seconds / kStep)), false);
  }

  /// \brief A model's samples from a time on.
  /// \param[in] _model The model's name.
  /// \param[in] _from s.
  /// \return The samples.
  public: std::vector<Sample> From(const std::string &_model,
                                   double _from) const
  {
    std::vector<Sample> out;
    const auto it = this->samples.find(_model);
    if (it == this->samples.end())
      return out;
    for (const auto &s : it->second)
    {
      if (s.t >= _from)
        out.push_back(s);
    }
    return out;
  }

  /// \brief The fixture.
  public: TestFixture fixture;

  /// \brief Every step, by model.
  public: std::map<std::string, std::vector<Sample>> samples;

  /// \brief Whether the world carried the wave coupling's tag at the last
  /// step.
  public: bool coupled{false};
};

/// \brief The heave of a floating box against the surface over it.
/// \param[in] _samples The box's samples.
/// \param[out] _heave Its centre's height over its rest.
/// \param[out] _eta The surface's.
void Heave(const std::vector<Sample> &_samples, std::vector<double> &_heave,
           std::vector<double> &_eta)
{
  for (const auto &s : _samples)
  {
    _heave.push_back(s.pose.Pos().Z() - kRest);
    _eta.push_back(s.eta);
  }
}
}  // namespace

//////////////////////////////////////////////////
/// On still water a floating box rests at the draft its weight gives, as
/// with the flat buoyancy, and level.
TEST(WaveBuoyancy, StillWaterRestsAtTheFlatDraft)
{
  WaveWorld world("flat.sdf");
  ASSERT_TRUE(world.Run(4.0));
  const auto box = world.From("floater", 0.0);
  ASSERT_FALSE(box.empty());
  EXPECT_NEAR(kRest, box.back().pose.Pos().Z(), 0.01);
  EXPECT_NEAR(0.0, box.back().pose.Rot().Euler().Y(), 1e-3);
}

//////////////////////////////////////////////////
/// The buoyancy acts where the displaced water is, not at the centre of
/// mass: a box heavy forward trims bow down, about the angle its
/// metacentric height gives, and a box whose shape and centre of mass are
/// both off its link origin floats level, as the first.
TEST(WaveBuoyancy, MomentsAboutTheCentreOfMass)
{
  WaveWorld world("flat.sdf");
  ASSERT_TRUE(world.Run(6.0));

  // Undamped, the trimmed box rocks about its trim: take the mean.
  const auto trimmed = world.From("trimmed", 2.0);
  ASSERT_FALSE(trimmed.empty());
  double pitch{0.0};
  for (const auto &s : trimmed)
    pitch += s.pose.Rot().Euler().Y();
  pitch /= static_cast<double>(trimmed.size());
  // atan(0.03 / 0.325) = 0.092 rad; positive pitch puts +x down.
  EXPECT_NEAR(0.092, pitch, 0.02);

  const auto offset = world.From("offset", 0.0);
  ASSERT_FALSE(offset.empty());
  for (const auto &s : offset)
  {
    ASSERT_NEAR(0.0, s.pose.Rot().Euler().X(), 1e-3) << s.t;
    ASSERT_NEAR(0.0, s.pose.Rot().Euler().Y(), 1e-3) << s.t;
  }
  EXPECT_NEAR(kRest, offset.back().pose.Pos().Z(), 0.01);
}

//////////////////////////////////////////////////
/// The air holds up a body as heavy as the air it displaces.
TEST(WaveBuoyancy, TheAirDisplacedPushesToo)
{
  WaveWorld world("flat.sdf");
  ASSERT_TRUE(world.Run(4.0));
  const auto balloon = world.From("balloon", 0.0);
  ASSERT_FALSE(balloon.empty());
  EXPECT_NEAR(5.0, balloon.back().pose.Pos().Z(), 0.01);
}

//////////////////////////////////////////////////
/// With the flat buoyancy in the world too, the wave buoyancy steps aside:
/// the box floats once, at the flat draft, not on twice the water.
TEST(WaveBuoyancy, StepsAsideForTheFlatBuoyancy)
{
  WaveWorld world("both.sdf");
  ASSERT_TRUE(world.Run(4.0));
  const auto box = world.From("floater", 0.0);
  ASSERT_FALSE(box.empty());
  for (const auto &s : box)
    ASSERT_LT(s.pose.Pos().Z(), kRest + 0.02) << s.t;
  EXPECT_NEAR(kRest, box.back().pose.Pos().Z(), 0.01);
}

//////////////////////////////////////////////////
/// On a long wave a floating box rises and falls with the surface above
/// it, and pitches with its slope.
TEST(WaveBuoyancy, ABoxRidesAndPitchesWithTheWave)
{
  WaveWorld world("waves.sdf");
  ASSERT_TRUE(world.Run(16.0));

  // After the wave has ramped in.
  const auto box = world.From("floater", 8.0);
  ASSERT_GT(box.size(), 1000u);
  std::vector<double> heave, eta, pitch, slope;
  Heave(box, heave, eta);
  for (const auto &s : box)
  {
    pitch.push_back(s.pose.Rot().Euler().Y());
    // The surface rising towards +x lifts the bow: a negative pitch.
    slope.push_back(-std::atan(s.slope));
  }

  // The surface moves: a wave about 0.3 m high, 0.21 m standard deviation.
  EXPECT_GT(Deviation(eta), 0.15);
  // The box follows it, in phase and about as far.
  EXPECT_GT(Correlation(heave, eta), 0.9);
  EXPECT_NEAR(1.0, Deviation(heave) / Deviation(eta), 0.3);

  // And tilts with it: a 25 m wave 0.3 m high slopes 4 degrees at most.
  // The water pushes straight up, so the box heels further than the slope:
  // by BM / GM statically, its centre of mass being above its centre of
  // buoyancy, and a little more for the wave's period against its own.
  const double draft = 200.0 / 1025.0;
  const double bm = (1.0 / 12.0) / draft;
  const double gm = bm - (kRest + draft / 2.0);
  const double natural = 200.0 * 9.80665 * gm / 19.3;
  const double forcing = std::pow(2.0 * GZ_PI / 4.0, 2);
  const double gain = bm / gm / (1.0 - forcing / natural);
  EXPECT_GT(Deviation(slope), 0.03);
  EXPECT_GT(Correlation(pitch, slope), 0.98);
  EXPECT_NEAR(gain, Deviation(pitch) / Deviation(slope), 0.1);
}

//////////////////////////////////////////////////
/// The pressure under a wave is not modelled: a neutral sphere 3 m under
/// the surface stays put, where it would orbit about 0.14 m in a real
/// wave. A limit of the model, held here so a change to it is seen.
TEST(WaveBuoyancy, ASunkenSphereFeelsOnlyStillWater)
{
  WaveWorld world("waves.sdf");
  ASSERT_TRUE(world.Run(16.0));
  const auto sphere = world.From("sinker", 0.0);
  ASSERT_FALSE(sphere.empty());
  for (const auto &s : sphere)
    ASSERT_NEAR(-3.0, s.pose.Pos().Z(), 0.02) << s.t;
}

//////////////////////////////////////////////////
/// On the FFT engine's sea, read at its own update rate, the box rides the
/// drawn surface too.
TEST(WaveBuoyancy, ABoxRidesTheFftSea)
{
  WaveWorld world("fft.sdf");
  ASSERT_TRUE(world.Run(20.0));
  const auto box = world.From("floater", 6.0);
  ASSERT_GT(box.size(), 1000u);
  std::vector<double> heave, eta;
  Heave(box, heave, eta);
  EXPECT_GT(Deviation(eta), 0.05);
  EXPECT_GT(Correlation(heave, eta), 0.8);
}

//////////////////////////////////////////////////
/// Without a wave field the water is flat at <water_level>: in a world
/// with no wave system, its still water 2 m up, the box rests at its draft
/// under that level.
TEST(WaveBuoyancy, WithoutWavesTheWaterIsFlatAtItsLevel)
{
  WaveWorld world("no_waves.sdf");
  ASSERT_TRUE(world.Run(4.0));
  const auto box = world.From("floater", 0.0);
  ASSERT_FALSE(box.empty());
  for (const auto &s : box)
    ASSERT_NEAR(2.0 + kRest, s.pose.Pos().Z(), 0.01) << s.t;
  EXPECT_NEAR(0.0, box.back().pose.Rot().Euler().Y(), 1e-3);
}

//////////////////////////////////////////////////
/// A water density that is not positive and an air density below zero are
/// each reported, and the defaults float the bodies: the box at the draft
/// 1025 kg/m^3 gives it, the balloon held by air of 1 kg/m^3.
TEST(WaveBuoyancy, ReportsDensitiesItCannotUse)
{
  const std::string water = "<water_density> must be positive, using 1025";
  const std::string air = "<air_density> cannot be negative, using 1";
  const std::size_t waterBefore = gLog->Count(water);
  const std::size_t airBefore = gLog->Count(air);
  WaveWorld world("bad_densities.sdf");
  EXPECT_EQ(waterBefore + 1, gLog->Count(water));
  EXPECT_EQ(airBefore + 1, gLog->Count(air));

  ASSERT_TRUE(world.Run(4.0));
  const auto box = world.From("floater", 0.0);
  ASSERT_FALSE(box.empty());
  EXPECT_NEAR(kRest, box.back().pose.Pos().Z(), 0.01);
  const auto balloon = world.From("balloon", 0.0);
  ASSERT_FALSE(balloon.empty());
  EXPECT_NEAR(5.0, balloon.back().pose.Pos().Z(), 0.01);
}

//////////////////////////////////////////////////
/// A marked mesh does not float, and the system warns of it once: it falls
/// as a body with no mark does, while the marked box beside it floats.
TEST(WaveBuoyancy, AMarkedMeshFallsWithOneWarning)
{
  const std::string warning = "marks a mesh";
  const std::size_t before = gLog->Count(warning);
  WaveWorld world("marked_mesh.sdf");
  ASSERT_TRUE(world.Run(1.0));
  EXPECT_EQ(before + 1, gLog->Count(warning));

  const auto mesh = world.From("mesh", 0.0);
  const auto unmarked = world.From("unmarked", 0.0);
  const auto box = world.From("floater", 0.0);
  ASSERT_FALSE(mesh.empty());
  ASSERT_FALSE(unmarked.empty());
  ASSERT_FALSE(box.empty());
  // Both started where a floating cube of their weight would rest; a second
  // of free fall is 4.9 m.
  EXPECT_NEAR(-0.3 - 0.5 * 9.8 * mesh.back().t * mesh.back().t,
      mesh.back().pose.Pos().Z(), 0.05);
  EXPECT_NEAR(unmarked.back().pose.Pos().Z(), mesh.back().pose.Pos().Z(),
      1e-6);
  EXPECT_NEAR(kRest, box.back().pose.Pos().Z(), 0.01);
}

//////////////////////////////////////////////////
/// While the world is paused the system pushes nothing: the pushes of the
/// paused steps do not pile up to kick the box when the world runs again.
TEST(WaveBuoyancy, PushesNothingWhilePaused)
{
  WaveWorld world("flat.sdf");
  ASSERT_TRUE(world.Run(0.5));
  // A paused run does not count steps: one paused step at a time.
  for (int step = 0; step < 200; ++step)
    ASSERT_TRUE(world.fixture.Server()->RunOnce(true));
  world.samples.clear();
  ASSERT_TRUE(world.Run(1.0));
  const auto box = world.From("floater", 0.0);
  ASSERT_FALSE(box.empty());
  for (const auto &s : box)
    ASSERT_NEAR(kRest, s.pose.Pos().Z(), 0.01) << s.t;
}

//////////////////////////////////////////////////
/// After a reset the world is as it started: the system finds its marked
/// bodies again and floats them as before, where without it they would fall
/// 78 m in these 4 s, and the world still carries the tag that tells
/// gz_hydrodynamics the water moves with the waves.
TEST(WaveBuoyancy, FloatsAndStaysTaggedAfterAReset)
{
  WaveWorld world("flat.sdf");
  ASSERT_TRUE(world.Run(2.0));
  EXPECT_TRUE(world.coupled);
  ASSERT_FALSE(world.From("floater", 1.9).empty());

  world.fixture.Server()->ResetAll();
  world.samples.clear();
  world.coupled = false;
  ASSERT_TRUE(world.Run(4.0));
  EXPECT_TRUE(world.coupled);
  const auto box = world.From("floater", 0.0);
  ASSERT_FALSE(box.empty());
  // The time started again: 4 s, not 6 s.
  EXPECT_NEAR(4.0, box.back().t, 0.01);
  for (const auto &s : box)
    ASSERT_NEAR(kRest, s.pose.Pos().Z(), 0.01) << s.t;
  const auto balloon = world.From("balloon", 0.0);
  ASSERT_FALSE(balloon.empty());
  EXPECT_NEAR(5.0, balloon.back().pose.Pos().Z(), 0.01);
}

//////////////////////////////////////////////////
/// A reset brings back a body that was taken out of the world, and nothing
/// reports it as a new one: it floats again only because Reset has the
/// system look every link over. Without that it would fall 78 m in these
/// 4 s.
TEST(WaveBuoyancy, FloatsABodyAResetBringsBack)
{
  WaveWorld world("flat.sdf");
  ASSERT_TRUE(world.Run(1.0));
  ASSERT_FALSE(world.From("floater", 0.9).empty());

  transport::Node node;
  msgs::Entity floater;
  floater.set_name("floater");
  floater.set_type(msgs::Entity::MODEL);
  msgs::Boolean reply;
  bool result{false};
  ASSERT_TRUE(node.Request("/world/flat/remove", floater, 5000, reply,
      result));
  ASSERT_TRUE(result && reply.data());
  ASSERT_TRUE(world.Run(0.5));
  world.samples.clear();
  ASSERT_TRUE(world.Run(0.1));
  ASSERT_TRUE(world.From("floater", 0.0).empty());
  // The others float on without it.
  ASSERT_FALSE(world.From("trimmed", 0.0).empty());

  world.fixture.Server()->ResetAll();
  world.samples.clear();
  ASSERT_TRUE(world.Run(4.0));
  const auto box = world.From("floater", 0.0);
  ASSERT_FALSE(box.empty());
  EXPECT_NEAR(4.0, box.back().t, 0.01);
  for (const auto &s : box)
    ASSERT_NEAR(kRest, s.pose.Pos().Z(), 0.01) << s.t;
}

//////////////////////////////////////////////////
/// A system added to a world that was already up is not part of what a
/// reset restores: the reset takes the tag off the world, and Reset puts it
/// back, so gz_hydrodynamics goes on damping against the waves.
TEST(WaveBuoyancy, AResetKeepsTheTagOfASystemAddedLater)
{
  WaveWorld world("added_later.sdf");
  transport::Node node;
  msgs::EntityPlugin_V add;
  auto *plugin = add.add_plugins();
  plugin->set_filename("gz-maritime-wave-buoyancy-system");
  plugin->set_name("gz::sim::maritime::WaveBuoyancy");
  msgs::Boolean reply;
  bool result{false};
  ASSERT_TRUE(node.Request("/world/added_later/entity/system/add", add, 5000,
      reply, result));
  ASSERT_TRUE(result && reply.data());

  ASSERT_TRUE(world.Run(2.0));
  EXPECT_TRUE(world.coupled);
  // The first step ran before the system was there: the box settles from
  // the little it fell.
  auto box = world.From("floater", 1.9);
  ASSERT_FALSE(box.empty());
  EXPECT_NEAR(kRest, box.back().pose.Pos().Z(), 0.01);

  world.fixture.Server()->ResetAll();
  world.samples.clear();
  world.coupled = false;
  ASSERT_TRUE(world.Run(4.0));
  EXPECT_TRUE(world.coupled);
  box = world.From("floater", 0.0);
  ASSERT_FALSE(box.empty());
  EXPECT_NEAR(4.0, box.back().t, 0.01);
  for (const auto &s : box)
    ASSERT_NEAR(kRest, s.pose.Pos().Z(), 0.01) << s.t;
}

//////////////////////////////////////////////////
/// The server's warnings and errors are kept for the tests to read.
int main(int _argc, char **_argv)
{
  ::testing::InitGoogleTest(&_argc, _argv);
  common::Console::SetVerbosity(2);
  gLog = std::make_shared<Log>();
  common::Console::Root().RawLogger().sinks().push_back(gLog);
  return RUN_ALL_TESTS();
}
