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

#include <chrono>
#include <cmath>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <gz/common/Filesystem.hh>
#include <gz/msgs/laserscan.pb.h>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/sim/components/World.hh>
#include <gz/transport/Node.hh>

#include "gz/sim/components/Wavefield.hh"
#include "gz/sim/waves/Eval.hh"

#include "../src/WaveRay.hh"

using namespace gz;
using namespace sim;
using maritime::waves_buoyancy::WaveRayFraction;

namespace
{
/// \brief Height of the probes above the still water, m.
constexpr double kProbeZ{2.0};

/// \brief A world under test: the drawn surface under each probe at every
/// step, and every range each probe published.
class RaycastWorld
{
  /// \brief Load a world and listen to its probes.
  /// \param[in] _file World file name.
  /// \param[in] _probes Probe names and their x.
  public: RaycastWorld(const std::string &_file,
                       const std::map<std::string, double> &_probes)
    : fixture(common::joinPaths(TEST_WORLD_DIR, _file)), probes(_probes)
  {
    this->fixture.OnPostUpdate(
        [this](const UpdateInfo &_info, const EntityComponentManager &_ecm)
        {
          const Entity world = _ecm.EntityByComponents(components::World());
          const auto *field = _ecm.Component<components::Wavefield>(world);
          const double t =
              std::chrono::duration<double>(_info.simTime).count();
          const long ms = std::lround(t * 1000.0);
          std::lock_guard<std::mutex> lock(this->mutex);
          for (const auto &[name, x] : this->probes)
          {
            this->surface[name][ms] =
                field ? waves::SurfaceHeight(field->Data(), x, 0.0, t) : 0.0;
          }
        });
    this->fixture.Finalize();

    for (const auto &[name, x] : this->probes)
    {
      const std::string probe = name;
      std::function<void(const msgs::LaserScan &)> cb =
          [this, probe](const msgs::LaserScan &_msg)
          {
            if (_msg.ranges_size() < 1)
              return;
            const long ms = std::lround(
                _msg.header().stamp().sec() * 1000.0 +
                _msg.header().stamp().nsec() * 1e-6);
            std::lock_guard<std::mutex> lock(this->mutex);
            this->ranges[probe][ms] = _msg.ranges(0);
          };
      EXPECT_TRUE(this->node.Subscribe("/wave_raycast_test/" + name, cb));
    }
  }

  /// \brief Run, then wait for the last messages.
  /// \param[in] _steps Steps to run.
  public: void Run(std::size_t _steps)
  {
    this->fixture.Server()->Run(true, _steps, false);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
  }

  /// \brief The ranges a probe published, by sim time in ms.
  /// \param[in] _probe Probe name.
  /// \return The ranges.
  public: std::map<long, double> Ranges(const std::string &_probe)
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    return this->ranges[_probe];
  }

  /// \brief The surface under a probe at a sim time in ms.
  /// \param[in] _probe Probe name.
  /// \param[in] _ms Sim time.
  /// \return World z of the drawn surface, or NaN if not sampled.
  public: double Surface(const std::string &_probe, long _ms)
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    const auto &s = this->surface[_probe];
    const auto it = s.find(_ms);
    return it == s.end() ? std::nan("") : it->second;
  }

  /// \brief The server.
  public: TestFixture fixture;

  /// \brief Probe names and their x.
  private: std::map<std::string, double> probes;

  /// \brief Guards the maps.
  private: std::mutex mutex;

  /// \brief Drawn surface under each probe, by sim time in ms.
  private: std::map<std::string, std::map<long, double>> surface;

  /// \brief Ranges of each probe, by sim time in ms.
  private: std::map<std::string, std::map<long, double>> ranges;

  /// \brief Subscribes to the probes.
  private: transport::Node node;
};
}  // namespace

//////////////////////////////////////////////////
TEST(WaveRayFraction, MeetsFlatAndWavySurfaces)
{
  const auto flat = [](double, double) { return 0.0; };
  const auto wave = [](double _x, double) { return 0.5 * std::sin(_x); };

  // Straight down from 3 m to -9 m: the water at a quarter of the way.
  EXPECT_NEAR(0.25, WaveRayFraction({0, 0, 3}, {0, 0, -9}, flat, -1, 1),
              1e-4);
  // Over a crest and over a trough.
  EXPECT_NEAR(2.5 / 12, WaveRayFraction({M_PI / 2, 0, 3},
              {M_PI / 2, 0, -9}, wave, -1, 1), 1e-4);
  EXPECT_NEAR(3.5 / 12, WaveRayFraction({-M_PI / 2, 0, 3},
              {-M_PI / 2, 0, -9}, wave, -1, 1), 1e-4);
  // Level with the crests, the ray meets the first slope that rises to it.
  EXPECT_NEAR((std::asin(0.6) - 0.01) / 10, WaveRayFraction({0.01, 0, 0.3},
              {10.01, 0, 0.3}, wave, -1, 1), 1e-4);
}

//////////////////////////////////////////////////
TEST(WaveRayFraction, MissesWhatItCannotReach)
{
  const auto flat = [](double, double) { return 0.0; };
  constexpr double inf = std::numeric_limits<double>::infinity();
  // Up, too short, starting under the water, level above the band.
  EXPECT_EQ(inf, WaveRayFraction({0, 0, 3}, {0, 0, 15}, flat, -1, 1));
  EXPECT_EQ(inf, WaveRayFraction({0, 0, 3}, {0, 0, 1}, flat, -1, 1));
  EXPECT_EQ(inf, WaveRayFraction({0, 0, -1}, {0, 0, -9}, flat, -1, 1));
  EXPECT_EQ(inf, WaveRayFraction({0, 0, 3}, {10, 0, 3}, flat, -1, 1));
  EXPECT_EQ(inf, WaveRayFraction({0, 0, 3}, {0, 0, 3}, flat, -1, 1));
}

//////////////////////////////////////////////////
TEST(WaveRaycast, ACpuLidarMeasuresTheWavesAndWhatIsAboveThem)
{
  RaycastWorld w("raycast.sdf",
      {{"sea", 0.0}, {"deck", 4.0}, {"seabed", 8.0}, {"sky", 12.0}});
  // 4 s: a whole wave period passes under the probes.
  w.Run(2000);

  // Over the sea: the distance down to the drawn surface, which moves.
  const auto sea = w.Ranges("sea");
  ASSERT_GT(sea.size(), 150u);
  double lo = 1e9;
  double hi = -1e9;
  std::size_t compared = 0;
  for (const auto &[ms, range] : sea)
  {
    const double eta = w.Surface("sea", ms);
    if (std::isnan(eta))
      continue;
    EXPECT_NEAR(kProbeZ - eta, range, 2e-3) << "at " << ms << " ms";
    lo = std::min(lo, range);
    hi = std::max(hi, range);
    ++compared;
  }
  EXPECT_GT(compared, 150u);
  // The wave is 0.3 m high: the range spans most of 0.6 m.
  EXPECT_GT(hi - lo, 0.4);

  // A deck above every crest is what the ray hits: 2 - 1.1 m.
  const auto deck = w.Ranges("deck");
  ASSERT_GT(deck.size(), 150u);
  for (const auto &[ms, range] : deck)
    EXPECT_NEAR(0.9, range, 2e-3) << "at " << ms << " ms";

  // A seabed below every trough is hidden by the water above it.
  const auto seabed = w.Ranges("seabed");
  ASSERT_GT(seabed.size(), 150u);
  for (const auto &[ms, range] : seabed)
  {
    const double eta = w.Surface("seabed", ms);
    if (!std::isnan(eta))
      EXPECT_NEAR(kProbeZ - eta, range, 2e-3) << "at " << ms << " ms";
  }

  // Looking up, nothing.
  const auto sky = w.Ranges("sky");
  ASSERT_GT(sky.size(), 150u);
  for (const auto &[ms, range] : sky)
    EXPECT_TRUE(std::isinf(range)) << range << " at " << ms << " ms";
}

//////////////////////////////////////////////////
TEST(WaveRaycast, WithoutWavesTheWaterIsFlatAtItsLevel)
{
  RaycastWorld w("raycast_flat.sdf", {{"sea", 0.0}});
  w.Run(500);
  const auto sea = w.Ranges("sea");
  ASSERT_GT(sea.size(), 30u);
  for (const auto &[ms, range] : sea)
    EXPECT_NEAR(kProbeZ - 0.5, range, 2e-3) << "at " << ms << " ms";
}
