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
// The wave buoyancy and the wake system together: a boat afloat rocks in
// the wake of another passing by, and does not feel its own.
#include <gtest/gtest.h>

#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

#include <gz/common/Filesystem.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>

using namespace gz;
using namespace sim;

namespace
{
/// \brief A transport partition of this process's own.
const bool kOwnPartition = []
{
  const std::string partition =
      "gz_wake_buoyancy_test_" + std::to_string(getpid());
  return setenv("GZ_PARTITION", partition.c_str(), 1) == 0;
}();

/// \brief The floater's height and roll at a time.
struct Sample
{
  double time;
  double z;
  double roll;
};

/// \brief Run a world for some seconds, the passer moved along x at 2 m/s,
/// the floater's pose kept.
std::vector<Sample> Sail(const std::string &_world, double _seconds)
{
  TestFixture fixture(common::joinPaths(TEST_WORLD_DIR, _world));
  Entity passer = kNullEntity;
  Entity floater = kNullEntity;
  std::vector<Sample> out;
  fixture.OnPreUpdate(
      [&](const UpdateInfo &_info, EntityComponentManager &_ecm)
      {
        if (passer == kNullEntity)
        {
          passer = _ecm.EntityByComponents(components::Name("passer"),
                                           components::Model());
          floater = _ecm.EntityByComponents(components::Name("floater"),
                                            components::Model());
        }
        const double t = std::chrono::duration<double>(_info.simTime).count();
        _ecm.SetComponentData<components::Pose>(
            passer, math::Pose3d(-20.0 + 2.0 * t, 0, 0, 0, 0, 0));
        _ecm.SetChanged(passer, components::Pose::typeId,
                        ComponentState::PeriodicChange);
      }).OnPostUpdate(
      [&](const UpdateInfo &_info, const EntityComponentManager &_ecm)
      {
        const auto pose = worldPose(floater, _ecm);
        out.push_back({std::chrono::duration<double>(_info.simTime).count(),
                       pose.Pos().Z(), pose.Rot().Roll()});
      }).Finalize();
  fixture.Server()->Run(true, static_cast<int>(_seconds / 0.004), false);
  return out;
}

/// \brief The range of z and of roll over a span of time.
std::pair<double, double> Ranges(const std::vector<Sample> &_s, double _from,
                                 double _to)
{
  double zlo = 1e9, zhi = -1e9, rlo = 1e9, rhi = -1e9;
  for (const auto &s : _s)
  {
    if (s.time < _from || s.time > _to)
      continue;
    zlo = std::min(zlo, s.z);
    zhi = std::max(zhi, s.z);
    rlo = std::min(rlo, s.roll);
    rhi = std::max(rhi, s.roll);
  }
  return {zhi - zlo, rhi - rlo};
}

double Mean(const std::vector<Sample> &_s, double _from, double _to)
{
  double sum = 0.0;
  int n = 0;
  for (const auto &s : _s)
  {
    if (s.time >= _from && s.time <= _to)
    {
      sum += s.z;
      ++n;
    }
  }
  return sum / n;
}
}  // namespace

//////////////////////////////////////////////////
// A boat passing 3 m off at 2 m/s rocks one afloat: it heaves and rolls in
// the wake, where without the wake system it lies still. Before the wake
// reaches it, it floats as high with the wake system as without: its own
// wake, a hollow under it as deep as its draft, it does not feel.
TEST(WakeBuoyancy, APassingBoatRocksAFloatingOne)
{
  ASSERT_TRUE(kOwnPartition);
  const auto felt = Sail("wakes.sdf", 20.0);
  const auto unfelt = Sail("wakes_unfelt.sdf", 20.0);
  ASSERT_FALSE(felt.empty());
  ASSERT_FALSE(unfelt.empty());

  const double before = Mean(felt, 2.0, 4.0);
  const double without = Mean(unfelt, 2.0, 4.0);
  std::cout << "afloat at " << before << " m with the wakes, " << without
            << " m without\n";
  EXPECT_NEAR(before, without, 5e-4) << "it feels its own wake";

  const auto [zf, rf] = Ranges(felt, 10.0, 20.0);
  const auto [zu, ru] = Ranges(unfelt, 10.0, 20.0);
  std::cout << "heave " << zf << " m and roll " << rf << " rad in the wake; "
            << zu << " m and " << ru << " rad without\n";
  EXPECT_GT(zf, 0.005) << "the wake did not heave it";
  EXPECT_GT(rf, 0.005) << "the wake did not roll it";
  // Without: it only settles from its start, a quarter of a millimetre off
  // its draft, undamped
  EXPECT_LT(zu, 2e-3);
  EXPECT_LT(ru, 2e-3);
}

//////////////////////////////////////////////////
// The wake plugin in a model nested in the vehicle: the wake is that
// model's, and its hull does not feel it either. The passing boat's it does.
TEST(WakeBuoyancy, AHullInANestedModelDoesNotFeelItsOwnWake)
{
  ASSERT_TRUE(kOwnPartition);
  const auto nested = Sail("wakes_nested.sdf", 20.0);
  const auto unfelt = Sail("wakes_unfelt.sdf", 5.0);
  ASSERT_FALSE(nested.empty());
  ASSERT_FALSE(unfelt.empty());

  const double before = Mean(nested, 2.0, 4.0);
  const double without = Mean(unfelt, 2.0, 4.0);
  std::cout << "nested, afloat at " << before << " m with the wakes, "
            << without << " m without\n";
  EXPECT_NEAR(before, without, 5e-4) << "it feels its own wake";

  const auto [z, r] = Ranges(nested, 10.0, 20.0);
  std::cout << "nested, heave " << z << " m and roll " << r
            << " rad in the wake\n";
  EXPECT_GT(z, 0.005) << "the wake did not heave it";
  EXPECT_GT(r, 0.005) << "the wake did not roll it";
}
