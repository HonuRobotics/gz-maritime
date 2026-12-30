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
// The wake worker without rendering: it steps the wakes it is fed in a
// thread of its own and packs what the water's shaders read.
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <map>
#include <vector>

#include "WakeWorker.hh"
#include "gz/sim/wake/Wake.hh"

using namespace gz;
using gz::sim::wake::WakeWorker;
namespace wake = gz::sim::wake;

namespace
{
/// \brief A BlueBoat: two hulls of 1.2 m by 0.18 m, 8 cm deep.
wake::Wakes::Source BlueBoat(double _x, double _y)
{
  wake::Wakes::Source s;
  s.pose = math::Pose3d(_x, _y, 0.1, 0, 0, 0);
  for (const double side : {0.361, -0.361})
  {
    wake::Hull h;
    h.pose = math::Pose3d(0.027, side, 0, 0, 0, 0);
    h.length = 1.2;
    h.beam = 0.18;
    h.draft = 0.08;
    s.data.hulls.push_back(h);
  }
  return s;
}
}  // namespace

//////////////////////////////////////////////////
// What it packs is the wakes as stepped by the core, fed the same.
TEST(WakeWorker, PacksWhatTheCoreSteps)
{
  WakeWorker worker(wake::WakeSettings(), 4);
  wake::Wakes reference;
  for (int i = 0; i <= 150; ++i)
  {
    const double t = i / 30.0;
    std::map<std::uint64_t, wake::Wakes::Source> s{
        {5u, BlueBoat(-10.0 + 2.0 * t, 1.0)}};
    worker.Feed(t, s);
    ASSERT_TRUE(worker.Drain(10.0));
    reference.Update(t, s, {});
  }
  const auto frame = worker.Latest(0);
  ASSERT_NE(frame, nullptr);
  ASSERT_EQ(frame->fields.size(), 1u);
  const auto *field = reference.Field(5u);
  ASSERT_NE(field, nullptr);
  const auto &f = frame->fields[0];
  EXPECT_EQ(f.origin, field->Origin());
  EXPECT_DOUBLE_EQ(f.side, field->Side());
  EXPECT_EQ(f.cells, field->Settings().cells);
  std::vector<float> packed(4 * f.cells * f.cells);
  field->Pack(packed.data());
  ASSERT_EQ(f.rgba.size(), packed.size());
  float most = 0.0f;
  for (std::size_t k = 0; k < packed.size(); ++k)
  {
    ASSERT_FLOAT_EQ(f.rgba[k], packed[k]) << k;
    most = std::max(most, std::abs(packed[k]));
  }
  EXPECT_GT(most, 0.01f) << "nothing was packed";

  // Nothing newer since; a pause packs nothing new
  EXPECT_EQ(worker.Latest(frame->generation), nullptr);
  worker.Feed(5.0, {{5u, BlueBoat(0.0, 1.0)}});
  ASSERT_TRUE(worker.Drain(10.0));
  EXPECT_EQ(worker.Latest(frame->generation), nullptr)
      << "a pause packed a new frame";

  // The frame taken is the caller's to read: a newer one leaves it as it is
  const auto generation = frame->generation;
  worker.Feed(5.1, {{5u, BlueBoat(0.2, 1.0)}});
  ASSERT_TRUE(worker.Drain(10.0));
  const auto newer = worker.Latest(generation);
  ASSERT_NE(newer, nullptr);
  EXPECT_EQ(newer->generation, generation + 1);
  EXPECT_NE(newer->fields[0].rgba, packed) << "the newer frame is the same";
  EXPECT_EQ(frame->generation, generation);
  EXPECT_EQ(f.rgba, packed) << "a newer frame changed the one taken";
}

//////////////////////////////////////////////////
// Fields go to the vehicles nearest the focus, nearest first, at most as
// many as it was made for.
TEST(WakeWorker, FieldsGoToTheVehiclesNearestTheFocus)
{
  WakeWorker worker(wake::WakeSettings(), 2);
  worker.Focus({100, 0, 5});
  for (int i = 0; i <= 3; ++i)
  {
    const double t = i / 30.0;
    worker.Feed(t, {{1u, BlueBoat(0.0 + t, 0)}, {2u, BlueBoat(95.0 + t, 0)},
                    {3u, BlueBoat(60.0 + t, 0)}});
    ASSERT_TRUE(worker.Drain(10.0));
  }
  const auto frame = worker.Latest(0);
  ASSERT_NE(frame, nullptr);
  ASSERT_EQ(frame->fields.size(), 2u);
  const double c0 = frame->fields[0].origin.X() + frame->fields[0].side / 2;
  const double c1 = frame->fields[1].origin.X() + frame->fields[1].side / 2;
  // Each window is centred 3 s of travel ahead of its boat, at 1 m/s
  EXPECT_NEAR(c0, 98.0, 0.5) << "the nearest is not first";
  EXPECT_NEAR(c1, 63.0, 0.5);
}

//////////////////////////////////////////////////
// Fed faster than it steps, it keeps the latest; destroyed while busy, it
// stops at once.
TEST(WakeWorker, KeepsTheLatestAndStops)
{
  const auto start = std::chrono::steady_clock::now();
  {
    WakeWorker worker(wake::WakeSettings(), 4);
    for (int i = 0; i <= 3000; ++i)
    {
      const double t = i / 30.0;
      worker.Feed(t, {{1u, BlueBoat(2.0 * t, 0)}, {2u, BlueBoat(2.0 * t, 9)},
                      {3u, BlueBoat(2.0 * t, -9)}, {4u, BlueBoat(2.0 * t, 18)}});
    }
    ASSERT_TRUE(worker.Drain(30.0));
    const auto frame = worker.Latest(0);
    ASSERT_NE(frame, nullptr);
    EXPECT_EQ(frame->fields.size(), 4u);
    worker.Feed(100.1, {{1u, BlueBoat(200.2, 0)}});
  }
  EXPECT_LT(std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start).count(), 30.0);
}
