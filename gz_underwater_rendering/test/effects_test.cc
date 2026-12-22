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
// Caustics, light shafts, silt, marine snow, the waterline and the air, in
// the GPU path.
#include <gtest/gtest.h>

#include <gz/msgs/annotated_axis_aligned_2d_box_v.pb.h>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/entity.pb.h>
#include <gz/msgs/image.pb.h>
#include <gz/msgs/laserscan.pb.h>
#include <gz/msgs/param.pb.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <gz/common/Filesystem.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/transport/Node.hh>

#include "OwnPartition.hh"

#include "gz/sim/underwater_camera/UnderwaterImage.hh"
#include "gz/sim/water_optics/WaterOpticsSampler.hh"

using namespace gz;
using namespace sim;
namespace uc = underwater_camera;

namespace
{
/// \brief Frames of some topics from one running world, newest kept.
class Capture
{
  public: explicit Capture(const std::string &_world,
                           const std::vector<std::string> &_topics)
  {
    for (const auto &t : _topics)
    {
      std::function<void(const msgs::Image &)> cb =
          [this, t](const msgs::Image &_m)
          {
            const std::lock_guard<std::mutex> lock(this->mutex);
            this->rendered = true;
            if (_m.header().stamp().sec() < 2)
              return;
            this->frames[t].push_back(_m);
          };
      this->node.Subscribe(t, cb);
    }
    ServerConfig config;
    config.SetSdfFile(common::joinPaths(TEST_WORLD_DIR, _world));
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

  /// \brief Wait for _n more frames on a topic; return the last _n.
  public: std::vector<msgs::Image> Next(const std::string &_topic,
                                        std::size_t _n)
  {
    std::size_t have = 0;
    {
      const std::lock_guard<std::mutex> lock(this->mutex);
      have = this->frames[_topic].size();
    }
    for (int i = 0; i < 6000; ++i)
    {
      {
        const std::lock_guard<std::mutex> lock(this->mutex);
        auto &f = this->frames[_topic];
        if (f.size() >= have + _n)
          return std::vector<msgs::Image>(f.end() - _n, f.end());
        // Nothing at all in 500 steps: nothing renders here; the test skips
        if (i == 100 && !this->rendered)
          return {};
      }
      this->Step();
    }
    ADD_FAILURE() << "no frames on " << _topic;
    return {};
  }

  /// \brief The last _n frames of a topic, or as many as there are.
  public: std::vector<msgs::Image> Last(const std::string &_topic,
                                        std::size_t _n)
  {
    const std::lock_guard<std::mutex> lock(this->mutex);
    auto &f = this->frames[_topic];
    return std::vector<msgs::Image>(f.end() - std::min(_n, f.size()),
                                    f.end());
  }

  /// \brief Remove a model, stepping the world while the request waits.
  /// \return Whether it was removed.
  public: bool Remove(const std::string &_world, const std::string &_model)
  {
    msgs::Entity req;
    req.set_name(_model);
    req.set_type(msgs::Entity::MODEL);
    msgs::Boolean rep;
    bool result = false, sent = false;
    std::atomic<bool> done{false};
    std::thread request([&]
    {
      sent = this->node.Request("/world/" + _world + "/remove", req, 5000,
                                rep, result);
      done = true;
    });
    while (!done)
      this->Step();
    request.join();
    return sent && result && rep.data();
  }

  /// \brief Whether any frame came: none means no GPU.
  public: bool Rendered()
  {
    const std::lock_guard<std::mutex> lock(this->mutex);
    return this->rendered;
  }

  /// \brief Set one number of the world's water, and wait until the water
  /// optics system publishes it.
  /// \return Whether it did, within 10 s.
  public: bool SetNumber(const std::string &_world, const std::string &_key,
                         double _value)
  {
    std::mutex m;
    std::optional<double> now;
    std::function<void(const msgs::Param &)> onInfo =
        [&m, &now, _key](const msgs::Param &_msg)
        {
          const auto it = _msg.params().find(_key);
          if (it == _msg.params().end())
            return;
          const std::lock_guard<std::mutex> lock(m);
          now = it->second.double_value();
        };
    const std::string info = "/world/" + _world + "/water_optics_info";
    this->node.Subscribe(info, onInfo);
    msgs::Param msg;
    auto &p = (*msg.mutable_params())[_key];
    p.set_type(msgs::Any::DOUBLE);
    p.set_double_value(_value);
    auto pub = this->node.Advertise<msgs::Param>(
        "/world/" + _world + "/water_optics/set");
    for (int i = 0; i < 50 && !pub.HasConnections(); ++i)
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    pub.Publish(msg);
    bool done = false;
    for (int i = 0; i < 1000 && !done; ++i)
    {
      this->Step();
      const std::lock_guard<std::mutex> lock(m);
      done = now && *now == _value;
    }
    this->node.Unsubscribe(info);
    return done;
  }

  /// \brief Send a message to a system of the world, once it listens, and
  /// step the world so it is taken.
  /// \return Whether anyone listened, within 2 s.
  public: bool Send(const std::string &_topic, const msgs::Param &_msg)
  {
    auto pub = this->node.Advertise<msgs::Param>(_topic);
    for (int i = 0; i < 100 && !pub.HasConnections(); ++i)
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    if (!pub.HasConnections())
      return false;
    pub.Publish(_msg);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    this->Step();
    return true;
  }

  public: transport::Node node;
  public: std::unique_ptr<Server> server;
  private: std::mutex mutex;
  private: std::map<std::string, std::vector<msgs::Image>> frames;
  private: bool rendered{false};
};

/// \brief Linear green of a pixel.
double G(const msgs::Image &_m, std::uint32_t _u, std::uint32_t _v)
{
  return uc::SrgbToLinear(static_cast<std::uint8_t>(
      _m.data()[_v * _m.step() + 3 * _u + 1]));
}

/// \brief Linear red, green and blue of a pixel.
std::array<double, 3> Rgb(const msgs::Image &_m, std::uint32_t _u,
                          std::uint32_t _v)
{
  std::array<double, 3> out{};
  for (int c = 0; c < 3; ++c)
  {
    out[c] = uc::SrgbToLinear(static_cast<std::uint8_t>(
        _m.data()[_v * _m.step() + 3 * _u + c]));
  }
  return out;
}

/// \brief Relative contrast, std / mean, of the green in the central half.
double Contrast(const msgs::Image &_m)
{
  double sum = 0, sum2 = 0;
  int n = 0;
  for (std::uint32_t v = _m.height() / 4; v < 3 * _m.height() / 4; ++v)
    for (std::uint32_t u = _m.width() / 4; u < 3 * _m.width() / 4; ++u)
    {
      const double g = G(_m, u, v);
      sum += g;
      sum2 += g * g;
      ++n;
    }
  const double mean = sum / n;
  return std::sqrt(std::max(0.0, sum2 / n - mean * mean)) / mean;
}

/// \brief Mean linear green of the central half.
double MeanGreen(const msgs::Image &_m)
{
  double sum = 0;
  int n = 0;
  for (std::uint32_t v = _m.height() / 4; v < 3 * _m.height() / 4; ++v)
    for (std::uint32_t u = _m.width() / 4; u < 3 * _m.width() / 4; ++u)
    {
      sum += G(_m, u, v);
      ++n;
    }
  return sum / n;
}

/// \brief The mean contrast of some frames.
double Contrast(const std::vector<msgs::Image> &_frames)
{
  double sum = 0;
  for (const auto &f : _frames)
    sum += Contrast(f);
  return _frames.empty() ? 0.0 : sum / _frames.size();
}

/// \brief The first row, from the top, of the middle column that shows a
/// colour, each channel to 0.05: where the view goes under water, given
/// the green wall as a camera under water sees it. The image's height if
/// no row does.
std::uint32_t FirstRowLike(const msgs::Image &_m,
                           const std::array<double, 3> &_colour)
{
  for (std::uint32_t v = 0; v < _m.height(); ++v)
  {
    const auto p = Rgb(_m, _m.width() / 2, v);
    if (std::abs(p[0] - _colour[0]) < 0.05 &&
        std::abs(p[1] - _colour[1]) < 0.05 &&
        std::abs(p[2] - _colour[2]) < 0.05)
    {
      return v;
    }
  }
  return _m.height();
}

/// \brief Mean linear green of the middle tenth of the image, each way.
double CentreGreen(const msgs::Image &_m)
{
  double sum = 0;
  int n = 0;
  for (std::uint32_t v = 9 * _m.height() / 20; v < 11 * _m.height() / 20; ++v)
    for (std::uint32_t u = 9 * _m.width() / 20; u < 11 * _m.width() / 20; ++u)
    {
      sum += G(_m, u, v);
      ++n;
    }
  return sum / n;
}

/// \brief How alike the pattern of two frames is, in the middle half of
/// the image: the correlation of their linear green about each one's mean.
/// A frame brighter or darker all over, as when the camera bobs under a
/// wave and its veil changes, is as alike as itself; a pattern that moved
/// is not.
/// \param[in] _a One frame.
/// \param[in] _b The other.
/// \return The correlation, 1 for the same pattern.
double Alike(const msgs::Image &_a, const msgs::Image &_b)
{
  std::vector<double> a, b;
  for (std::uint32_t v = _a.height() / 4; v < 3 * _a.height() / 4; ++v)
  {
    for (std::uint32_t u = _a.width() / 4; u < 3 * _a.width() / 4; ++u)
    {
      a.push_back(G(_a, u, v));
      b.push_back(G(_b, u, v));
    }
  }
  const auto centre = [](std::vector<double> &_x)
  {
    double m = 0;
    for (double x : _x)
      m += x / _x.size();
    for (double &x : _x)
      x -= m;
  };
  centre(a);
  centre(b);
  double ab = 0, aa = 0, bb = 0;
  for (std::size_t i = 0; i < a.size(); ++i)
  {
    ab += a[i] * b[i];
    aa += a[i] * a[i];
    bb += b[i] * b[i];
  }
  return ab / std::sqrt(std::max(aa * bb, 1e-30));
}
}  // namespace

//////////////////////////////////////////////////
// With waves, the caustics' contrast (averaged over time) on a seabed 8 m
// deep is
// exp(-K_d (8 - 3)) of the contrast 3 m deep, within 10 %, and the pattern
// moves; on flat water there are none.
TEST(Caustics, FadeWithDepthAndNeedWaves)
{
  double ratio = 0;
  {
    Capture c("caustics_waves.sdf", {"/uwcaustics/a", "/uwcaustics/b"});
    // Let the wave height estimate settle.
    c.Next("/uwcaustics/a", 20);
    // Averaged over 30 frames each, while the pattern moves: a camera sees
    // only a few of its periods at once.
    const auto a = c.Next("/uwcaustics/a", 30);
    const auto b = c.Next("/uwcaustics/b", 30);
    if (!c.Rendered())
      GTEST_SKIP() << "nothing rendered: no GPU?";
    c.server.reset();
    ASSERT_EQ(a.size(), 30u);
    ASSERT_EQ(b.size(), 30u);
    double ca = 0, cb = 0;
    for (int i = 0; i < 30; ++i)
    {
      ca += Contrast(a[i]) / 30;
      cb += Contrast(b[i]) / 30;
    }
    ratio = cb / ca;
    std::cout << "caustics contrast: 3 m " << ca << ", 8 m " << cb
              << ", ratio " << ratio << ", expected " << std::exp(-0.2 * 5)
              << "\n";
    EXPECT_GT(ca, 0.05) << "no caustics on the waves";
    EXPECT_NEAR(ratio, std::exp(-0.2 * 5), 0.1 * std::exp(-0.2 * 5));
    // The pattern moves: a second apart, it is another pattern. The same
    // frame is as alike as can be.
    const double moved = Alike(a[0], a[10]);
    std::cout << "caustics a second apart: " << moved << " alike\n";
    EXPECT_NEAR(Alike(a[0], a[0]), 1.0, 1e-9);
    EXPECT_LT(moved, 0.8) << "the caustics do not move";
  }
  {
    // No <caustics>: none, on the same waves
    Capture c("caustics_default.sdf", {"/uwcaustics/a"});
    c.Next("/uwcaustics/a", 20);
    const auto a = c.Next("/uwcaustics/a", 1);
    if (!c.Rendered())
      GTEST_SKIP() << "nothing rendered: no GPU?";
    c.server.reset();
    ASSERT_EQ(a.size(), 1u);
    std::cout << "caustics by default, contrast " << Contrast(a[0]) << "\n";
    EXPECT_LT(Contrast(a[0]), 0.01) << "caustics without <caustics>";
  }
  {
    Capture c("caustics_flat.sdf", {"/uwflat/a"});
    c.Next("/uwflat/a", 20);
    const auto a = c.Next("/uwflat/a", 1);
    if (!c.Rendered())
      GTEST_SKIP() << "nothing rendered: no GPU?";
    c.server.reset();
    ASSERT_EQ(a.size(), 1u);
    std::cout << "flat water contrast " << Contrast(a[0]) << "\n";
    EXPECT_LT(Contrast(a[0]), 0.01) << "caustics on flat water";
  }
}

//////////////////////////////////////////////////
// Light shafts under waves: open water shows a pattern, ahead (the water
// behind everything) and looking up (the surface from below); the pattern
// moves; the view is about as bright as without them (0.9 to 1.3 times: the
// shafts brighten and dim, and never dim below zero); with <light_shafts>
// at 0 the open water is flat again; and flat water has none, ahead or on
// the surface from below.
TEST(LightShafts, PatternMovesAndKeepsTheBrightness)
{
  // Averaged over 3 s
  const std::size_t kFrames = 30;
  {
    Capture c("light_shafts.sdf", {"/uwshafts/ahead", "/uwshafts/up"});
    // Let the wave height estimate settle.
    c.Next("/uwshafts/ahead", 20);
    const auto a = c.Next("/uwshafts/ahead", kFrames);
    const auto up = c.Next("/uwshafts/up", kFrames);
    if (!c.Rendered())
      GTEST_SKIP() << "nothing rendered: no GPU?";
    ASSERT_EQ(a.size(), kFrames);
    ASSERT_EQ(up.size(), kFrames);
    double ca = 0, cu = 0, ma = 0, mu = 0;
    for (std::size_t i = 0; i < kFrames; ++i)
    {
      ca += Contrast(a[i]) / kFrames;
      cu += Contrast(up[i]) / kFrames;
      ma += MeanGreen(a[i]) / kFrames;
      mu += MeanGreen(up[i]) / kFrames;
    }
    const double moved = Alike(a[0], a[10]);
    std::cout << "shafts: contrast ahead " << ca << ", up " << cu
              << "; a second apart " << moved << " alike\n";
    EXPECT_GT(ca, 0.03) << "no shafts in the open water";
    EXPECT_LT(moved, 0.8) << "the shafts do not move";

    // Off, while it runs: the same views without them
    ASSERT_TRUE(c.SetNumber("uwshafts", "light_shafts", 0.0));
    c.Next("/uwshafts/ahead", 5);
    const auto a0 = c.Next("/uwshafts/ahead", kFrames);
    const auto up0 = c.Next("/uwshafts/up", kFrames);
    c.server.reset();
    ASSERT_EQ(a0.size(), kFrames);
    ASSERT_EQ(up0.size(), kFrames);
    double ca0 = 0, cu0 = 0, ma0 = 0, mu0 = 0;
    for (std::size_t i = 0; i < kFrames; ++i)
    {
      ca0 += Contrast(a0[i]) / kFrames;
      cu0 += Contrast(up0[i]) / kFrames;
      ma0 += MeanGreen(a0[i]) / kFrames;
      mu0 += MeanGreen(up0[i]) / kFrames;
    }
    std::cout << "without: contrast ahead " << ca0 << ", up " << cu0
              << "; mean ahead " << ma << " (" << ma0 << " without), up "
              << mu << " (" << mu0 << " without)\n";
    // Without them the open water is all but flat: what is left is the
    // surface far ahead
    EXPECT_LT(ca0, 0.02) << "shafts with <light_shafts> at 0";
    EXPECT_GT(ca, 4.0 * ca0) << "the shafts do not stand out";
    EXPECT_GT(cu, cu0 + 0.02) << "no shafts under the surface";
    for (const auto &[with, without] :
         {std::make_pair(ma, ma0), std::make_pair(mu, mu0)})
    {
      EXPECT_GT(with, 0.9 * without) << "the shafts darken the water";
      EXPECT_LT(with, 1.3 * without) << "the shafts light the water up";
    }
  }
  {
    Capture c("light_shafts_flat.sdf",
              {"/uwshaftsflat/ahead", "/uwshaftsflat/up"});
    c.Next("/uwshaftsflat/ahead", 20);
    const auto a = c.Next("/uwshaftsflat/ahead", 1);
    const auto up = c.Next("/uwshaftsflat/up", 1);
    if (!c.Rendered())
      GTEST_SKIP() << "nothing rendered: no GPU?";
    // The surface from below is not flat to look at (Snell's window), so
    // it is compared with itself without the shafts
    ASSERT_TRUE(c.SetNumber("uwshaftsflat", "light_shafts", 0.0));
    c.Next("/uwshaftsflat/up", 5);
    const auto up0 = c.Next("/uwshaftsflat/up", 1);
    c.server.reset();
    ASSERT_EQ(a.size(), 1u);
    ASSERT_EQ(up.size(), 1u);
    ASSERT_EQ(up0.size(), 1u);
    std::cout << "flat water contrast " << Contrast(a[0]) << ", up "
              << Contrast(up[0]) << " (" << Contrast(up0[0])
              << " without)\n";
    EXPECT_LT(Contrast(a[0]), 0.01) << "shafts on flat water";
    EXPECT_NEAR(Contrast(up[0]), Contrast(up0[0]), 0.005)
        << "shafts under a flat surface";
  }
}

//////////////////////////////////////////////////
// The shafts follow the waves by the time, not by the frames drawn: with
// cameras at 2 Hz and a wave that takes a few seconds to grow, the frames
// from 4 to 7.5 s, the wave all but grown, show them under the surface
// about as much as the frames 8 s later do, as the open water does.
TEST(LightShafts, UnderTheSurfaceInTimeForSlowCameras)
{
  // One period of the wave, 4 s
  const std::size_t kFrames = 8;
  Capture c("light_shafts_slow.sdf",
            {"/uwshaftsslow/ahead", "/uwshaftsslow/up"});
  // The frames kept start at 2 s
  c.Next("/uwshaftsslow/up", 4);
  const auto up = c.Next("/uwshaftsslow/up", kFrames);
  if (!c.Rendered())
    GTEST_SKIP() << "nothing rendered: no GPU?";
  const auto a = c.Last("/uwshaftsslow/ahead", kFrames);
  ASSERT_EQ(up.size(), kFrames);
  ASSERT_EQ(a.size(), kFrames);
  const auto &stamp = up.back().header().stamp();
  const double early = stamp.sec() + 1e-9 * stamp.nsec();
  EXPECT_LT(early, 8.0) << "more than 16 frames drawn";

  // 8 s on
  c.Next("/uwshaftsslow/up", 8);
  const auto upLate = c.Next("/uwshaftsslow/up", kFrames);
  const auto aLate = c.Last("/uwshaftsslow/ahead", kFrames);

  ASSERT_TRUE(c.SetNumber("uwshaftsslow", "light_shafts", 0.0));
  c.Next("/uwshaftsslow/up", 2);
  const auto up0 = c.Next("/uwshaftsslow/up", kFrames);
  const auto a0 = c.Last("/uwshaftsslow/ahead", kFrames);
  c.server.reset();
  ASSERT_EQ(upLate.size(), kFrames);
  ASSERT_EQ(aLate.size(), kFrames);
  ASSERT_EQ(up0.size(), kFrames);
  ASSERT_EQ(a0.size(), kFrames);
  // What the shafts add to each view's contrast, early and late
  const double upEarly = Contrast(up) - Contrast(up0);
  const double upSettled = Contrast(upLate) - Contrast(up0);
  const double aEarly = Contrast(a) - Contrast(a0);
  const double aSettled = Contrast(aLate) - Contrast(a0);
  std::cout << "slow cameras: the shafts add, up to " << early
            << " s and 8 s later, ahead " << aEarly << " and " << aSettled
            << ", up " << upEarly << " and " << upSettled << "\n";
  EXPECT_GT(aSettled, 0.03) << "no shafts in the open water";
  EXPECT_GT(upSettled, 0.02) << "no shafts under the surface";
  EXPECT_GT(aEarly, 0.6 * aSettled) << "the shafts ahead come late";
  EXPECT_GT(upEarly, 0.6 * upSettled)
      << "the shafts under the surface come late";
}

//////////////////////////////////////////////////
// Light shafts are the sun's: with it below the horizon there are none,
// in the open water or under the surface, whatever the waves.
TEST(LightShafts, NoneWithoutDirectSunlight)
{
  // One period of the wave, 4 s: the surface from below looks the same on
  // average over any one
  const std::size_t kFrames = 40;
  Capture c("light_shafts_no_sun.sdf",
            {"/uwshaftsnosun/ahead", "/uwshaftsnosun/up"});
  c.Next("/uwshaftsnosun/ahead", 20);
  const auto a = c.Next("/uwshaftsnosun/ahead", kFrames);
  const auto up = c.Next("/uwshaftsnosun/up", kFrames);
  if (!c.Rendered())
    GTEST_SKIP() << "nothing rendered: no GPU?";
  ASSERT_TRUE(c.SetNumber("uwshaftsnosun", "light_shafts", 0.0));
  c.Next("/uwshaftsnosun/ahead", 5);
  const auto a0 = c.Next("/uwshaftsnosun/ahead", kFrames);
  const auto up0 = c.Next("/uwshaftsnosun/up", kFrames);
  c.server.reset();
  ASSERT_EQ(a.size(), kFrames);
  ASSERT_EQ(up.size(), kFrames);
  ASSERT_EQ(a0.size(), kFrames);
  ASSERT_EQ(up0.size(), kFrames);
  std::cout << "no sun: contrast ahead " << Contrast(a) << " ("
            << Contrast(a0) << " without), up " << Contrast(up) << " ("
            << Contrast(up0) << " without)\n";
  EXPECT_LT(Contrast(a), 0.02) << "shafts without a sun";
  EXPECT_NEAR(Contrast(a), Contrast(a0), 0.005) << "shafts without a sun";
  EXPECT_NEAR(Contrast(up), Contrast(up0), 0.01)
      << "shafts under the surface without a sun";
}

//////////////////////////////////////////////////
// The sun of the shafts is the first directional light that is on. With a
// moon before the sun, off and below the horizon, the shafts are the sun's:
// there as in light_shafts.sdf, where the moon's would be none. With the
// sun itself off no directional light is on, and there are none.
TEST(LightShafts, TheSunIsTheFirstDirectionalLightThatIsOn)
{
  const std::size_t kFrames = 20;
  // The contrast ahead with the shafts and, turned off while it runs,
  // without them.
  const auto contrasts = [&](const std::string &_file,
      const std::string &_world) -> std::optional<std::pair<double, double>>
  {
    const std::string topic = "/" + _world + "/ahead";
    Capture c(_file, {topic});
    // Let the wave height estimate settle.
    c.Next(topic, 20);
    const auto with = c.Next(topic, kFrames);
    if (!c.Rendered())
      return std::nullopt;
    EXPECT_TRUE(c.SetNumber(_world, "light_shafts", 0.0));
    c.Next(topic, 5);
    const auto without = c.Next(topic, kFrames);
    c.server.reset();
    EXPECT_EQ(with.size(), kFrames);
    EXPECT_EQ(without.size(), kFrames);
    return std::make_pair(Contrast(with), Contrast(without));
  };

  const auto moon = contrasts("light_shafts_moon.sdf", "uwshaftsmoon");
  if (!moon)
    GTEST_SKIP() << "nothing rendered: no GPU?";
  const auto off = contrasts("light_shafts_sun_off.sdf", "uwshaftsoff");
  ASSERT_TRUE(off);
  std::cout << "contrast ahead, a moon that is off before the sun: "
            << moon->first << " (" << moon->second << " without shafts); "
            << "the sun off: " << off->first << " (" << off->second
            << " without)\n";
  EXPECT_GT(moon->first, 0.03) << "no shafts: the moon was taken for the sun";
  EXPECT_GT(moon->first, 4.0 * moon->second);
  EXPECT_LT(off->first, 0.02) << "shafts with the sun off";
  EXPECT_NEAR(off->first, off->second, 0.005) << "shafts with the sun off";
}

//////////////////////////////////////////////////
// The murk of a cloud is its integral along the view ray, channel by
// channel. A cloud of radius r and sediment A has, straight through its
// middle, a murk of A / (pi r^2): with A = pi r^2 that is 1, so the plate
// behind it keeps exp(-1) of its light and the rest is the sediment's
// colour, lit by the daylight at the camera's depth, through the 2 m of
// water in front of the cloud: faded by it, and under its veil. A ray that passes
// two radii and more to the side is as clear as before. With the camera in
// the middle of a cloud, only the half ahead of it counts: a murk of 1/2.
TEST(Silt, TheMurkIsTheCloudsIntegral)
{
  Capture c("silt_frozen.sdf", {"/uwsiltfrozen/a"});
  const auto before = c.Next("/uwsiltfrozen/a", 3);
  if (!c.Rendered())
    GTEST_SKIP() << "nothing rendered: no GPU?";
  ASSERT_EQ(before.size(), 3u);
  const auto plate = Rgb(before[2], 80, 60);
  const auto side = Rgb(before[2], 10, 60);
  ASSERT_GT(plate[1], 0.1) << "the plate is not lit";

  const auto send = [&c](const std::vector<std::pair<std::string, double>> &_v)
  {
    msgs::Param msg;
    for (const auto &[key, value] : _v)
    {
      auto &a = (*msg.mutable_params())[key];
      a.set_type(msgs::Any::DOUBLE);
      a.set_double_value(value);
    }
    return c.Send("/world/uwsiltfrozen/silt/emit", msg);
  };
  // The sediment as the camera sees it: its colour, the daylight at 5 m
  const std::array<double, 3> sediment{
    0.6 * std::exp(-0.5), 0.45 * std::exp(-0.5), 0.2 * std::exp(-0.5)};
  const double amount = GZ_PI * 0.5 * 0.5;
  const auto expect = [&](const std::array<double, 3> &_seen, double _murk,
                          double _distance, const std::string &_what)
  {
    const double clear = std::exp(-_murk);
    // Attenuation and backscatter are both 0.02 /m
    const double water = std::exp(-0.02 * _distance);
    // The veil, in the daylight at 5 m too
    const std::array<double, 3> veil{
      0.1 * std::exp(-0.5), 0.3 * std::exp(-0.5), 0.25 * std::exp(-0.5)};
    for (int ch = 0; ch < 3; ++ch)
    {
      const double cloud = sediment[ch] * water + veil[ch] * (1.0 - water);
      const double want = plate[ch] * clear + cloud * (1.0 - clear);
      std::cout << _what << ", channel " << ch << ": " << _seen[ch]
                << " (expected " << want << ", the plate alone "
                << plate[ch] << ")\n";
      EXPECT_NEAR(_seen[ch], want, 0.015) << _what << ", channel " << ch;
    }
  };

  // 2 m ahead, between the camera and the plate
  ASSERT_TRUE(send({{"x", 2.0}, {"y", 0.0}, {"z", -5.0}, {"amount", amount}}));
  auto frames = c.Next("/uwsiltfrozen/a", 3);
  ASSERT_EQ(frames.size(), 3u);
  expect(Rgb(frames[2], 80, 60), 1.0, 2.0, "through the middle of a cloud");
  // 0.63 rad to the side, a ray 1.2 m from the cloud's middle
  const auto aside = Rgb(frames[2], 10, 60);
  for (int ch = 0; ch < 3; ++ch)
    EXPECT_NEAR(aside[ch], side[ch], 0.01) << "beside the cloud, channel " << ch;

  // The camera in the middle of a cloud
  ASSERT_TRUE(send({{"clear", 1.0}}));
  ASSERT_TRUE(send({{"x", 0.0}, {"y", 0.0}, {"z", -5.0}, {"amount", amount}}));
  frames = c.Next("/uwsiltfrozen/a", 3);
  ASSERT_EQ(frames.size(), 3u);
  c.server.reset();
  expect(Rgb(frames[2], 80, 60), 0.5, 0.0, "from the middle of a cloud");
}

//////////////////////////////////////////////////
// A cloud is seen through the water in front of it. In turbid water, open
// ahead, a cloud 2 m away shows its sediment, faded and under the veil of
// those 2 m; the same cloud 15 m away, where 1 % of its light arrives, is
// lost in the veil: neither a bright blob nor a dark hole.
TEST(Silt, AFarCloudIsLostInTheVeil)
{
  Capture c("silt_turbid.sdf", {"/uwsiltturbid/a"});
  const auto before = c.Next("/uwsiltturbid/a", 3);
  if (!c.Rendered())
    GTEST_SKIP() << "nothing rendered: no GPU?";
  ASSERT_EQ(before.size(), 3u);
  const auto open = Rgb(before[2], 80, 60);

  const auto send = [&c](const std::vector<std::pair<std::string, double>> &_v)
  {
    msgs::Param msg;
    for (const auto &[key, value] : _v)
    {
      auto &a = (*msg.mutable_params())[key];
      a.set_type(msgs::Any::DOUBLE);
      a.set_double_value(value);
    }
    return c.Send("/world/uwsiltturbid/silt/emit", msg);
  };
  // The sediment and the veil, in the daylight at 5 m
  const std::array<double, 3> sediment{
    0.9 * std::exp(-0.5), 0.45 * std::exp(-0.5), 0.2 * std::exp(-0.5)};
  const std::array<double, 3> veil{
    0.1 * std::exp(-0.5), 0.3 * std::exp(-0.5), 0.25 * std::exp(-0.5)};
  // A murk of 3 through the middle of a cloud of 1 m
  const double clear = std::exp(-3.0);
  for (const double x : {2.0, 15.0})
  {
    ASSERT_TRUE(send({{"clear", 1.0}}));
    ASSERT_TRUE(send({{"x", x}, {"y", 0.0}, {"z", -5.0},
                      {"amount", 3.0 * GZ_PI}}));
    const auto frames = c.Next("/uwsiltturbid/a", 3);
    ASSERT_EQ(frames.size(), 3u);
    const auto seen = Rgb(frames[2], 80, 60);
    const double water = std::exp(-0.3 * x);
    for (int ch = 0; ch < 3; ++ch)
    {
      const double cloud = sediment[ch] * water + veil[ch] * (1.0 - water);
      const double want = open[ch] * clear + cloud * (1.0 - clear);
      std::cout << "a cloud " << x << " m away, channel " << ch << ": "
                << seen[ch] << " (expected " << want << ", open water "
                << open[ch] << ")\n";
      EXPECT_NEAR(seen[ch], want, 0.015) << x << " m, channel " << ch;
      if (x > 10.0)
        EXPECT_NEAR(seen[ch], open[ch], 0.015) << "seen far away, " << ch;
    }
    // Near, the sediment shows: its red is far from the water's
    if (x < 10.0)
      EXPECT_GT(seen[0], open[0] + 0.1) << "the near cloud is not seen";
  }
  c.server.reset();
}

//////////////////////////////////////////////////
// A silt cloud between the camera and a white plate hides the plate and
// shows the sediment's colour, lit by the daylight at the camera's depth; a
// cloud behind the plate changes nothing; and once the silt has settled
// the plate is as it was.
TEST(Silt, HidesWhatIsBehindItAndSettles)
{
  Capture c("silt_cloud.sdf", {"/uwsilt/a"});
  const auto before = c.Next("/uwsilt/a", 3);
  if (!c.Rendered())
    GTEST_SKIP() << "nothing rendered: no GPU?";
  ASSERT_EQ(before.size(), 3u);
  const double plate = CentreGreen(before[2]);
  ASSERT_GT(plate, 0.2) << "the plate is not lit";

  const auto emit = [&c](double _x, double _amount)
  {
    msgs::Param msg;
    for (const auto &[key, value] :
         {std::make_pair("x", _x), std::make_pair("y", 0.0),
          std::make_pair("z", -5.0), std::make_pair("amount", _amount)})
    {
      auto &v = (*msg.mutable_params())[key];
      v.set_type(msgs::Any::DOUBLE);
      v.set_double_value(value);
    }
    return c.Send("/world/uwsilt/silt/emit", msg);
  };
  // Behind the plate, 6 m away: the plate is 4 m away and hides it
  ASSERT_TRUE(emit(6.0, 1.0));
  const auto behind = c.Next("/uwsilt/a", 3);
  EXPECT_NEAR(CentreGreen(behind[2]), plate, 0.01 * plate)
      << "a cloud behind the plate shows through it";

  // In front, 2 m away: through its middle the murk is about 5 mean free
  // paths when fresh, so the plate is gone and the centre is the
  // sediment's green (0.48) under the daylight at 5 m (K_d 0.01 /m)
  ASSERT_TRUE(emit(2.0, 1.0));
  const auto front = c.Next("/uwsilt/a", 2);
  const double murk = CentreGreen(front[1]);
  std::cout << "plate " << plate << ", through the cloud " << murk
            << ", sediment " << 0.48 * std::exp(-0.05) << "\n";
  EXPECT_NEAR(murk, 0.48 * std::exp(-0.05), 0.05) << "not the sediment";
  EXPECT_GT(std::abs(murk - plate), 0.1) << "the cloud does not hide";

  // Settled: 3 s to 1/e, so in 60 s the clouds are gone
  const auto after = c.Next("/uwsilt/a", 600);
  c.server.reset();
  EXPECT_NEAR(CentreGreen(after.back()), plate, 0.01 * plate)
      << "the silt never settled";
}

//////////////////////////////////////////////////
// With a port of 0.1 m, a camera at the surface sees a waterline across the
// middle: above it the red wall as a camera in the air sees it, below it
// the green wall as a camera under water sees it. 3 cm higher the line is
// lower in the view, where the port's rim meets the water. Without a port
// the camera 3 cm up sees no green at all, only the surface.
TEST(Waterline, APortSplitsTheViewAtTheSurface)
{
  Capture c("waterline.sdf", {"/uwline/line", "/uwline/high", "/uwline/air",
                              "/uwline/deep"});
  const auto line = c.Next("/uwline/line", 3);
  const auto high = c.Next("/uwline/high", 3);
  const auto air = c.Next("/uwline/air", 3);
  const auto deep = c.Next("/uwline/deep", 3);
  if (!c.Rendered())
    GTEST_SKIP() << "nothing rendered: no GPU?";
  ASSERT_EQ(line.size(), 3u);
  const auto &m = line.back();
  ASSERT_EQ(m.height(), 120u);
  const std::uint32_t u = m.width() / 2;

  // Above the line: the red wall, in air
  const auto top = Rgb(m, u, 20);
  const auto topAir = Rgb(air.back(), u, 20);
  EXPECT_GT(top[0], 3.0 * top[1]) << "no red wall above the line";
  for (int ch = 0; ch < 3; ++ch)
    EXPECT_NEAR(top[ch], topAir[ch], 0.03) << "channel " << ch;

  // Below it: the green wall, through the water
  const auto bottom = Rgb(m, u, 100);
  const auto bottomDeep = Rgb(deep.back(), u, 100);
  EXPECT_GT(bottom[1], 3.0 * bottom[0]) << "no green wall below the line";
  for (int ch = 0; ch < 3; ++ch)
    EXPECT_NEAR(bottom[ch], bottomDeep[ch], 0.03) << "channel " << ch;

  // The line: at the horizon for a camera at the surface
  const std::uint32_t row = FirstRowLike(m, bottomDeep);
  std::cout << "waterline at row " << row << " of 120; 3 cm up, at row "
            << FirstRowLike(high.back(), bottomDeep) << "\n";
  EXPECT_NEAR(static_cast<double>(row), 60.0, 4.0);

  // 3 cm up, the water is seen where the surface drawn is inside the
  // port: nearer than 0.8 of its radius, so sin(angle down) > 0.03 / 0.08.
  // At 160 pixels across 1.4 rad that is 38 rows under the horizon.
  const double focal = 80.0 / std::tan(0.7);
  const double expected = 60.0 + focal * std::tan(std::asin(0.03 / 0.08));
  EXPECT_NEAR(static_cast<double>(FirstRowLike(high.back(), bottomDeep)), expected, 8.0);

  // Without a port, 3 cm up is in the air: the surface, no green wall
  const auto setPort = [&c](double _radius)
  {
    auto pub = c.node.Advertise<msgs::Double>(
        "/world/uwline/underwater_rendering/port_radius");
    for (int i = 0; i < 100 && !pub.HasConnections(); ++i)
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    msgs::Double msg;
    msg.set_data(_radius);
    pub.Publish(msg);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    return pub.HasConnections();
  };
  ASSERT_TRUE(setPort(0.0));
  const auto none = c.Next("/uwline/high", 5);
  EXPECT_EQ(FirstRowLike(none.back(), bottomDeep), 120u) << "a waterline without a port";
  // A radius that is not one is no port
  ASSERT_TRUE(setPort(0.1));
  ASSERT_LT(FirstRowLike(c.Next("/uwline/high", 5).back(), bottomDeep), 120u);
  ASSERT_TRUE(setPort(-1.0));
  const auto bad = c.Next("/uwline/high", 5);
  c.server.reset();
  EXPECT_EQ(FirstRowLike(bad.back(), bottomDeep), 120u) << "a port of -1 m";
}

//////////////////////////////////////////////////
// Fog fades a black plate to the fog's colour by exp(-extinction range):
// in fog of 100 m, a plate 10 m away keeps 68 % of its black and one 50 m
// away 14 %. In clear air they are black again. Rain draws streaks that
// move; without rain there are none. A camera under water sees neither.
TEST(Air, FogByRangeAndRainStreaks)
{
  Capture c("air.sdf", {"/uwair/above", "/uwair/below"});
  const auto foggy = c.Next("/uwair/above", 3);
  const auto belowFog = c.Next("/uwair/below", 3);
  if (!c.Rendered())
    GTEST_SKIP() << "nothing rendered: no GPU?";
  ASSERT_EQ(foggy.size(), 3u);
  const auto &m = foggy.back();
  // The near plate fills the left of the view, the far one the right
  const auto nearPlate = Rgb(m, 30, 60);
  const auto farPlate = Rgb(m, 130, 60);
  const double sigma = 3.912023 / 100.0;
  const double fog[3] = {std::pow(0.5, 2.2), std::pow(0.6, 2.2),
                         std::pow(0.7, 2.2)};
  // The range to each pixel: the plates face the camera, 10 and 50 m off
  // along its axis; the pixels are 50 columns either side of the middle
  const double focal = 80.0 / std::tan(0.5);
  const double slant = std::hypot(1.0, 50.0 / focal);
  std::cout << "fog: near " << nearPlate[1] << " (expected "
            << fog[1] * (1.0 - std::exp(-sigma * 10.0 * slant)) << "), far "
            << farPlate[1] << " (expected "
            << fog[1] * (1.0 - std::exp(-sigma * 50.0 * slant)) << ")\n";
  for (int ch = 0; ch < 3; ++ch)
  {
    EXPECT_NEAR(nearPlate[ch],
                fog[ch] * (1.0 - std::exp(-sigma * 10.0 * slant)), 0.02)
        << "channel " << ch;
    EXPECT_NEAR(farPlate[ch],
                fog[ch] * (1.0 - std::exp(-sigma * 50.0 * slant)), 0.02)
        << "channel " << ch;
  }

  const auto set = [&c](const std::string &_key, double _value)
  {
    msgs::Param msg;
    auto &v = (*msg.mutable_params())[_key];
    v.set_type(msgs::Any::DOUBLE);
    v.set_double_value(_value);
    return c.Send("/world/uwair/atmosphere/set", msg);
  };
  // Clear air: the plates are black, as Ogre shades them
  ASSERT_TRUE(set("visibility", 0.0));
  const auto clear = c.Next("/uwair/above", 5);
  const auto belowClear = c.Next("/uwair/below", 5);
  EXPECT_LT(Rgb(clear.back(), 30, 60)[1], 0.01);
  EXPECT_LT(Rgb(clear.back(), 130, 60)[1], 0.01);
  // Under water the air was never drawn: the same image, fog or not
  double worst = 0;
  for (std::uint32_t v = 0; v < 120; v += 7)
    for (std::uint32_t u = 0; u < 160; u += 7)
    {
      worst = std::max(worst, std::abs(G(belowFog.back(), u, v) -
                                       G(belowClear.back(), u, v)));
    }
  EXPECT_LT(worst, 0.005) << "fog drawn for a camera under water";

  // Rain: streaks, brighter than the plate behind them, that move
  ASSERT_TRUE(set("rain_rate", 50.0));
  const auto rain = c.Next("/uwair/above", 8);
  const auto belowRain = c.Next("/uwair/below", 3);
  const auto brightest = [](const msgs::Image &_m)
  {
    double best = 0;
    for (std::uint32_t v = 0; v < _m.height(); ++v)
      for (std::uint32_t u = 0; u < _m.width(); ++u)
        best = std::max(best, G(_m, u, v));
    return best;
  };
  const double streak = brightest(rain.back());
  // Pixels a streak passed between two frames 0.2 s apart
  int moved = 0;
  for (std::uint32_t v = 0; v < 120; ++v)
    for (std::uint32_t u = 0; u < 160; ++u)
    {
      if (std::abs(G(rain[5], u, v) - G(rain[7], u, v)) > 0.02)
        ++moved;
    }
  std::cout << "rain: brightest pixel " << streak << "; " << moved
            << " of 19200 pixels changed in 0.2 s\n";
  EXPECT_GT(streak, 0.03) << "no rain streaks";
  EXPECT_GT(moved, 100) << "the rain does not fall";
  worst = 0;
  for (std::uint32_t v = 0; v < 120; v += 7)
    for (std::uint32_t u = 0; u < 160; u += 7)
    {
      worst = std::max(worst, std::abs(G(belowRain.back(), u, v) -
                                       G(belowClear.back(), u, v)));
    }
  EXPECT_LT(worst, 0.005) << "rain drawn for a camera under water";

  // And none once it stops
  ASSERT_TRUE(set("rain_rate", 0.0));
  const auto dry = c.Next("/uwair/above", 5);
  c.server.reset();
  EXPECT_LT(brightest(dry.back()), 0.02) << "streaks without rain";
}

//////////////////////////////////////////////////
// The sun's glint: with <sunGlint> the water under the sun, where the
// surface mirrors it at the camera, is far brighter than without, and away
// from it the water is as it was. With the sun turned off there is none.
TEST(Glint, TheSunMirroredInTheWater)
{
  std::array<double, 3> middle{};
  std::array<double, 3> corner{};
  const char *worlds[3] = {"glint.sdf", "glint_off.sdf", "glint_nosun.sdf"};
  const char *topics[3] = {"/uwglint/a", "/uwglintoff/a", "/uwglintnosun/a"};
  for (int k = 0; k < 3; ++k)
  {
    Capture c(worlds[k], {topics[k]});
    const auto frames = c.Next(topics[k], 5);
    if (!c.Rendered())
      GTEST_SKIP() << "nothing rendered: no GPU?";
    c.server.reset();
    ASSERT_EQ(frames.size(), 5u);
    // The brightest of the middle of the image: the fine normals break the
    // glint into sparkles, so not every pixel there has one
    for (std::uint32_t v = 50; v < 70; ++v)
      for (std::uint32_t u = 70; u < 90; ++u)
        middle[k] = std::max(middle[k], G(frames.back(), u, v));
    for (std::uint32_t v = 100; v < 118; ++v)
      for (std::uint32_t u = 2; u < 20; ++u)
        corner[k] += G(frames.back(), u, v) / (18.0 * 18.0);
  }
  std::cout << "glint: the middle " << middle[0] << " (" << middle[1]
            << " without), a corner " << corner[0] << " (" << corner[1]
            << " without)\n";
  EXPECT_GT(middle[0], 0.9) << "no glint under the sun";
  EXPECT_GT(middle[0], middle[1] + 0.3);
  EXPECT_NEAR(corner[0], corner[1], 0.02) << "glint far from the sun";
  std::cout << "glint with the sun off: the middle " << middle[2] << "\n";
  EXPECT_LT(middle[2], middle[0] - 0.3) << "a glint with the sun off";
}

//////////////////////////////////////////////////
// The water's surface is drawn above the seabed and the sun casts shadows:
// the seabed is as bright as without the surface, which lets the sunlight
// through.
TEST(Caustics, TheSurfaceDoesNotShadeTheSeabed)
{
  const auto mean = [](const msgs::Image &_m)
  {
    double sum = 0;
    for (std::uint32_t v = 0; v < _m.height(); ++v)
      for (std::uint32_t u = 0; u < _m.width(); ++u)
        sum += G(_m, u, v);
    return sum / (_m.width() * _m.height());
  };
  double open = 0, covered = 0;
  for (const auto &[world, value] :
       {std::pair<std::string, double *>{"caustics_waves.sdf", &open},
        {"caustics_surface.sdf", &covered}})
  {
    // Without caustics: the two runs cannot be held to the same instant of
    // the pattern, and what is checked is only that the surface drawn above
    // does not darken the seabed
    Capture c(world, {"/uwcaustics/a"});
    c.Next("/uwcaustics/a", 1);
    if (!c.Rendered())
      GTEST_SKIP() << "nothing rendered: no GPU?";
    ASSERT_TRUE(c.SetNumber("uwcaustics", "caustics", 0.0)) << world;
    c.Next("/uwcaustics/a", 5);
    // One whole period of the wave (4 s at 10 Hz): the camera's depth
    // under it, and so the veil, rises and falls with the wave
    const auto a = c.Next("/uwcaustics/a", 40);
    if (!c.Rendered())
      GTEST_SKIP() << "nothing rendered: no GPU?";
    c.server.reset();
    ASSERT_EQ(a.size(), 40u);
    for (const auto &m : a)
      *value += mean(m) / 40;
  }
  std::cout << "seabed, linear green: " << open << " without the surface, "
            << covered << " under it\n";
  EXPECT_NEAR(covered, open, 0.02 * open);
}

//////////////////////////////////////////////////
// Open water, 6 m down, nothing in view but the surface above: every pixel
// is the water's own colour, the veil at the camera's depth, whether the
// ray ends on the surface or on nothing at all. Above the water the
// background is untouched.
TEST(OpenWater, TheWatersColourUnderItTheBackgroundAboveIt)
{
  // The veil just below the surface, 0.3 in the green, faded by the
  // daylight's attenuation over the camera's depth.
  const double expected = 0.3 * std::exp(-0.1 * 6);
  const auto range = [](const msgs::Image &_m, double &_low, double &_high)
  {
    _low = 1e9;
    _high = -1e9;
    for (std::uint32_t v = 0; v < _m.height(); ++v)
    {
      for (std::uint32_t u = 0; u < _m.width(); ++u)
      {
        _low = std::min(_low, G(_m, u, v));
        _high = std::max(_high, G(_m, u, v));
      }
    }
  };
  // Without a sky and with one, a camera and an RGBD camera under the
  // water: the RGBD camera's colour pass paints where nothing was hit with
  // the background colour unless told there is a background, and the sky
  // is drawn wherever nothing was drawn yet
  for (const std::string world : {"open_water.sdf", "open_water_sky.sdf"})
  {
    SCOPED_TRACE(world);
    Capture c(world, {"/uwopen/under", "/uwopen/rgbd/image", "/uwopen/above"});
    const auto under = c.Next("/uwopen/under", 10);
    const auto rgbd = c.Next("/uwopen/rgbd/image", 1);
    const auto above = c.Next("/uwopen/above", 1);
    if (!c.Rendered())
      GTEST_SKIP() << "nothing rendered: no GPU?";
    c.server.reset();
    ASSERT_EQ(under.size(), 10u);
    ASSERT_EQ(rgbd.size(), 1u);
    ASSERT_EQ(above.size(), 1u);
    for (const auto *m : {&under.back(), &rgbd[0]})
    {
      double low, high;
      range(*m, low, high);
      std::cout << world << ", " << (m == &rgbd[0] ? "RGBD" : "camera")
                << ": open water, linear green " << low << " to " << high
                << ", the veil is " << expected << "\n";
      EXPECT_NEAR(low, expected, 0.1 * expected);
      EXPECT_NEAR(high, expected, 0.1 * expected);
    }

    // The top of the image above the water: the scene's background, 0.9
    // grey, or the sky, blue; not the backdrop, the veil, greener than it
    // is blue
    const auto &t = above[0];
    const auto *top = reinterpret_cast<const std::uint8_t *>(
        t.data().data() + 2 * t.step() + 3 * (t.width() / 2));
    std::cout << "above the water, the top is " << int(top[0]) << " "
              << int(top[1]) << " " << int(top[2]) << "\n";
    EXPECT_GT(top[2], 120);
    EXPECT_GE(top[2], top[1]);
  }
}

//////////////////////////////////////////////////
// An RGBD camera above the water, with no sky: nothing past its far plane
// shows in its colour image, with the renderer as without it. Only the
// cameras under the water keep the backdrop.
TEST(OpenWater, AnRgbdCameraInAirSeesNothingPastItsFarPlane)
{
  const auto red = [](const msgs::Image &_m)
  {
    std::size_t n = 0;
    for (std::uint32_t v = 0; v < _m.height(); ++v)
    {
      const auto *row = reinterpret_cast<const std::uint8_t *>(
          _m.data().data() + v * _m.step());
      for (std::uint32_t u = 0; u < _m.width(); ++u)
        n += row[3 * u] > 100 && row[3 * u + 1] < 60;
    }
    return n;
  };
  std::size_t seen[2]{0, 0};
  for (const bool gpu : {false, true})
  {
    Capture c(gpu ? "rgbd_air.sdf" : "rgbd_air_off.sdf",
              {"/uwrgbdair/rgbd/image"});
    const auto frames = c.Next("/uwrgbdair/rgbd/image", 3);
    if (!c.Rendered())
      GTEST_SKIP() << "nothing rendered: no GPU?";
    c.server.reset();
    ASSERT_EQ(frames.size(), 3u);
    seen[gpu] = red(frames.back());
  }
  std::cout << "red pixels past the far plane: " << seen[0]
            << " without the renderer, " << seen[1] << " with it\n";
  EXPECT_EQ(seen[0], 0u);
  EXPECT_EQ(seen[1], seen[0]);
}

//////////////////////////////////////////////////
// Marine snow at night: lamps on, specks, fixed in the world (the same in
// two frames of a still camera); lamps off, nothing to see; the depth image
// the same with and without snow.
TEST(MarineSnow, LitByLampsFixedInTheWorld)
{
  Capture c("snow.sdf", {"/uwsnow/cam/image", "/uwsnow/cam/depth_image"});
  const auto on = c.Next("/uwsnow/cam/image", 2);
  const auto depthSnow = c.Next("/uwsnow/cam/depth_image", 1);
  ASSERT_EQ(on.size(), 2u);

  // Specks: pixels much brighter than their row neighbours.
  const auto specks = [](const msgs::Image &_m)
  {
    std::vector<std::size_t> out;
    for (std::uint32_t v = 0; v < _m.height(); ++v)
      for (std::uint32_t u = 2; u + 2 < _m.width(); ++u)
      {
        const double g = G(_m, u, v);
        const double around = 0.5 * (G(_m, u - 2, v) + G(_m, u + 2, v));
        if (g > around + 0.02 && g > 1.5 * around)
          out.push_back(v * _m.width() + u);
      }
    return out;
  };
  const auto s0 = specks(on[0]), s1 = specks(on[1]);
  std::size_t same = 0;
  for (auto i : s0)
    same += std::binary_search(s1.begin(), s1.end(), i);
  std::cout << "specks " << s0.size() << ", " << same << " in both frames\n";
  EXPECT_GT(s0.size(), 20u) << "no marine snow in the lamps' light";
  EXPECT_GE(same, s0.size() * 9 / 10) << "the snow moves";

  // Lamps off.
  auto pub = c.node.Advertise<msgs::Param>(
      "/world/uwsnow/water_optics/set");
  msgs::Param noSnow;
  (*noSnow.mutable_params())["marine_snow"].set_type(msgs::Any::DOUBLE);
  (*noSnow.mutable_params())["marine_snow"].set_double_value(0.0);
  for (int i = 0; i < 50 && !pub.HasConnections(); ++i)
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  pub.Publish(noSnow);
  for (int i = 0; i < 40; ++i)
    c.Step();
  const auto off = c.Next("/uwsnow/cam/image", 1);
  const auto depthNone = c.Next("/uwsnow/cam/depth_image", 1);
  if (!c.Rendered())
    GTEST_SKIP() << "nothing rendered: no GPU?";
  c.server.reset();
  ASSERT_EQ(off.size(), 1u);
  EXPECT_LT(specks(off[0]).size(), s0.size() / 10) << "specks without snow";
  ASSERT_EQ(depthSnow.size(), 1u);
  ASSERT_EQ(depthNone.size(), 1u);
  EXPECT_EQ(depthSnow[0].data(), depthNone[0].data())
      << "the snow changed the depth image";
}

//////////////////////////////////////////////////
// A lamp too dim to matter is left out of the shader (its beam's march is
// the costliest part). In the dark, a seabed under such a lamp stays black;
// lit by it, it would be about 30 of 255.
TEST(Lamps, OneThatGivesNoLightIsLeftOut)
{
  Capture c("flat_idle_lamp.sdf", {"/uwflat/a"});
  const auto a = c.Next("/uwflat/a", 1);
  if (!c.Rendered())
    GTEST_SKIP() << "nothing rendered: no GPU?";
  c.server.reset();
  ASSERT_EQ(a.size(), 1u);
  int brightest = 0;
  for (const char b : a[0].data())
    brightest = std::max(brightest, static_cast<int>(
        static_cast<std::uint8_t>(b)));
  std::cout << "under the idle lamp, the brightest pixel is " << brightest
            << " of 255\n";
  EXPECT_LE(brightest, 1);
}

//////////////////////////////////////////////////
// <quality>: low and high are close to medium, the default, each with its
// marine snow; a value it does not know is medium, the same image, and so
// is medium when it is named.
TEST(Quality, LowAndHighCloseToMediumUnknownIsMedium)
{
  const std::vector<std::string> worlds{"snow.sdf", "snow_low.sdf",
                                        "snow_high.sdf", "snow_ultra.sdf",
                                        "snow_medium.sdf"};
  std::vector<double> mean(worlds.size(), 0.0);
  std::vector<std::size_t> bright(worlds.size(), 0);
  std::vector<std::string> pixels(worlds.size());
  for (std::size_t k = 0; k < worlds.size(); ++k)
  {
    const std::string topic = "/uwsnow/cam/image";
    Capture c(worlds[k], {topic});
    const auto f = c.Next(topic, 1);
    if (!c.Rendered())
      GTEST_SKIP() << "nothing rendered: no GPU?";
    c.server.reset();
    ASSERT_EQ(f.size(), 1u) << worlds[k];
    const auto &m = f[0];
    pixels[k] = m.data();
    for (std::uint32_t v = 0; v < m.height(); ++v)
    {
      for (std::uint32_t u = 2; u + 2 < m.width(); ++u)
      {
        const double g = G(m, u, v);
        mean[k] += g / (m.width() * m.height());
        const double around = 0.5 * (G(m, u - 2, v) + G(m, u + 2, v));
        bright[k] += g > around + 0.02 && g > 1.5 * around;
      }
    }
  }
  std::cout << "linear green, medium " << mean[0] << ", low " << mean[1]
            << ", high " << mean[2] << "; specks " << bright[0] << ", "
            << bright[1] << " and " << bright[2] << "\n";
  for (std::size_t k : {1u, 2u})
  {
    EXPECT_NEAR(mean[k], mean[0], 0.1 * mean[0]) << worlds[k];
    EXPECT_GT(bright[k], 5u) << "no marine snow: " << worlds[k];
  }
  EXPECT_EQ(pixels[3], pixels[0]) << "an unknown quality is not medium";
  EXPECT_EQ(pixels[4], pixels[0]) << "medium, named, is not the default";
}

//////////////////////////////////////////////////
// At night with the lamps off there is no light for the snow to show.
TEST(MarineSnow, DarkWithoutLamps)
{
  Capture c("snow_dark.sdf", {"/uwsnowdark/cam/image"});
  const auto f = c.Next("/uwsnowdark/cam/image", 1);
  if (!c.Rendered())
    GTEST_SKIP() << "nothing rendered: no GPU?";
  c.server.reset();
  ASSERT_EQ(f.size(), 1u);
  int bright = 0;
  for (std::size_t i = 0; i < f[0].data().size(); ++i)
    bright += static_cast<std::uint8_t>(f[0].data()[i]) > 2;
  EXPECT_EQ(bright, 0) << "something glows with no light";
}

//////////////////////////////////////////////////
// Depth is measured below the wave over the camera, not below the still
// water: under a wave of amplitude 0.5 m a camera 0.15 m above the still
// level is under water for part of each period (40 % of it) and one 0.15 m
// below is in air for as long. Under water the panel 2 m away is dim.
TEST(WaveDepth, TheCameraIsUnderTheWaveNotTheStillLevel)
{
  Capture c("wave_depth.sdf", {"/uwwavedepth/above", "/uwwavedepth/below"});
  // Let the wave grow.
  c.Next("/uwwavedepth/above", 30);
  // Eight seconds, two periods.
  c.Next("/uwwavedepth/above", 80);
  c.Next("/uwwavedepth/below", 1);
  c.server.reset();
  const auto above = c.Last("/uwwavedepth/above", 80);
  const auto below = c.Last("/uwwavedepth/below", 80);
  ASSERT_EQ(above.size(), 80u);
  ASSERT_EQ(below.size(), 80u);
  // The bottom rows: rays that go down, so all their range is in water.
  const auto brightness = [](const msgs::Image &_m)
  {
    double sum = 0;
    int n = 0;
    for (std::uint32_t v = 3 * _m.height() / 4; v < _m.height(); ++v)
      for (std::uint32_t u = 0; u < _m.width(); ++u, ++n)
        sum += G(_m, u, v);
    return sum / n;
  };
  const auto stamp = [](const msgs::Image &_m)
  {
    return _m.header().stamp().sec() * 1000000000LL +
           _m.header().stamp().nsec();
  };
  double air = 0;
  for (const auto &m : above)
    air = std::max(air, brightness(m));
  ASSERT_GT(air, 0.1) << "the panel is not in view";
  std::map<long long, bool> aboveUnder;
  int nAbove = 0, nBelow = 0, both = 0, wrong = 0;
  for (const auto &m : above)
  {
    const bool under = brightness(m) < 0.5 * air;
    aboveUnder[stamp(m)] = under;
    nAbove += under;
  }
  for (const auto &m : below)
  {
    const bool under = brightness(m) < 0.5 * air;
    nBelow += under;
    const auto it = aboveUnder.find(stamp(m));
    if (it == aboveUnder.end())
      continue;
    ++both;
    // The higher camera is never under water while the lower is in air.
    wrong += it->second && !under;
  }
  std::cout << "under water: the camera above the still level in " << nAbove
            << " of 80 frames (32 expected), the one below in " << nBelow << " (48)"
            << "; frames of the same instant " << both << "\n";
  EXPECT_GE(nAbove, 24) << "never under the crest";
  EXPECT_LE(nAbove, 40);
  EXPECT_GE(nBelow, 40);
  EXPECT_LE(nBelow, 56) << "never above the trough";
  EXPECT_GT(both, 60);
  EXPECT_EQ(wrong, 0);
}

//////////////////////////////////////////////////
// A slow camera beside a fast one, at the same place under the waves: each
// frame of the slow one is, pixel for pixel, the fast one's of the same
// instant. The surface over a camera is asked for each pass, whatever the
// camera's rate, not kept from a frame before.
void SlowBesideFast(const std::string &_world)
{
  SCOPED_TRACE(_world);
  Capture c(_world, {"/uwrates/fast", "/uwrates/slow"});
  // Eight seconds, two wave periods, after the wave has grown
  c.Next("/uwrates/fast", 30);
  if (!c.Rendered())
    GTEST_SKIP() << "nothing rendered: no GPU?";
  c.Next("/uwrates/fast", 80);
  c.Next("/uwrates/slow", 1);
  c.server.reset();
  const auto fast = c.Last("/uwrates/fast", 200);
  const auto slow = c.Last("/uwrates/slow", 16);
  const auto stamp = [](const msgs::Image &_m)
  {
    return _m.header().stamp().sec() * 1000000000LL +
           _m.header().stamp().nsec();
  };
  std::map<long long, const msgs::Image *> byStamp;
  for (const auto &m : fast)
    byStamp[stamp(m)] = &m;
  int same = 0, differ = 0;
  std::set<std::string> distinct;
  for (const auto &m : slow)
  {
    const auto it = byStamp.find(stamp(m));
    if (it == byStamp.end())
      continue;
    (it->second->data() == m.data() ? same : differ) += 1;
    distinct.insert(m.data());
  }
  std::cout << "slow frames: " << same << " the fast one's, " << differ
            << " not; " << distinct.size() << " different images\n";
  EXPECT_GE(same + differ, 10);
  EXPECT_EQ(differ, 0);
  EXPECT_GE(distinct.size(), 2u) << "the wave did not move the water";
}

//////////////////////////////////////////////////
TEST(WaveDepth, ASlowCameraBesideAFastOne)
{
  SlowBesideFast("wave_depth_rates.sdf");
}

//////////////////////////////////////////////////
// The same on an FFT sea, whose grid the simulation advances while the
// cameras render: the renderer asks an engine of its own, never the one
// being advanced, so the slow camera's frames are still the fast one's.
TEST(WaveDepth, ASlowCameraBesideAFastOneOnAnFftSea)
{
  SlowBesideFast("wave_depth_rates_fft.sdf");
}

//////////////////////////////////////////////////
// A camera at the still level, away from the origin, under a wave along x:
// the test follows the depth below the wave at the camera at every step,
// with a sampler of its own on the simulation thread, and each frame is
// under water exactly when the depth of its own instant says so. A depth
// of another instant (half a second off), or of another place (x and y
// swapped), disagrees on many frames.
TEST(WaveDepth, EachFrameAtTheDepthOfItsInstantAndPlace)
{
  std::mutex mutex;
  std::map<long long, double> depthAt;
  std::map<long long, msgs::Image> frames;
  bool rendered = false;
  transport::Node node;
  std::function<void(const msgs::Image &)> cb = [&](const msgs::Image &_m)
  {
    const std::lock_guard<std::mutex> lock(mutex);
    rendered = true;
    frames[_m.header().stamp().sec() * 1000000000LL +
           _m.header().stamp().nsec()] = _m;
  };
  node.Subscribe("/uwwavewhere/cam", cb);
  water_optics::WaterOpticsSampler sampler;
  TestFixture fixture(common::joinPaths(TEST_WORLD_DIR,
                                        "wave_depth_where.sdf"));
  fixture.OnPostUpdate([&](const UpdateInfo &_info,
                           const EntityComponentManager &_ecm)
  {
    sampler.Sync(_ecm);
    const double d = sampler.Depth({7.0, -2.0, 0.0}, _info.simTime);
    const std::lock_guard<std::mutex> lock(mutex);
    depthAt[std::chrono::duration_cast<std::chrono::nanoseconds>(
        _info.simTime).count()] = d;
  }).Finalize();
  // Let the wave grow, then eight seconds, two periods
  for (int i = 0; i < 4000; ++i)
  {
    {
      const std::lock_guard<std::mutex> lock(mutex);
      if (frames.size() >= 110 || (i == 100 && !rendered))
        break;
    }
    fixture.Server()->Run(true, 5, false);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  fixture.Server()->Stop();
  const std::lock_guard<std::mutex> lock(mutex);
  if (!rendered)
    GTEST_SKIP() << "nothing rendered: no GPU?";
  ASSERT_GE(frames.size(), 110u);
  const auto brightness = [](const msgs::Image &_m)
  {
    double sum = 0;
    int n = 0;
    for (std::uint32_t v = 3 * _m.height() / 4; v < _m.height(); ++v)
      for (std::uint32_t u = 0; u < _m.width(); ++u, ++n)
        sum += G(_m, u, v);
    return sum / n;
  };
  double air = 0;
  for (const auto &[stamp, m] : frames)
    air = std::max(air, brightness(m));
  ASSERT_GT(air, 0.1) << "the panel is not in view";
  int checked = 0, wrong = 0, under = 0;
  for (const auto &[stamp, m] : frames)
  {
    if (stamp < 3000000000LL)
      continue;
    const auto it = depthAt.find(stamp);
    ASSERT_NE(it, depthAt.end()) << "no step at a frame's stamp";
    // Clear of the surface, where a frame cannot be either
    if (std::abs(it->second) < 0.05)
      continue;
    ++checked;
    const bool isUnder = brightness(m) < 0.5 * air;
    under += isUnder;
    wrong += isUnder != (it->second > 0.0);
  }
  std::cout << "frames checked " << checked << ", under water " << under
            << ", not as the depth of their instant says " << wrong << "\n";
  EXPECT_GE(checked, 50);
  EXPECT_GT(under, checked / 5) << "never under the wave";
  EXPECT_LT(under, checked * 4 / 5) << "never above it";
  EXPECT_EQ(wrong, 0);
}

//////////////////////////////////////////////////
// What nothing lights (Ogre's unlit shaders: a particle emitter's particles)
// is seen through the water too: particles 2 m away have the colour they
// have in air, faded over the 2 m, plus the veil built over them.
TEST(Unlit, FadesAndTakesTheVeil)
{
  Capture c("unlit.sdf", {"/uwunlit/air", "/uwunlit/water"});
  // The middle of the image: 2 m of water, within 1 %.
  const auto centre = [](const msgs::Image &_m)
  {
    double sum = 0;
    int n = 0;
    for (std::uint32_t v = _m.height() / 2 - 4; v < _m.height() / 2 + 4; ++v)
      for (std::uint32_t u = _m.width() / 2 - 4; u < _m.width() / 2 + 4;
           ++u, ++n)
        sum += G(_m, u, v);
    return sum / n;
  };
  // The emitter starts after a while of the clock's time, not the
  // simulation's: wait for the first particle, up to 30 s.
  std::vector<msgs::Image> air, water;
  for (int i = 0; i < 300; ++i)
  {
    air = c.Next("/uwunlit/air", 1);
    ASSERT_EQ(air.size(), 1u);
    if (centre(air[0]) > 0.1)
      break;
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  air = c.Next("/uwunlit/air", 2);
  water = c.Next("/uwunlit/water", 2);
  ASSERT_EQ(air.size(), 2u);
  ASSERT_EQ(water.size(), 2u);
  const double inAir = centre(air[1]);
  const double inWater = centre(water[1]);
  const double expected = inAir * std::exp(-0.5 * 2) +
                          0.2 * (1 - std::exp(-0.5 * 2));
  std::cout << "particles, linear green: in air " << inAir << ", in water "
            << inWater << ", expected " << expected << "\n";
  ASSERT_GT(inAir, 0.1) << "no particles in view";
  EXPECT_NEAR(inWater, expected, 0.02);

  // The renderer's model removed: no water drawn, the particles as in air
  ASSERT_TRUE(c.Remove("uwunlit", "underwater_optics"));
  c.Next("/uwunlit/water", 5);
  water = c.Next("/uwunlit/water", 1);
  air = c.Next("/uwunlit/air", 1);
  c.server.reset();
  ASSERT_EQ(water.size(), 1u);
  ASSERT_EQ(air.size(), 1u);
  std::cout << "renderer removed: particles in water " << centre(water[0])
            << ", in air " << centre(air[0]) << "\n";
  EXPECT_NEAR(centre(water[0]), centre(air[0]), 0.02)
      << "the water is still drawn on what is unlit";
}

//////////////////////////////////////////////////
// What nothing lights is seen through the water by the wave's depth too,
// not the still level's: particles beside a camera 0.15 m above the still
// level, under a wave of amplitude 0.5 m, are faded in some frames, as the
// crest passes over it, and as in air in others. Compared frame by frame
// with the same particles seen in air.
TEST(Unlit, UnderTheWaveNotTheStillLevel)
{
  Capture c("unlit_wave.sdf", {"/uwunlitwave/air", "/uwunlitwave/water"});
  const auto centre = [](const msgs::Image &_m)
  {
    double sum = 0;
    int n = 0;
    for (std::uint32_t v = _m.height() / 2 - 4; v < _m.height() / 2 + 4; ++v)
      for (std::uint32_t u = _m.width() / 2 - 4; u < _m.width() / 2 + 4;
           ++u, ++n)
        sum += G(_m, u, v);
    return sum / n;
  };
  // Wait for the first particle, up to 30 s of the clock
  for (int i = 0; i < 300; ++i)
  {
    const auto air = c.Next("/uwunlitwave/air", 1);
    ASSERT_EQ(air.size(), 1u);
    if (centre(air[0]) > 0.1)
      break;
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  // Eight seconds, two periods
  c.Next("/uwunlitwave/air", 80);
  c.Next("/uwunlitwave/water", 1);
  c.server.reset();
  const auto air = c.Last("/uwunlitwave/air", 80);
  const auto water = c.Last("/uwunlitwave/water", 80);
  const auto stamp = [](const msgs::Image &_m)
  {
    return _m.header().stamp().sec() * 1000000000LL +
           _m.header().stamp().nsec();
  };
  std::map<long long, double> inAir;
  for (const auto &m : air)
    inAir[stamp(m)] = centre(m);
  int both = 0, faded = 0, clear = 0;
  for (const auto &m : water)
  {
    const auto it = inAir.find(stamp(m));
    if (it == inAir.end() || it->second < 0.1)
      continue;
    ++both;
    const double ratio = centre(m) / it->second;
    faded += ratio < 0.8;
    clear += ratio > 0.9;
  }
  std::cout << "unlit beside a camera under the wave: " << faded
            << " frames faded, " << clear << " as in air, of " << both
            << "\n";
  EXPECT_GE(both, 40);
  EXPECT_GE(faded, both / 10) << "never under the crest";
  EXPECT_GE(clear, both / 10) << "never above the trough";
}

//////////////////////////////////////////////////
// Sensors that are not colour cameras do not see the water, nor the
// backdrop drawn around the world: a lidar's scan (open water out of range),
// a thermal image and a bounding box camera's boxes are the same with the
// GPU path and without it.
TEST(Backdrop, LidarThermalAndBoxesUntouched)
{
  struct Seen
  {
    msgs::LaserScan scan;
    msgs::Image thermal;
    msgs::AnnotatedAxisAligned2DBox_V boxes;
    bool rendered{false};
  };
  const auto see = [](const std::string &_world)
  {
    Seen seen;
    std::mutex m;
    int got = 0;
    const auto late = [](const msgs::Header &_h)
    { return _h.stamp().sec() >= 1; };
    transport::Node node;
    std::function<void(const msgs::LaserScan &)> onScan =
        [&](const msgs::LaserScan &_msg)
        {
          const std::lock_guard<std::mutex> lock(m);
          seen.rendered = true;
          if (late(_msg.header()) && !seen.scan.ranges_size())
          {
            seen.scan = _msg;
            ++got;
          }
        };
    std::function<void(const msgs::Image &)> onThermal =
        [&](const msgs::Image &_msg)
        {
          const std::lock_guard<std::mutex> lock(m);
          seen.rendered = true;
          if (late(_msg.header()) && !seen.thermal.width())
          {
            seen.thermal = _msg;
            ++got;
          }
        };
    std::function<void(const msgs::AnnotatedAxisAligned2DBox_V &)> onBoxes =
        [&](const msgs::AnnotatedAxisAligned2DBox_V &_msg)
        {
          const std::lock_guard<std::mutex> lock(m);
          if (late(_msg.header()) && !seen.boxes.has_header())
          {
            seen.boxes = _msg;
            ++got;
          }
        };
    node.Subscribe("/uwsensors/lidar", onScan);
    node.Subscribe("/uwsensors/thermal", onThermal);
    node.Subscribe("/uwsensors/boxes", onBoxes);
    ServerConfig config;
    config.SetSdfFile(common::joinPaths(TEST_WORLD_DIR, _world));
    auto server = std::make_unique<Server>(config);
    for (int i = 0; i < 4000; ++i)
    {
      {
        const std::lock_guard<std::mutex> lock(m);
        if (got == 3 || (i == 100 && !seen.rendered))
          break;
      }
      server->Run(true, 5, false);
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    server.reset();
    node.Unsubscribe("/uwsensors/lidar");
    node.Unsubscribe("/uwsensors/thermal");
    node.Unsubscribe("/uwsensors/boxes");
    const std::lock_guard<std::mutex> lock(m);
    EXPECT_TRUE(!seen.rendered || got == 3) << _world << ": topics missing";
    return seen;
  };
  const Seen off = see("sensors_off.sdf");
  if (!off.rendered)
    GTEST_SKIP() << "nothing rendered: no GPU?";
  const Seen on = see("sensors_on.sdf");

  // The lidar: the box in the middle, open water out of range elsewhere
  ASSERT_GT(off.scan.ranges_size(), 0);
  ASSERT_EQ(on.scan.ranges_size(), off.scan.ranges_size());
  int hits = 0, misses = 0, differ = 0;
  for (int i = 0; i < off.scan.ranges_size(); ++i)
  {
    const double a = off.scan.ranges(i), b = on.scan.ranges(i);
    std::isfinite(a) && a < 50 ? ++hits : ++misses;
    differ += !(a == b || (!std::isfinite(a) && !std::isfinite(b)));
  }
  std::cout << "lidar: " << hits << " hits, " << misses << " out of range, "
            << differ << " different\n";
  EXPECT_GT(hits, 0);
  EXPECT_GT(misses, 0) << "the lidar hit something in open water";
  EXPECT_EQ(differ, 0);

  // The thermal image, byte for byte
  ASSERT_GT(off.thermal.width(), 0u);
  EXPECT_EQ(on.thermal.data(), off.thermal.data());

  // The boxes: the target's alone, in the same place
  ASSERT_EQ(off.boxes.annotated_box_size(), 1);
  ASSERT_EQ(on.boxes.annotated_box_size(), 1);
  const auto &a = off.boxes.annotated_box(0), &b = on.boxes.annotated_box(0);
  EXPECT_EQ(b.label(), a.label());
  EXPECT_EQ(b.box().min_corner().x(), a.box().min_corner().x());
  EXPECT_EQ(b.box().max_corner().y(), a.box().max_corner().y());
}
