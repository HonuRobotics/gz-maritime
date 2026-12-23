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
// The camera effects' systems in worlds, stepped from the test. Without
// rendering (test/worlds/glare_headless.sdf): where the glare's system
// says the sun is, its set topic, a sensor that is not a camera, a camera
// spawned at run time. Rendered (test/worlds/glare.sdf): the sun shows
// where the system says it is, a disabled pass leaves the image as it is,
// with nothing to draw the pass is off, and a shader that does not compile
// (test/broken_shaders) turns the pass off, not the camera. Rendered
// (test/worlds/twins.sdf): the pass on cameras named as
// gz_sensors_rosidl_buffer names its own; with a map drawn once
// (test/worlds/twins_map.sdf), the map on them too.
//
// The rendered tests need a GPU; without one no image comes and they
// skip, unless GZ_CAMERA_EFFECTS_EXPECT_GPU is set, when they fail.

#include <gtest/gtest.h>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/entity_factory.pb.h>
#include <gz/msgs/image.pb.h>
#include <gz/msgs/param.pb.h>

#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include <gz/common/Filesystem.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/transport/Node.hh>

using namespace gz;
using namespace sim;

namespace
{
/// \brief A topic of a camera's glare.
/// \param[in] _world The world.
/// \param[in] _model The camera's model.
/// \param[in] _leaf `set` or `state`.
/// \return The topic.
std::string Topic(const std::string &_world, const std::string &_model,
                  const std::string &_leaf)
{
  return "/world/" + _world + "/model/" + _model +
      "/link/link/sensor/camera/glare/" + _leaf;
}

/// \brief Stamp of a message's header, in nanoseconds.
/// \param[in] _header The header.
/// \return The stamp.
std::int64_t Stamp(const msgs::Header &_header)
{
  return _header.stamp().sec() * 1000000000LL + _header.stamp().nsec();
}

/// \brief A camera's images.
class Images
{
  /// \brief Subscribe.
  /// \param[in] _topic Topic.
  public: explicit Images(const std::string &_topic)
  {
    this->node.Subscribe(_topic, &Images::OnImage, this);
  }

  /// \brief How many images came.
  /// \return The count.
  public: std::uint64_t Count()
  {
    const std::lock_guard<std::mutex> lock(this->mutex);
    return this->count;
  }

  /// \brief The last image's pixels.
  /// \return Them.
  public: std::string Last()
  {
    const std::lock_guard<std::mutex> lock(this->mutex);
    return this->last;
  }

  /// \brief Whether an image came with a stamp.
  /// \param[in] _stamp Nanoseconds.
  /// \return True if one did.
  public: bool HadStamp(std::int64_t _stamp)
  {
    const std::lock_guard<std::mutex> lock(this->mutex);
    return this->stamps.count(_stamp) > 0;
  }

  /// \brief An image came.
  /// \param[in] _msg The image.
  private: void OnImage(const msgs::Image &_msg)
  {
    const std::lock_guard<std::mutex> lock(this->mutex);
    this->last = _msg.data();
    this->stamps.insert(Stamp(_msg.header()));
    ++this->count;
  }

  /// \brief Guards the rest.
  private: std::mutex mutex;

  /// \brief The last image's pixels.
  private: std::string last;

  /// \brief The stamps of every image.
  private: std::set<std::int64_t> stamps;

  /// \brief How many images came.
  private: std::uint64_t count{0};

  /// \brief Transport node. Last, so it is destroyed first.
  private: transport::Node node;
};

/// \brief Bytes that differ between two images by more than a little.
/// \param[in] _a One image.
/// \param[in] _b The other.
/// \return The count of bytes that differ by more than 24.
int Changed(const std::string &_a, const std::string &_b)
{
  if (_a.size() != _b.size())
    return static_cast<int>(std::max(_a.size(), _b.size()));
  int n{0};
  for (std::size_t i = 0; i < _a.size(); ++i)
  {
    const int d = static_cast<unsigned char>(_a[i]) -
        static_cast<unsigned char>(_b[i]);
    if (std::abs(d) > 24)
      ++n;
  }
  return n;
}

/// \brief The last state a lens published.
class State
{
  /// \brief Subscribe.
  /// \param[in] _topic The state topic.
  public: explicit State(const std::string &_topic)
  {
    this->node.Subscribe(_topic, &State::OnState, this);
  }

  /// \brief A value of the last state.
  /// \param[in] _key Its key.
  /// \return It, as a double, or NaN before it came.
  public: double Value(const std::string &_key)
  {
    const std::lock_guard<std::mutex> lock(this->mutex);
    const auto it = this->values.find(_key);
    return it == this->values.end() ?
        std::numeric_limits<double>::quiet_NaN() : it->second;
  }

  /// \brief How many states came.
  /// \return The count.
  public: std::uint64_t Seen()
  {
    const std::lock_guard<std::mutex> lock(this->mutex);
    return this->seen;
  }

  /// \brief A state came.
  /// \param[in] _msg The state.
  private: void OnState(const msgs::Param &_msg)
  {
    const std::lock_guard<std::mutex> lock(this->mutex);
    ++this->seen;
    for (const auto &[key, value] : _msg.params())
    {
      switch (value.type())
      {
        case msgs::Any::DOUBLE:
          this->values[key] = value.double_value();
          break;
        case msgs::Any::INT32:
          this->values[key] = value.int_value();
          break;
        case msgs::Any::BOOLEAN:
          this->values[key] = value.bool_value() ? 1.0 : 0.0;
          break;
        default:
          break;
      }
    }
  }

  /// \brief Guards the rest.
  private: std::mutex mutex;

  /// \brief How many states came.
  private: std::uint64_t seen{0};

  /// \brief The last state's values.
  private: std::map<std::string, double> values;

  /// \brief Transport node. Last, so it is destroyed first.
  private: transport::Node node;
};

/// \brief Publish one set message.
/// \param[in] _topic The set topic.
/// \param[in] _values Keys and numbers.
/// \return True if someone was subscribed.
bool Set(const std::string &_topic,
         const std::map<std::string, double> &_values)
{
  transport::Node node;
  auto pub = node.Advertise<msgs::Param>(_topic);
  for (int i = 0; i < 100 && !pub.HasConnections(); ++i)
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  if (!pub.HasConnections())
    return false;
  msgs::Param msg;
  for (const auto &[key, value] : _values)
  {
    msgs::Any &any = (*msg.mutable_params())[key];
    any.set_type(msgs::Any::DOUBLE);
    any.set_double_value(value);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  pub.Publish(msg);
  return true;
}

/// \brief A server on a world, rendered headless and stepped from the test.
/// \param[in] _world The world's file in TEST_WORLD_DIR.
/// \return The server.
std::unique_ptr<Server> Start(const std::string &_world)
{
  ServerConfig config;
  config.SetSdfFile(common::joinPaths(TEST_WORLD_DIR, _world));
  config.SetHeadlessRendering(true);
  return std::make_unique<Server>(config);
}

/// \brief Step until a condition holds, a camera frame (100 steps) at a
/// time, letting transport deliver between.
/// \param[in,out] _server The server.
/// \param[in] _ok The condition.
/// \param[in] _frames At most this many frames.
/// \return True if it held.
bool StepUntil(Server &_server, const std::function<bool()> &_ok,
               int _frames)
{
  for (int i = 0; i < _frames; ++i)
  {
    if (_ok())
      return true;
    _server.Run(true, 100, false);
    // Images go out on the render thread; let them land
    for (int k = 0; k < 25 && !_ok(); ++k)
      std::this_thread::sleep_for(std::chrono::milliseconds(4));
  }
  return _ok();
}

/// \brief Step a few frames and return the last image after them.
/// \param[in,out] _server The server.
/// \param[in,out] _images The camera's images.
/// \param[in] _frames At least this many new images.
/// \return The image, or none if they did not come.
std::optional<std::string> Frame(Server &_server, Images &_images,
                                 int _frames = 2)
{
  const std::uint64_t seen = _images.Count();
  if (!StepUntil(_server, [&]() { return _images.Count() >=
          seen + static_cast<std::uint64_t>(_frames); }, 10 * _frames))
  {
    return std::nullopt;
  }
  return _images.Last();
}

/// \brief Whether this machine must render.
/// \return True if GZ_CAMERA_EFFECTS_EXPECT_GPU is set and not empty.
bool ExpectGpu()
{
  const char *env = std::getenv("GZ_CAMERA_EFFECTS_EXPECT_GPU");
  return env != nullptr && *env != '\0';
}
}  // namespace

/// \brief Skip, or fail where a GPU is expected, when no image came.
#define REQUIRE_RENDERING(_image)                                          \
  if (!(_image))                                                           \
  {                                                                        \
    if (ExpectGpu())                                                       \
      FAIL() << "no camera image, and GZ_CAMERA_EFFECTS_EXPECT_GPU is set";    \
    GTEST_SKIP() << "no camera image: this machine cannot render";         \
  }

namespace
{
/// \brief Where an image is brightest over another, by the sum of a
/// pixel's three bytes: the middle of the pixels that are, as a glare that
/// saturates has many.
/// \param[in] _image The image, 160 pixels wide, RGB.
/// \param[in] _base The image to take from it, the same size.
/// \param[out] _u Their mean column.
/// \param[out] _v Their mean row.
/// \return How much brighter they are, in bytes summed over the channels.
int BrightestOver(const std::string &_image, const std::string &_base,
                  double &_u, double &_v)
{
  int best = -1;
  int count = 0;
  double sumU = 0.0;
  double sumV = 0.0;
  for (std::size_t k = 0; k + 2 < _image.size() && k + 2 < _base.size();
       k += 3)
  {
    int sum = 0;
    for (int c = 0; c < 3; ++c)
    {
      sum += static_cast<unsigned char>(_image[k + c]) -
          static_cast<unsigned char>(_base[k + c]);
    }
    if (sum > best)
    {
      best = sum;
      count = 0;
      sumU = 0.0;
      sumV = 0.0;
    }
    if (sum == best)
    {
      ++count;
      sumU += static_cast<double>((k / 3) % 160);
      sumV += static_cast<double>((k / 3) / 160);
    }
  }
  if (count > 0)
  {
    _u = sumU / count;
    _v = sumV / count;
  }
  return best;
}
}  // namespace

//////////////////////////////////////////////////
// Without rendering: a camera looking at a sun 0.2 rad up has it in the
// middle of its image's width and above the middle of its height; one
// looking away has it behind; the angles are the sun's. The sun is the
// world's second directional light: the first is off, and is passed over.
TEST(CameraGlare, SaysWhereTheSunIs)
{
  State into(Topic("glare_headless", "into", "state"));
  State away(Topic("glare_headless", "away", "state"));
  ServerConfig config;
  config.SetSdfFile(common::joinPaths(TEST_WORLD_DIR, "glare_headless.sdf"));
  Server server(config);
  ASSERT_TRUE(StepUntil(server, [&]() { return into.Seen() > 1 &&
      away.Seen() > 1; }, 20));
  ASSERT_EQ(into.Value("sun_brightness"), 1.0)
      << "no sun: the first directional light, which is off, was taken";
  const double tanV = std::tan(0.6) / (4.0 / 3.0);
  EXPECT_NEAR(into.Value("sun_u"), 0.5, 1e-6);
  EXPECT_NEAR(into.Value("sun_v"), 0.5 - 0.2 / (2.0 * tanV), 1e-6);
  EXPECT_NEAR(into.Value("sun_angle"), std::atan(0.2), 1e-6);
  EXPECT_EQ(into.Value("sun_in_frame"), 1.0);
  EXPECT_EQ(into.Value("sun_brightness"), 1.0);
  EXPECT_EQ(into.Value("attached"), 0.0) << "nothing renders here";
  EXPECT_NEAR(away.Value("sun_angle"), M_PI - std::atan(0.2), 1e-6);
  EXPECT_EQ(away.Value("sun_in_frame"), 0.0);
  // The defaults
  EXPECT_DOUBLE_EQ(into.Value("veil"), 0.35);
  EXPECT_DOUBLE_EQ(into.Value("bloom"), 0.5);
  EXPECT_DOUBLE_EQ(into.Value("flare"), 0.4);
  EXPECT_DOUBLE_EQ(into.Value("threshold"), 0.8);
}

//////////////////////////////////////////////////
// Without rendering: a light that points up is a sun under the horizon,
// and gives no glare, even to a camera that looks down at where it would
// be.
TEST(CameraGlare, ASunUnderTheHorizonIsNoSun)
{
  State under(Topic("glare_headless", "under", "state"));
  ServerConfig config;
  config.SetSdfFile(common::joinPaths(TEST_WORLD_DIR, "glare_headless.sdf"));
  Server server(config);
  ASSERT_TRUE(StepUntil(server, [&]() { return under.Seen() > 1; }, 20));
  EXPECT_EQ(under.Value("sun_brightness"), 0.0);
  EXPECT_EQ(under.Value("sun_angle"), -1.0);
  EXPECT_EQ(under.Value("sun_in_frame"), 0.0);
}

//////////////////////////////////////////////////
// The set topic changes the parameters, held to their ranges; a key it
// does not know, or a value that is not a number, changes nothing else.
TEST(CameraGlare, TheSetTopic)
{
  State into(Topic("glare_headless", "into", "state"));
  ServerConfig config;
  config.SetSdfFile(common::joinPaths(TEST_WORLD_DIR, "glare_headless.sdf"));
  Server server(config);
  ASSERT_TRUE(StepUntil(server, [&]() { return into.Seen() > 0; }, 20));
  ASSERT_TRUE(Set(Topic("glare_headless", "into", "set"),
                  {{"veil", 5.0}, {"flare", 0.1}, {"zoom", 3.0}}));
  ASSERT_TRUE(StepUntil(server,
      [&]() { return into.Value("flare") == 0.1; }, 30));
  EXPECT_DOUBLE_EQ(into.Value("veil"), 1.0);
  EXPECT_DOUBLE_EQ(into.Value("bloom"), 0.5);

  msgs::Param bad;
  auto &text = (*bad.mutable_params())["bloom"];
  text.set_type(msgs::Any::STRING);
  text.set_string_value("lots");
  auto &good = (*bad.mutable_params())["threshold"];
  good.set_type(msgs::Any::DOUBLE);
  good.set_double_value(0.6);
  transport::Node node;
  auto pub = node.Advertise<msgs::Param>(
      Topic("glare_headless", "into", "set"));
  for (int i = 0; i < 100 && !pub.HasConnections(); ++i)
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  pub.Publish(bad);
  ASSERT_TRUE(StepUntil(server,
      [&]() { return into.Value("threshold") == 0.6; }, 30));
  EXPECT_DOUBLE_EQ(into.Value("bloom"), 0.5);

  ASSERT_TRUE(Set(Topic("glare_headless", "into", "set"), {{"enabled", 0.0}}));
  ASSERT_TRUE(StepUntil(server,
      [&]() { return into.Value("enabled") == 0.0; }, 30));
}

//////////////////////////////////////////////////
// The plugin on a sensor that is not a camera does nothing: no topic. A
// camera spawned while the world runs gets its topics under the world's
// name, and its sun.
TEST(CameraGlare, NotACameraAndACameraSpawnedLater)
{
  State spawned(Topic("glare_headless", "late", "state"));
  ServerConfig config;
  config.SetSdfFile(common::joinPaths(TEST_WORLD_DIR, "glare_headless.sdf"));
  Server server(config);
  server.Run(true, 100, false);
  msgs::EntityFactory factory;
  factory.set_sdf(R"(<?xml version="1.0"?>
<sdf version="1.9">
  <model name="late">
    <static>true</static>
    <pose>0 20 1 0 0 0</pose>
    <link name="link">
      <sensor name="camera" type="camera">
        <camera>
          <horizontal_fov>1.2</horizontal_fov>
          <image><width>160</width><height>120</height></image>
        </camera>
        <plugin filename="gz-maritime-camera-effects-system"
                name="gz::sim::maritime::CameraGlare"/>
      </sensor>
    </link>
  </model>
</sdf>)");
  transport::Node node;
  std::function<void(const msgs::Boolean &, const bool)> done =
      [](const msgs::Boolean &, const bool) {};
  ASSERT_TRUE((node.Request<msgs::EntityFactory, msgs::Boolean>(
      "/world/glare_headless/create", factory, done)));
  ASSERT_TRUE(StepUntil(server, [&]() { return spawned.Seen() > 1; }, 40))
      << "no state under the world's name for a camera spawned later";
  EXPECT_NEAR(spawned.Value("sun_u"), 0.5, 1e-6);
  EXPECT_EQ(spawned.Value("sun_in_frame"), 1.0);

  std::vector<std::string> topics;
  node.TopicList(topics);
  for (const std::string &topic : topics)
  {
    EXPECT_EQ(topic.find("/model/wrong/"), std::string::npos)
        << topic << ": a topic of the plugin on an IMU";
    EXPECT_NE(topic.rfind("/model/late/", 0), 0u)
        << topic << ": a topic without the world's name";
  }
}

//////////////////////////////////////////////////
// Rendered: the camera, turned 0.25 rad to its left of the sun, has the sun
// right of the middle of its image and above it; its glare is where the
// system says the sun is, and it is brighter all over than the same view
// without the plugin; disabled, or with veil, bloom and flare all at 0, it
// is that view, and the pass is off.
TEST(CameraGlare, TheSunShowsWhereItIs)
{
  Images images("/glare/into");
  Images plainImages("/glare/plain");
  State state(Topic("glare", "into", "state"));
  auto server = Start("glare.sdf");
  const auto first = Frame(*server, images, 3);
  REQUIRE_RENDERING(first);
  ASSERT_TRUE(StepUntil(*server,
      [&]() { return state.Value("attached") == 1.0; }, 20))
      << "the render pass never went on the camera";
  const auto glared = Frame(*server, images, 3);
  const auto plain = Frame(*server, plainImages, 2);
  ASSERT_TRUE(glared);
  ASSERT_TRUE(plain);
  EXPECT_EQ(state.Value("drawing"), 1.0);

  double u = -1.0;
  double v = -1.0;
  const int over = BrightestOver(*glared, *plain, u, v);
  // A pixel's middle is half a pixel past its index
  const double sunU = state.Value("sun_u") * 160.0 - 0.5;
  const double sunV = state.Value("sun_v") * 120.0 - 0.5;
  std::cout << "glare brightest at (" << u << ", " << v << "), by " << over
            << "; the sun at (" << sunU << ", " << sunV << ")\n";
  EXPECT_GT(over, 200) << "no glare at all";
  // Off the middle both ways, so a glare mirrored left to right or top to
  // bottom is not where the sun is
  const double tanH = std::tan(0.6);
  EXPECT_NEAR(state.Value("sun_u"), 0.5 + std::tan(0.25) / (2.0 * tanH), 1e-6);
  EXPECT_NEAR(state.Value("sun_v"),
      0.5 - 0.2 / std::cos(0.25) / (2.0 * tanH / (4.0 / 3.0)), 1e-6);
  EXPECT_NEAR(u, sunU, 2.0);
  EXPECT_NEAR(v, sunV, 2.0);
  // Veiling glare: brighter far from the sun too, at the bottom corner
  const std::size_t corner = (115u * 160u + 5u) * 3u;
  EXPECT_GT(static_cast<unsigned char>((*glared)[corner + 1]),
            static_cast<unsigned char>((*plain)[corner + 1]) + 3)
      << "no veil far from the sun";

  ASSERT_TRUE(Set(Topic("glare", "into", "set"), {{"enabled", 0.0}}));
  ASSERT_TRUE(StepUntil(*server,
      [&]() { return state.Value("drawing") == 0.0; }, 30));
  const auto off = Frame(*server, images, 3);
  ASSERT_TRUE(off);
  EXPECT_LT(Changed(*plain, *off), 10) << "a disabled pass changed the image";

  ASSERT_TRUE(Set(Topic("glare", "into", "set"), {{"enabled", 1.0},
      {"veil", 0.0}, {"bloom", 0.0}, {"flare", 0.0}}));
  ASSERT_TRUE(StepUntil(*server, [&]() { return
      state.Value("enabled") == 1.0 && state.Value("bloom") == 0.0; }, 30));
  const auto none = Frame(*server, images, 3);
  ASSERT_TRUE(none);
  EXPECT_EQ(state.Value("drawing"), 0.0) << "the pass on with nothing to draw";
  EXPECT_LT(Changed(*plain, *none), 10);
}

//////////////////////////////////////////////////
// Rendered: a camera with the sun behind it draws only its bloom, which a
// dark scene has none of, so its image does not change when the pass goes
// off; with no bloom either, the pass is off by itself.
TEST(CameraGlare, TheSunBehindLeavesOnlyBloom)
{
  Images images("/glare/away");
  State away(Topic("glare", "away", "state"));
  State noBloom(Topic("glare", "no_bloom", "state"));
  auto server = Start("glare.sdf");
  const auto first = Frame(*server, images, 3);
  REQUIRE_RENDERING(first);
  ASSERT_TRUE(StepUntil(*server, [&]() { return
      away.Value("attached") == 1.0 && noBloom.Value("attached") == 1.0; },
      20));
  const auto on = Frame(*server, images, 3);
  ASSERT_TRUE(on);
  EXPECT_EQ(away.Value("drawing"), 1.0) << "bloom needs no sun";
  EXPECT_EQ(noBloom.Value("drawing"), 0.0) << "nothing to draw, and drawn";
  ASSERT_TRUE(Set(Topic("glare", "away", "set"), {{"enabled", 0.0}}));
  ASSERT_TRUE(StepUntil(*server,
      [&]() { return away.Value("drawing") == 0.0; }, 30));
  const auto off = Frame(*server, images, 3);
  ASSERT_TRUE(off);
  EXPECT_LT(Changed(*on, *off), 10) << "the sun behind the camera showed";
}

//////////////////////////////////////////////////
// Rendered: a camera with the sun behind it and, ahead, a panel brighter
// than the bloom's threshold. The bloom lights the dark next to the panel;
// the panel keeps its level, and what is far from it does not change. With
// no bloom the pass is off and the image is the one without it.
TEST(CameraGlare, BloomBleedsFromWhatIsBright)
{
  Images images("/glare/bright");
  State state(Topic("glare", "bright", "state"));
  auto server = Start("glare.sdf");
  const auto first = Frame(*server, images, 3);
  REQUIRE_RENDERING(first);
  ASSERT_TRUE(StepUntil(*server,
      [&]() { return state.Value("attached") == 1.0; }, 20));
  const auto on = Frame(*server, images, 3);
  ASSERT_TRUE(on);
  EXPECT_EQ(state.Value("drawing"), 1.0);
  ASSERT_TRUE(Set(Topic("glare", "bright", "set"), {{"enabled", 0.0}}));
  ASSERT_TRUE(StepUntil(*server,
      [&]() { return state.Value("drawing") == 0.0; }, 30));
  const auto off = Frame(*server, images, 3);
  ASSERT_TRUE(off);

  // The green of a pixel. The panel covers columns 61 to 99 and rows 41
  // to 79 of the 160 by 120 image; above row 60 the sky around it is black.
  const auto green = [](const std::string &_image, int _u, int _v)
  {
    return static_cast<int>(static_cast<unsigned char>(
        _image[(static_cast<std::size_t>(_v) * 160u + _u) * 3u + 1u]));
  };
  ASSERT_GT(green(*off, 80, 50), 204)
      << "the panel is not over the threshold: nothing to bloom";
  ASSERT_LT(green(*off, 58, 50), 30) << "the sky next to the panel is not dark";
  std::cout << "bloom: left of the panel " << green(*off, 58, 50) << " to "
            << green(*on, 58, 50) << ", above it " << green(*off, 80, 38)
            << " to " << green(*on, 80, 38) << ", on it "
            << green(*off, 80, 50) << " to " << green(*on, 80, 50) << "\n";
  EXPECT_GT(green(*on, 58, 50), green(*off, 58, 50) + 8)
      << "no bloom left of the panel";
  EXPECT_GT(green(*on, 102, 50), green(*off, 102, 50) + 8)
      << "no bloom right of the panel";
  EXPECT_GT(green(*on, 80, 38), green(*off, 80, 38) + 8)
      << "no bloom above the panel";
  EXPECT_NEAR(green(*on, 80, 50), green(*off, 80, 50), 4)
      << "the bloom changed the level of a wide bright area";
  EXPECT_NEAR(green(*on, 20, 20), green(*off, 20, 20), 2)
      << "the bloom reached far from anything bright";

  ASSERT_TRUE(Set(Topic("glare", "bright", "set"),
      {{"enabled", 1.0}, {"bloom", 0.0}}));
  ASSERT_TRUE(StepUntil(*server, [&]() { return
      state.Value("enabled") == 1.0 && state.Value("bloom") == 0.0; }, 30));
  const auto none = Frame(*server, images, 3);
  ASSERT_TRUE(none);
  EXPECT_EQ(state.Value("drawing"), 0.0) << "the pass on with nothing to draw";
  EXPECT_LT(Changed(*off, *none), 10);
}

//////////////////////////////////////////////////
// Rendered: a fragment shader that does not compile turns the pass off,
// not the camera, whose images go on coming as they are without the
// plugin. Ogre compiles a shader only when it first draws with it, and
// throws from the middle of the frame, so the pass tries it first.
TEST(CameraGlare, ABrokenShaderLeavesTheImage)
{
  ::setenv("GZ_CAMERA_EFFECTS_SHADER_PATH", TEST_BROKEN_SHADER_DIR, 1);
  struct Restore
  {
    ~Restore()
    {
      ::setenv("GZ_CAMERA_EFFECTS_SHADER_PATH", TEST_SHADER_DIR, 1);
    }
  } restore;

  Images images("/glare/into");
  Images plainImages("/glare/plain");
  State state(Topic("glare", "into", "state"));
  auto server = Start("glare.sdf");
  const auto first = Frame(*server, images, 3);
  REQUIRE_RENDERING(first);
  ASSERT_TRUE(StepUntil(*server,
      [&]() { return state.Value("attached") == 1.0; }, 20))
      << "the render pass never went on the camera";
  const std::uint64_t before = images.Count();
  const auto glared = Frame(*server, images, 5);
  ASSERT_TRUE(glared) << "the camera stopped with a broken shader";
  const auto plain = Frame(*server, plainImages, 2);
  ASSERT_TRUE(plain);
  EXPECT_GE(images.Count(), before + 5);
  EXPECT_LT(Changed(*plain, *glared), 10)
      << "a pass with a broken shader changed the image";
}

//////////////////////////////////////////////////
// Rendered: the glare goes on the cameras gz_sensors_rosidl_buffer renders
// the sensor with, found by their names, rosidl_buffer#<n>_<sensor>
// (test/worlds/twins.sdf, whose test system makes such cameras as the
// plugin does): one made with the sensor's, one made after the pass went
// on Gazebo's camera. Each sees what Gazebo's camera sees, glare included;
// a camera with another name has no glare. One that goes has its pass let
// go, and the rest render on.
TEST(CameraGlare, OnThePluginsCameras)
{
  Images images("/twins/into");
  Images plainImages("/twins/plain");
  Images early("/twins/early/plugin");
  Images earlyOther("/twins/early/other");
  Images late("/twins/late/plugin");
  Images removedOther("/twins/removed/other");
  State state(Topic("twins", "into", "state"));
  auto server = Start("twins.sdf");
  const auto first = Frame(*server, images, 3);
  REQUIRE_RENDERING(first);
  ASSERT_TRUE(StepUntil(*server,
      [&]() { return state.Value("attached") == 1.0; }, 20))
      << "the render pass never went on Gazebo's camera";

  // The removed one went, and the late one came: two left
  ASSERT_TRUE(StepUntil(*server, [&]()
      { return late.Count() > 0 && state.Value("plugin_cameras") == 2.0; },
      60)) << "plugin_cameras " << state.Value("plugin_cameras");

  const auto glared = Frame(*server, images, 3);
  const auto plain = Frame(*server, plainImages, 2);
  const auto earlyImage = Frame(*server, early, 2);
  const auto otherImage = Frame(*server, earlyOther, 2);
  const auto lateImage = Frame(*server, late, 2);
  ASSERT_TRUE(glared && plain && earlyImage && otherImage && lateImage);
  ASSERT_GT(Changed(*glared, *plain), 100) << "no glare to look for";

  // Bytes that differ at all
  const auto differ = [](const std::string &_a, const std::string &_b)
  {
    if (_a.size() != _b.size())
      return static_cast<int>(std::max(_a.size(), _b.size()));
    int n{0};
    for (std::size_t i = 0; i < _a.size(); ++i)
      n += _a[i] != _b[i] ? 1 : 0;
    return n;
  };
  std::cout << "bytes that differ from Gazebo's image: early "
            << differ(*glared, *earlyImage) << ", late "
            << differ(*glared, *lateImage) << "\n";
  EXPECT_EQ(Changed(*glared, *earlyImage), 0)
      << "the plugin's camera made with the sensor's has no glare";
  EXPECT_EQ(Changed(*glared, *lateImage), 0)
      << "the plugin's camera made later has no glare";
  EXPECT_EQ(Changed(*plain, *otherImage), 0)
      << "a camera with another name has the glare";

  // With the plugin's camera gone, the other of its pair renders on
  const std::uint64_t before = removedOther.Count();
  ASSERT_TRUE(Frame(*server, removedOther, 3));
  EXPECT_GE(removedOther.Count(), before + 3);
}

//////////////////////////////////////////////////
// Rendered: a pass with a map (test/MapPass.cc, test/worlds/twins_map.sdf)
// on the plugin's cameras. Its map is drawn once, on the first frame, so
// the cameras get it only from what the client kept: the one made with the
// sensor's and the one made long after both show the map as Gazebo's
// camera does.
TEST(CameraPassMap, OnThePluginsCameras)
{
  Images images("/twins_map/mapped");
  Images plainImages("/twins_map/plain");
  Images early("/twins_map/early/plugin");
  Images late("/twins_map/late/plugin");
  State state(
      "/world/twins_map/model/mapped/link/link/sensor/camera/map/state");
  auto server = Start("twins_map.sdf");
  const auto first = Frame(*server, images, 3);
  REQUIRE_RENDERING(first);
  ASSERT_TRUE(StepUntil(*server, [&]()
      {
        return state.Value("attached") == 1.0 && late.Count() > 0 &&
            state.Value("plugin_cameras") == 2.0;
      }, 60)) << "attached " << state.Value("attached")
              << ", plugin_cameras " << state.Value("plugin_cameras");

  const auto mapped = Frame(*server, images, 3);
  const auto plain = Frame(*server, plainImages, 2);
  const auto earlyImage = Frame(*server, early, 2);
  const auto lateImage = Frame(*server, late, 2);
  ASSERT_TRUE(mapped && plain && earlyImage && lateImage);
  ASSERT_GT(Changed(*mapped, *plain), 100) << "the map does not show";

  EXPECT_EQ(Changed(*mapped, *earlyImage), 0)
      << "the plugin's camera made with the sensor's has no map";
  EXPECT_EQ(Changed(*mapped, *lateImage), 0)
      << "the plugin's camera made later has no map";
}

//////////////////////////////////////////////////
int main(int _argc, char **_argv)
{
  ::testing::InitGoogleTest(&_argc, _argv);
  const std::string partition =
      "gz_camera_effects_test_" + std::to_string(::getpid());
  ::setenv("GZ_PARTITION", partition.c_str(), 1);
  return RUN_ALL_TESTS();
}
