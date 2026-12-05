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
#ifndef GZ_WAVES_RENDERING_TEST_DRAWNSEA_HH_
#define GZ_WAVES_RENDERING_TEST_DRAWNSEA_HH_

#include <gz/msgs/image.pb.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include <gz/math/Vector3.hh>
#include <gz/sim/Server.hh>
#include <gz/transport/Node.hh>

#include "gz/sim/waves/Eval.hh"
#include "gz/sim/waves/WaveSimulation.hh"
#include "gz/sim/waves/Wavefield.hh"

// A wave field of the tests' own, a camera's frames kept, and the surface a
// depth camera saw against the field: shared by the tests of the water
// visual, so the renderer is tested without any wave engine.
namespace gz::sim::waves_rendering_test
{
/// \brief The token the tests' wave field is registered under.
constexpr char kEngine[] = "drawn_surface_test";

/// \brief The token of the foamy test field.
constexpr char kFoamyEngine[] = "drawn_foam_test";

/// \brief The tile of the tests' wave field [m] and its cells per axis. The
/// grid is coarse on purpose, 4 m cells, so a surface drawn a fraction of a
/// cell off its field stands out.
constexpr double kTile = 128.0;
constexpr std::size_t kCells = 32;

//////////////////////////////////////////////////
/// \brief A wave field for the tests, so the renderer is tested without any
/// wave engine: two trains of sine waves that travel, with the sideways
/// displacement of a choppy sea, sampled on a grid. Like the FFT engine, its
/// elevation is the bilinear sample of that grid. The trains are fast, so a
/// sea drawn one step of the simulation late is 7 mm off.
class GridWaveField : public waves::IWaveField
{
  // Documentation inherited
  public: double Elevation(double _x, double _y, double) const override
  {
    const double cell = this->field.tile / static_cast<double>(this->field.n);
    const double fi = _x / cell;
    const double fj = _y / cell;
    const double fx = fi - std::floor(fi);
    const double fy = fj - std::floor(fj);
    const int n = static_cast<int>(this->field.n);
    const int i0 = ((static_cast<int>(std::floor(fi)) % n) + n) % n;
    const int j0 = ((static_cast<int>(std::floor(fj)) % n) + n) % n;
    const int i1 = (i0 + 1) % n;
    const int j1 = (j0 + 1) % n;
    auto at = [&](int _i, int _j) { return this->dz[_i + _j * n]; };
    return at(i0, j0) * (1 - fx) * (1 - fy) + at(i1, j0) * fx * (1 - fy) +
           at(i0, j1) * (1 - fx) * fy + at(i1, j1) * fx * fy;
  }

  // Documentation inherited
  public: math::Vector3d ParticleVelocity(
      double, double, double) const override
  {
    return math::Vector3d::Zero;
  }

  // Documentation inherited
  public: math::Vector3d Normal(double, double, double) const override
  {
    return math::Vector3d::UnitZ;
  }

  // Documentation inherited
  public: double Jacobian(double, double, double) const override
  {
    return 1.0;
  }

  // Documentation inherited
  public: void SetParameters(const waves::WaveParameters &_params) override
  {
    const std::size_t n = _params.gridSize;
    this->dz.assign(n * n, 0.0);
    this->dx.assign(n * n, 0.0);
    this->dy.assign(n * n, 0.0);
    this->field.n = n;
    this->field.tile = _params.tileSize;
    this->field.dz = this->dz.data();
    this->field.dx = this->dx.data();
    this->field.dy = this->dy.data();
    this->Update(0.0);
  }

  // Documentation inherited
  public: void Update(double _simTime) override
  {
    // Whole numbers of waves over the tile, so the field is periodic. Each
    // train displaces the surface towards its crests, a quarter wave from
    // the height.
    struct Train
    {
      public: double amplitude;
      public: int wavesAlongX;
      public: int wavesAlongY;
      public: double omega;
    };
    static const Train kTrains[] = {{0.35, 2, 0, 2.2}, {0.20, 1, 3, 3.4}};
    const std::size_t n = this->field.n;
    const double step = 2.0 * M_PI / static_cast<double>(n);
    for (std::size_t j = 0; j < n; ++j)
    {
      for (std::size_t i = 0; i < n; ++i)
      {
        double height = 0.0;
        double alongX = 0.0;
        double alongY = 0.0;
        for (const Train &train : kTrains)
        {
          const double phase =
              step * (train.wavesAlongX * static_cast<double>(i) +
                      train.wavesAlongY * static_cast<double>(j)) -
              train.omega * _simTime;
          const double waves =
              std::hypot(train.wavesAlongX, train.wavesAlongY);
          height += train.amplitude * std::sin(phase);
          alongX -= train.amplitude * std::cos(phase) *
              train.wavesAlongX / waves;
          alongY -= train.amplitude * std::cos(phase) *
              train.wavesAlongY / waves;
        }
        this->dz[i + j * n] = height;
        this->dx[i + j * n] = alongX;
        this->dy[i + j * n] = alongY;
      }
    }
  }

  // Documentation inherited
  public: std::string_view Kind() const override { return kEngine; }

  // Documentation inherited
  public: const waves::WaveField2D *Field() const override
  {
    return &this->field;
  }

  /// \brief Height, and displacement along x and along y [m], column-major.
  private: std::vector<double> dz;
  private: std::vector<double> dx;
  private: std::vector<double> dy;

  /// \brief The grids as the renderer takes them.
  private: waves::WaveField2D field;
};

/// \brief The folding metric the foamy field hands out everywhere: 1 is
/// flat water, 0 folded through. Set by a test before each run.
inline std::atomic<double> gFoam{1.0};

/// \brief The tests' field, with foam: Foam() is a grid of gFoam.
class FoamyField : public GridWaveField
{
  // Documentation inherited
  public: void SetParameters(const waves::WaveParameters &_params) override
  {
    GridWaveField::SetParameters(_params);
    this->foam.assign(_params.gridSize * _params.gridSize, gFoam.load());
  }

  // Documentation inherited
  public: std::string_view Kind() const override { return kFoamyEngine; }

  // Documentation inherited
  public: const double *Foam() const override { return this->foam.data(); }

  /// \brief The folding metric, column-major.
  private: std::vector<double> foam;
};

//////////////////////////////////////////////////
/// \brief Register the tests' two wave fields. Registering again replaces
/// the factories with the same ones.
inline void RegisterEngines()
{
  waves::RegisterWaveEngineFactory(kEngine,
      [] { return std::make_shared<GridWaveField>(); });
  waves::RegisterWaveEngineFactory(kFoamyEngine,
      [] { return std::make_shared<FoamyField>(); });
}

//////////////////////////////////////////////////
/// \brief The recipe of a field of the tests, as a wave system would put it
/// on the world.
/// \param[in] _engine The field's token.
/// \param[in] _tile The tile [m].
/// \param[in] _cells The cells per axis.
/// \return The recipe, of generation 1 and with no engine built.
inline waves::WavefieldData Recipe(const std::string &_engine = kEngine,
    double _tile = kTile, std::size_t _cells = kCells)
{
  waves::WavefieldData field;
  field.algorithm = _engine;
  field.params.tileSize = _tile;
  field.params.gridSize = _cells;
  field.generation = 1;
  return field;
}

//////////////////////////////////////////////////
/// \brief Simulation time of an image [s].
/// \param[in] _msg The image.
/// \return Its stamp.
inline double Stamp(const msgs::Image &_msg)
{
  return static_cast<double>(_msg.header().stamp().sec()) +
      1e-9 * static_cast<double>(_msg.header().stamp().nsec());
}

//////////////////////////////////////////////////
/// \brief The frames of a camera, kept from a time on.
class Images
{
  /// \brief Subscribe to a camera.
  /// \param[in] _topic The image topic.
  /// \param[in] _from Frames stamped before this time [s] are dropped.
  /// \param[in] _count How many frames are kept: the first ones.
  public: Images(const std::string &_topic, double _from, std::size_t _count)
    : topic(_topic)
  {
    this->state->from = _from;
    this->state->count = _count;
    std::function<void(const msgs::Image &)> onImage =
      [state = this->state](const msgs::Image &_msg)
      {
        std::lock_guard<std::mutex> lock(state->mutex);
        if (state->frames.size() < state->count &&
            Stamp(_msg) >= state->from)
        {
          state->frames.push_back(_msg);
        }
      };
    this->subscribed = this->node.Subscribe(this->topic, onImage);
  }

  /// \brief Destructor.
  public: ~Images() { this->node.Unsubscribe(this->topic); }

  /// \brief Whether the subscription to the camera was made.
  /// \return True if it was.
  public: bool Subscribed() const { return this->subscribed; }

  /// \brief Drop the frames kept and keep the first ones from a later time.
  /// \param[in] _from Frames stamped before this time [s] are dropped.
  public: void Restart(double _from)
  {
    std::lock_guard<std::mutex> lock(this->state->mutex);
    this->state->frames.clear();
    this->state->from = _from;
  }

  /// \brief Step a world until the frames came. A second of simulation at a
  /// time, each run blocking: a server stopped while it runs on a thread of
  /// its own hung about once in thirty runs, with a PostUpdate of gz-sim's
  /// sensors system waiting on its render thread.
  /// \param[in] _server The world, of 10 ms steps.
  /// \param[in] _seconds The most simulation time to step [s].
  /// \return The frames kept: fewer than asked for if they did not come,
  /// none on a machine that cannot render. Once a world gave none, later
  /// waits of the process give up at once.
  public: std::vector<msgs::Image> Wait(Server &_server, int _seconds = 30)
  {
    static std::atomic<bool> nothingRenders{false};
    if (!this->subscribed || nothingRenders)
      return {};
    const auto came = [this]
    {
      std::lock_guard<std::mutex> lock(this->state->mutex);
      return this->state->frames.size() >= this->state->count;
    };
    for (int second = 0; second < _seconds && !came(); ++second)
    {
      if (!_server.Run(true, 100, false))
        return {};
    }
    // The frame of the last step may still be on its way.
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!came() && std::chrono::steady_clock::now() < deadline)
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    std::lock_guard<std::mutex> lock(this->state->mutex);
    if (this->state->frames.empty())
      nothingRenders = true;
    return this->state->frames;
  }

  /// \brief What the callback shares with this object: gz-transport may
  /// still deliver a message after an unsubscribe.
  private: struct State
  {
    /// \brief Guards the rest.
    public: std::mutex mutex;

    /// \brief The frames kept.
    public: std::vector<msgs::Image> frames;

    /// \brief Frames stamped before this time [s] are dropped.
    public: double from{0.0};

    /// \brief How many frames are kept.
    public: std::size_t count{0};
  };

  /// \brief The state shared with the callback.
  private: std::shared_ptr<State> state{std::make_shared<State>()};

  /// \brief The image topic.
  private: std::string topic;

  /// \brief The node subscribed.
  private: transport::Node node;

  /// \brief Whether the subscription was made.
  private: bool subscribed{false};
};

/// \brief A depth camera that looks straight down, as the tests' worlds
/// place it: its image's right is world -y and its image's down is world -x.
struct View
{
  /// \brief World x and y of the camera [m].
  public: double x{0.0};
  public: double y{0.0};

  /// \brief Its height over the still water [m].
  public: double height{60.0};

  /// \brief Its horizontal field of view [rad].
  public: double fov{0.8};
};

/// \brief One depth frame.
struct Frame
{
  /// \brief Simulation time of the frame [s].
  public: double time{0.0};

  /// \brief Image width [px].
  public: int width{0};

  /// \brief Image height [px].
  public: int height{0};

  /// \brief Depth along the camera's axis per pixel, row by row [m].
  public: std::vector<float> depth;
};

//////////////////////////////////////////////////
/// \brief A depth image as a frame.
/// \param[in] _msg The image, of 32 bit floats.
/// \return The frame.
inline Frame DepthFrame(const msgs::Image &_msg)
{
  Frame f;
  f.time = Stamp(_msg);
  f.width = static_cast<int>(_msg.width());
  f.height = static_cast<int>(_msg.height());
  f.depth.resize(_msg.data().size() / sizeof(float));
  std::memcpy(f.depth.data(), _msg.data().data(),
              f.depth.size() * sizeof(float));
  return f;
}

//////////////////////////////////////////////////
/// \brief The points of the surface a depth frame saw.
/// \param[in] _frame The depth frame.
/// \param[in] _view The camera.
/// \param[in] _step One pixel in this many is taken, along each axis.
/// \return World x and y and the height over the still water [m] of each
/// pixel taken that saw something.
inline std::vector<math::Vector3d> Seen(const Frame &_frame,
    const View &_view = View(), int _step = 3)
{
  // A pixel's depth is along the camera's axis, which points down.
  const double focal = 0.5 * _frame.width / std::tan(0.5 * _view.fov);
  std::vector<math::Vector3d> points;
  for (int v = 0; v < _frame.height; v += _step)
  {
    for (int u = 0; u < _frame.width; u += _step)
    {
      const double depth = _frame.depth[v * _frame.width + u];
      if (!std::isfinite(depth))
        continue;
      points.emplace_back(
          _view.x - (v + 0.5 - 0.5 * _frame.height) / focal * depth,
          _view.y - (u + 0.5 - 0.5 * _frame.width) / focal * depth,
          _view.height - depth);
    }
  }
  return points;
}

/// \brief What the surface seen says against the wave field.
struct Comparison
{
  /// \brief RMS height of the surface the camera saw [m].
  public: double seaRms{0.0};

  /// \brief RMS of that surface minus the field's drawn surface [m].
  public: double differenceRms{0.0};

  /// \brief Points compared.
  public: int pixels{0};
};

//////////////////////////////////////////////////
/// \brief The surface a camera saw against the field's drawn surface.
/// \param[in] _seen The points seen, from Seen().
/// \param[in] _field The wave field, advanced to the frame's time.
/// \param[in] _time The frame's time [s].
/// \param[in] _shift Where the field is asked, off the point seen [m], in x
/// and in y: zero for the field itself.
/// \param[in] _where If given, only the points it accepts (world x and y
/// [m]) are compared.
/// \return The comparison.
inline Comparison Compare(const std::vector<math::Vector3d> &_seen,
    const waves::WavefieldData &_field, double _time, double _shift = 0.0,
    const std::function<bool(double, double)> &_where = {})
{
  Comparison out;
  double sea = 0.0;
  double difference = 0.0;
  for (const math::Vector3d &p : _seen)
  {
    if (_where && !_where(p.X(), p.Y()))
      continue;
    const double drawn = waves::SurfaceHeight(
        _field, p.X() - _shift, p.Y() - _shift, _time);
    sea += p.Z() * p.Z();
    difference += (p.Z() - drawn) * (p.Z() - drawn);
    ++out.pixels;
  }
  if (out.pixels > 0)
  {
    out.seaRms = std::sqrt(sea / out.pixels);
    out.differenceRms = std::sqrt(difference / out.pixels);
  }
  return out;
}

//////////////////////////////////////////////////
/// \brief Mean grey of the middle half of a colour frame.
/// \param[in] _msg The image, 8 bit RGB.
/// \return The mean, 0 to 255.
inline double MiddleGrey(const msgs::Image &_msg)
{
  const int width = static_cast<int>(_msg.width());
  const int height = static_cast<int>(_msg.height());
  const std::string &data = _msg.data();
  double sum = 0.0;
  int n = 0;
  for (int v = height / 4; v < 3 * height / 4; ++v)
  {
    for (int u = width / 4; u < 3 * width / 4; ++u, ++n)
    {
      for (int c = 0; c < 3; ++c)
      {
        sum += static_cast<std::uint8_t>(data[3 * (v * width + u) + c]) /
            3.0;
      }
    }
  }
  return n > 0 ? sum / n : 0.0;
}
}  // namespace gz::sim::waves_rendering_test

#endif  // GZ_WAVES_RENDERING_TEST_DRAWNSEA_HH_
