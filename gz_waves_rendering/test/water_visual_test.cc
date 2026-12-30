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

// What the water visual's SDF parameters change in the sea it draws, what
// it does when the world's waves change while it runs, and what it reports
// when it cannot draw. Each test runs a world of its own, written here, so
// the parameter under test stands next to what it must do. The worlds have
// no wave system: the tests put their own wave field on the world.
#include <gtest/gtest.h>

#include <gz/msgs/image.pb.h>
#include <gz/msgs/serialized_map.pb.h>

#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <iterator>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

#include <gz/math/Vector3.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>

#include "gz/sim/components/Wavefield.hh"
#include "gz/sim/waves/Eval.hh"
#include "gz/sim/waves/WaveSimulation.hh"
#include "gz/sim/waves/Wavefield.hh"

#include "DrawnSea.hh"
#include "ServerLog.hh"

namespace gsw = gz::sim::waves;
using gz::sim::waves_rendering_test::Compare;
using gz::sim::waves_rendering_test::Comparison;
using gz::sim::waves_rendering_test::DepthFrame;
using gz::sim::waves_rendering_test::FoamyField;
using gz::sim::waves_rendering_test::Frame;
using gz::sim::waves_rendering_test::gFoam;
using gz::sim::waves_rendering_test::Images;
using gz::sim::waves_rendering_test::kEngine;
using gz::sim::waves_rendering_test::kFoamyEngine;
using gz::sim::waves_rendering_test::MiddleGrey;
using gz::sim::waves_rendering_test::Recipe;
using gz::sim::waves_rendering_test::RegisterEngines;
using gz::sim::waves_rendering_test::Seen;
using gz::sim::waves_rendering_test::ServerLog;
using gz::sim::waves_rendering_test::View;

namespace
{
/// \brief The image topics of the worlds' cameras.
constexpr char kDepthTopic[] = "/water_visual/depth";
constexpr char kColourTopic[] = "/water_visual/image";

/// \brief The side of the water model's mesh [m], which the tiles repeat.
constexpr double kMesh = 200.0;

/// \brief What the server logs, kept from main on.
std::shared_ptr<ServerLog> gLog;

/// \brief The token of a foamy field that says it is the Gerstner engine.
constexpr char kGerstnerKind[] = "drawn_gerstner_kind_test";

/// \brief The foamy field, as the analytic Gerstner engine names itself.
class GerstnerKindField : public FoamyField
{
  // Documentation inherited
  public: std::string_view Kind() const override { return "gerstner"; }
};

//////////////////////////////////////////////////
/// \brief The water visual's plugin, with the shaders and the textures of
/// the water_surface model.
/// \param[in] _parameters What goes in <shader><parameters>.
/// \param[in] _textures What goes in <textures>, after the bump and cube
/// maps.
/// \param[in] _rest What goes in the plugin after that.
/// \return The plugin's SDF.
std::string Plugin(const std::string &_parameters = "",
    const std::string &_textures = "", const std::string &_rest = "")
{
  const std::string model = "model://water_surface/";
  return R"(
        <plugin filename="gz-sim-water-visual-system"
                name="gz::sim::systems::WaterVisual">
          <shader>
            <fft_vertex>)" + model +
              R"(shaders/fft_water_vs_330.glsl</fft_vertex>
            <fragment>)" + model + R"(shaders/water_fs_330.glsl</fragment>
            <parameters>)" + _parameters + R"(</parameters>
          </shader>
          <textures>
            <bumpMap>)" + model + R"(textures/wave_normals.dds</bumpMap>
            <cubeMap>)" + model + R"(textures/skybox_lowres.dds</cubeMap>
            )" + _textures + R"(
          </textures>
          )" + _rest + R"(
        </plugin>)";
}

/// \brief The geometry of the water_surface model: its 200 m mesh.
const char kMeshGeometry[] = R"(
        <geometry>
          <mesh><uri>model://water_surface/meshes/water.dae</uri></mesh>
        </geometry>)";

//////////////////////////////////////////////////
/// \brief A depth camera that looks straight down.
/// \param[in] _view Where it is and how wide it sees.
/// \param[in] _far Its far clip [m].
/// \return The camera's model, which publishes on kDepthTopic.
std::string DepthCamera(const View &_view = View(), double _far = 200.0)
{
  std::ostringstream sdf;
  sdf << R"(
    <model name="depth_camera">
      <static>true</static>
      <pose>)" << _view.x << " " << _view.y << " " << _view.height
      << R"( 0 1.5707963267948966 0</pose>
      <link name="link">
        <sensor name="camera" type="depth_camera">
          <camera>
            <horizontal_fov>)" << _view.fov << R"(</horizontal_fov>
            <image>
              <width>256</width>
              <height>256</height>
              <format>R_FLOAT32</format>
            </image>
            <clip><near>1</near><far>)" << _far << R"(</far></clip>
          </camera>
          <always_on>true</always_on>
          <update_rate>2</update_rate>
          <topic>water_visual/depth</topic>
        </sensor>
      </link>
    </model>)";
  return sdf.str();
}

/// \brief A colour camera that looks straight down over the world's origin
/// from 60 m, and publishes on kColourTopic.
const char kColourCamera[] = R"(
    <model name="colour_camera">
      <static>true</static>
      <pose>0 0 60 0 1.5707963267948966 0</pose>
      <link name="link">
        <sensor name="camera" type="camera">
          <camera>
            <horizontal_fov>0.8</horizontal_fov>
            <image>
              <width>128</width>
              <height>128</height>
            </image>
            <clip><near>1</near><far>200</far></clip>
          </camera>
          <always_on>true</always_on>
          <update_rate>2</update_rate>
          <topic>water_visual/image</topic>
        </sensor>
      </link>
    </model>)";

//////////////////////////////////////////////////
/// \brief A world of 10 ms steps with one water model and one camera.
/// \param[in] _visual What goes in the water's visual: its geometry and
/// its plugins.
/// \param[in] _camera The camera's model.
/// \return The world's SDF. Its name is water_visual.
std::string World(const std::string &_visual, const std::string &_camera)
{
  return R"(<?xml version="1.0"?>
<sdf version="1.9">
  <world name="water_visual">
    <physics name="fast" type="dart">
      <max_step_size>0.01</max_step_size>
      <real_time_factor>0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system"
            name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-sensors-system"
            name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <light type="directional" name="sun">
      <direction>-0.5 0.3 -0.6</direction>
    </light>
    <model name="water">
      <static>true</static>
      <link name="link">
        <visual name="water">)" + _visual + R"(
        </visual>
      </link>
    </model>)" + _camera + R"(
  </world>
</sdf>)";
}

//////////////////////////////////////////////////
/// \brief A world that runs, with the recipe of a wave field on it as a
/// wave system would put it.
class Sea
{
  /// \brief Load a world.
  /// \param[in] _world The world's SDF.
  /// \param[in] _recipe The recipe put on the world before its first step;
  /// none for a world without waves.
  public: explicit Sea(const std::string &_world,
      const std::optional<gsw::WavefieldData> &_recipe = Recipe())
  {
    gz::sim::ServerConfig config;
    config.SetSdfString(_world);
    config.SetHeadlessRendering(true);
    this->fixture = std::make_unique<gz::sim::TestFixture>(config);
    this->fixture->OnConfigure(
      [this, _recipe](const gz::sim::Entity &_entity,
          const std::shared_ptr<const sdf::Element> &,
          gz::sim::EntityComponentManager &_ecm,
          gz::sim::EventManager &)
      {
        this->world = _entity;
        if (_recipe)
        {
          _ecm.CreateComponent(_entity,
              gz::sim::components::Wavefield(*_recipe));
        }
      }).OnPreUpdate(
      [this](const gz::sim::UpdateInfo &_info,
          gz::sim::EntityComponentManager &_ecm)
      {
        if (this->each)
          this->each(_info, _ecm);
        if (!this->next)
          return;
        _ecm.SetComponentData<gz::sim::components::Wavefield>(
            this->world, *this->next);
        this->next.reset();
      }).Finalize();
  }

  /// \brief Whether the world loaded.
  /// \return True if it did.
  public: bool Loaded() const { return this->world != gz::sim::kNullEntity; }

  /// \brief Change the world's waves, as set_parameters of a wave system
  /// does: the recipe is replaced at the next step. Call it between runs.
  /// \param[in] _recipe The new recipe, of a later generation.
  public: void SetRecipe(const gsw::WavefieldData &_recipe)
  {
    this->next = _recipe;
  }

  /// \brief The world's server.
  /// \return The server.
  public: gz::sim::Server &Server() { return *this->fixture->Server(); }

  /// \brief Called before every step, to move things.
  public: std::function<void(const gz::sim::UpdateInfo &,
                             gz::sim::EntityComponentManager &)> each;

  /// \brief The world, with the callbacks above.
  private: std::unique_ptr<gz::sim::TestFixture> fixture;

  /// \brief The world's entity, once loaded.
  private: gz::sim::Entity world{gz::sim::kNullEntity};

  /// \brief A recipe to put on the world at the next step.
  private: std::optional<gsw::WavefieldData> next;
};

//////////////////////////////////////////////////
/// \brief The recipe with its engine built, to ask it for the surface.
/// \param[in] _recipe The recipe.
/// \return The recipe and its engine.
gsw::WavefieldData Built(gsw::WavefieldData _recipe)
{
  _recipe.simulation =
      gsw::CreateWaveSimulation(_recipe.algorithm, _recipe.params);
  return _recipe;
}

//////////////////////////////////////////////////
/// \brief A grid of a wave field at a point: bilinear and periodic over the
/// tile, as the vertex shader samples the height texture.
/// \param[in] _field The field's grids.
/// \param[in] _grid One of them.
/// \param[in] _x World x [m].
/// \param[in] _y World y [m].
/// \return The grid's value there.
double Sample(const gsw::WaveField2D &_field, const double *_grid,
    double _x, double _y)
{
  const int n = static_cast<int>(_field.n);
  const double cell = _field.tile / static_cast<double>(n);
  const double fi = _x / cell;
  const double fj = _y / cell;
  const double fx = fi - std::floor(fi);
  const double fy = fj - std::floor(fj);
  const int i0 = ((static_cast<int>(std::floor(fi)) % n) + n) % n;
  const int j0 = ((static_cast<int>(std::floor(fj)) % n) + n) % n;
  const int i1 = (i0 + 1) % n;
  const int j1 = (j0 + 1) % n;
  auto at = [&](int _i, int _j) { return _grid[_i + _j * n]; };
  return at(i0, j0) * (1 - fx) * (1 - fy) + at(i1, j0) * fx * (1 - fy) +
         at(i0, j1) * (1 - fx) * fy + at(i1, j1) * fx * fy;
}

//////////////////////////////////////////////////
/// \brief Height of the surface drawn over a point when only a share of the
/// waves is drawn: the water of (x0, y0) is drawn at (x0, y0) plus the
/// share there of the field's sideways displacement, at the share there of
/// its height. As gz::sim::waves::SurfaceHeight, which is the case of a
/// share of one everywhere.
/// \param[in] _field The wave field, advanced to the time asked.
/// \param[in] _x World x [m].
/// \param[in] _y World y [m].
/// \param[in] _share The share of the waves drawn at a world x and y.
/// \return The height over the still water [m].
double ShareHeight(const gsw::WavefieldData &_field, double _x, double _y,
    const std::function<double(double, double)> &_share)
{
  const gsw::WaveField2D &grids = *_field.simulation->Field();
  double x0 = _x;
  double y0 = _y;
  for (int step = 0; step < 12; ++step)
  {
    const double share = _share(x0, y0);
    const double nextX = _x - share * Sample(grids, grids.dx, x0, y0);
    const double nextY = _y - share * Sample(grids, grids.dy, x0, y0);
    x0 = nextX;
    y0 = nextY;
  }
  return _share(x0, y0) * Sample(grids, grids.dz, x0, y0);
}

//////////////////////////////////////////////////
/// \brief RMS of the surface seen minus a surface expected.
/// \param[in] _seen The points seen, from Seen().
/// \param[in] _expected The height expected over a world x and y [m].
/// \return The RMS [m].
double DifferenceRms(const std::vector<gz::math::Vector3d> &_seen,
    const std::function<double(double, double)> &_expected)
{
  double sum = 0.0;
  for (const gz::math::Vector3d &p : _seen)
  {
    const double difference = p.Z() - _expected(p.X(), p.Y());
    sum += difference * difference;
  }
  return _seen.empty() ? 0.0 : std::sqrt(sum / _seen.size());
}

//////////////////////////////////////////////////
/// \brief The points seen that a test keeps.
/// \param[in] _seen The points seen, from Seen().
/// \param[in] _where Whether a world x and y is kept.
/// \return The points kept.
std::vector<gz::math::Vector3d> Where(
    const std::vector<gz::math::Vector3d> &_seen,
    const std::function<bool(double, double)> &_where)
{
  std::vector<gz::math::Vector3d> kept;
  std::copy_if(_seen.begin(), _seen.end(), std::back_inserter(kept),
      [&](const gz::math::Vector3d &_p) { return _where(_p.X(), _p.Y()); });
  return kept;
}

//////////////////////////////////////////////////
/// \brief RMS height of points seen.
/// \param[in] _seen The points.
/// \return The RMS of their heights over the still water [m].
double HeightRms(const std::vector<gz::math::Vector3d> &_seen)
{
  return DifferenceRms(_seen, [](double, double) { return 0.0; });
}

//////////////////////////////////////////////////
/// \brief Depth frames of a world, from the camera of DepthCamera().
/// \param[in] _sea The world.
/// \param[in] _count How many frames.
/// \param[in] _from The frames are the first ones from this time on [s].
/// \return The frames; none on a machine that cannot render.
std::vector<Frame> DepthFrames(Sea &_sea, std::size_t _count,
    double _from = 1.0)
{
  Images images(kDepthTopic, _from, _count);
  EXPECT_TRUE(images.Subscribed());
  std::vector<Frame> frames;
  for (const gz::msgs::Image &image : images.Wait(_sea.Server()))
    frames.push_back(DepthFrame(image));
  return frames;
}

/// \brief Why a test is skipped when no frame came.
constexpr char kNoImage[] = "no image: this machine cannot render";
}  // namespace

//////////////////////////////////////////////////
/// gz-sim's GUI loads a visual's plugin twice. The second copy on a visual
/// stands aside: one sea is drawn, the field's, with one set of tiles.
TEST(WaterVisual, ASecondCopyOnAVisualStandsAside)
{
  const std::size_t claimed = gLog->Count("already claimed");
  const std::size_t tiles = gLog->Count("spawning tile instances");
  Sea sea(World(kMeshGeometry + Plugin() + Plugin(), DepthCamera()));
  ASSERT_TRUE(sea.Loaded());
  const std::vector<Frame> frames = DepthFrames(sea, 2);
  if (frames.empty())
    GTEST_SKIP() << kNoImage;
  ASSERT_EQ(2u, frames.size());

  gsw::WavefieldData field = Built(Recipe());
  ASSERT_NE(nullptr, field.simulation);
  for (const Frame &frame : frames)
  {
    SCOPED_TRACE(frame.time);
    gsw::Advance(field, frame.time);
    const Comparison same = Compare(Seen(frame), field, frame.time);
    ASSERT_GT(same.pixels, 1000);
    EXPECT_GT(same.seaRms, 0.15);
    EXPECT_LT(same.differenceRms, 0.002);
  }
  EXPECT_EQ(claimed + 1, gLog->Count("already claimed"));
  EXPECT_EQ(tiles + 1, gLog->Count("spawning tile instances"));
}

//////////////////////////////////////////////////
/// A plugin without <shader> says so and leaves its visual alone: the mesh
/// is drawn as it is, flat.
TEST(WaterVisual, WithoutShaderReportsAndDrawsNoSea)
{
  const std::string error = "<shader> element is required";
  const std::size_t before = gLog->Count(error);
  Sea sea(World(std::string(kMeshGeometry) + R"(
        <plugin filename="gz-sim-water-visual-system"
                name="gz::sim::systems::WaterVisual"/>)", DepthCamera()));
  ASSERT_TRUE(sea.Loaded());
  const std::vector<Frame> frames = DepthFrames(sea, 1);
  if (frames.empty())
    GTEST_SKIP() << kNoImage;

  EXPECT_EQ(before + 1, gLog->Count(error));
  const std::vector<gz::math::Vector3d> seen = Seen(frames.front());
  ASSERT_GT(seen.size(), 1000u);
  EXPECT_LT(HeightRms(seen), 1e-3);
}

//////////////////////////////////////////////////
/// A world whose waves come from an engine this process does not have: the
/// visual says so and draws no sea, the mesh staying flat.
TEST(WaterVisual, UnknownEngineReportsAndDrawsNoSea)
{
  const std::string error = "no engine registered for 'no_such_engine'";
  const std::size_t before = gLog->Count(error);
  Sea sea(World(kMeshGeometry + Plugin(), DepthCamera()),
      Recipe("no_such_engine"));
  ASSERT_TRUE(sea.Loaded());
  const std::vector<Frame> frames = DepthFrames(sea, 1);
  if (frames.empty())
    GTEST_SKIP() << kNoImage;

  EXPECT_GT(gLog->Count(error), before);
  const std::vector<gz::math::Vector3d> seen = Seen(frames.front());
  ASSERT_GT(seen.size(), 1000u);
  EXPECT_LT(HeightRms(seen), 1e-3);
}

namespace
{
/// \brief A camera high over the world's origin that sees 569 m to each
/// side: its depth image is a map of where water is drawn, 4.4 m a pixel.
const View kOverview{0.0, 0.0, 500.0, 1.7};

/// \brief Where water is drawn in a world, from kOverview.
/// \param[in] _visual What goes in the water's visual.
/// \param[in] _recipe The recipe put on the world.
/// \param[out] _seen The points of water seen.
/// \return False if no frame came: this machine cannot render.
bool DrawnWater(const std::string &_visual, const gsw::WavefieldData &_recipe,
    std::vector<gz::math::Vector3d> &_seen)
{
  Sea sea(World(_visual, DepthCamera(kOverview, 1000.0)), _recipe);
  EXPECT_TRUE(sea.Loaded());
  const std::vector<Frame> frames = DepthFrames(sea, 1);
  if (frames.empty())
    return false;
  _seen = Seen(frames.front(), kOverview, 1);
  return true;
}

/// \brief How far from the origin water is seen, along x or y [m].
/// \param[in] _seen The points of water seen.
/// \return The largest |x| or |y| of them.
double Reach(const std::vector<gz::math::Vector3d> &_seen)
{
  double reach = 0.0;
  for (const gz::math::Vector3d &p : _seen)
    reach = std::max({reach, std::abs(p.X()), std::abs(p.Y())});
  return reach;
}

/// \brief How close a reach seen from kOverview is to the edge of the water
/// [m]: two pixels.
constexpr double kReachTolerance = 9.0;
}  // namespace

//////////////////////////////////////////////////
/// <tiles_radius> r draws the mesh at (2r+1)^2 places, a square of
/// (2r+1) * 200 m: 0 is the visual alone, and the default is 2.
TEST(WaterVisual, TilesRadiusSetsHowFarTheSeaIsDrawn)
{
  struct Case
  {
    public: std::string sdf;
    public: int radius;
  };
  for (const Case &c : {Case{"<tiles_radius>0</tiles_radius>", 0},
                        Case{"<tiles_radius>1</tiles_radius>", 1},
                        Case{"", 2}})
  {
    SCOPED_TRACE(c.sdf);
    std::vector<gz::math::Vector3d> seen;
    if (!DrawnWater(kMeshGeometry + Plugin("", "", c.sdf), Recipe(), seen))
      GTEST_SKIP() << kNoImage;
    const double side = (2 * c.radius + 1) * kMesh;
    std::cout << "radius " << c.radius << ": water out to " << Reach(seen)
              << " m\n";
    EXPECT_NEAR(0.5 * side, Reach(seen), kReachTolerance);
    // All of the square is water: its share of the points seen.
    const double pixel = 2.0 * kOverview.height *
        std::tan(0.5 * kOverview.fov) / 256.0;
    EXPECT_NEAR(side * side / (pixel * pixel), seen.size(),
        0.05 * side * side / (pixel * pixel));
  }
}

//////////////////////////////////////////////////
/// The <tiles_radius> of the world's wave source wins over the visual's: a
/// world sizes its drawn sea without a water model of its own.
TEST(WaterVisual, TheWorldsTilesRadiusWins)
{
  gsw::WavefieldData recipe = Recipe();
  recipe.params.tilesRadius = 2;
  std::vector<gz::math::Vector3d> seen;
  if (!DrawnWater(
        kMeshGeometry + Plugin("", "", "<tiles_radius>1</tiles_radius>"),
        recipe, seen))
  {
    GTEST_SKIP() << kNoImage;
  }
  EXPECT_NEAR(2.5 * kMesh, Reach(seen), kReachTolerance);
}

//////////////////////////////////////////////////
/// <tile_mesh_size> is the distance between the tiles: set wider than the
/// mesh, it leaves a gap between them.
TEST(WaterVisual, TileMeshSizeSpacesTheTiles)
{
  std::vector<gz::math::Vector3d> seen;
  if (!DrawnWater(kMeshGeometry + Plugin("", "",
        "<tiles_radius>1</tiles_radius><tile_mesh_size>300</tile_mesh_size>"),
        Recipe(), seen))
  {
    GTEST_SKIP() << kNoImage;
  }
  // Meshes centred at -300, 0 and 300 m, each 200 m wide.
  EXPECT_NEAR(400.0, Reach(seen), kReachTolerance);
  const auto count = [&seen](double _from, double _to)
  {
    return std::count_if(seen.begin(), seen.end(),
        [&](const gz::math::Vector3d &_p)
        {
          return std::abs(_p.X()) > _from && std::abs(_p.X()) < _to;
        });
  };
  EXPECT_GT(count(0.0, 100.0 - kReachTolerance), 1000);
  EXPECT_EQ(0, count(100.0 + kReachTolerance, 200.0 - kReachTolerance));
  EXPECT_GT(count(200.0 + kReachTolerance, 400.0 - kReachTolerance), 1000);
}

//////////////////////////////////////////////////
/// A visual that is not a mesh has nothing to repeat: the plugin says so
/// and draws no tiles around it. The plane itself is drawn, its corners
/// moved by the waves; with tiles there would be water out to 500 m.
TEST(WaterVisual, AVisualWithoutMeshGetsNoTiles)
{
  const std::string error = "no mesh to repeat";
  const std::size_t before = gLog->Count(error);
  std::vector<gz::math::Vector3d> seen;
  if (!DrawnWater(R"(
        <geometry>
          <plane><normal>0 0 1</normal><size>200 200</size></plane>
        </geometry>)" + Plugin(), Recipe(), seen))
  {
    GTEST_SKIP() << kNoImage;
  }
  EXPECT_EQ(before + 1, gLog->Count(error));
  EXPECT_GT(seen.size(), 1000u);
  EXPECT_LT(Reach(seen), 1.5 * kMesh);
}

namespace
{
/// \brief A camera 60 m over the world's origin that sees 93 m to each side:
/// nearly all of one mesh.
const View kWide{0.0, 0.0, 60.0, 2.0};

/// \brief The share of the waves the edge fade leaves at a point of a
/// single mesh centred on the origin.
/// \param[in] _x World x [m].
/// \param[in] _y World y [m].
/// \param[in] _width The fade's width [m].
/// \return The share, 0 to 1.
double Fade(double _x, double _y, double _width)
{
  const double inside =
      0.5 * kMesh - std::max(std::abs(_x), std::abs(_y));
  return std::clamp(inside / _width, 0.0, 1.0);
}
}  // namespace

//////////////////////////////////////////////////
/// <fadeEdges> fades the waves out over the outermost <fadeWidth> of the
/// square of tiles, so the sea meets a flat surface beyond it: here one
/// mesh, its waves whole 50 m from the edge and gone at the edge. The
/// width's default is 200 m, which on one mesh leaves half the waves at its
/// centre. Without <fadeEdges> the waves reach the edge whole.
TEST(WaterVisual, FadeEdgesFadesTheWavesTowardsTheEdge)
{
  struct Case
  {
    public: std::string parameters;
    public: bool fades;
    public: std::function<double(double, double)> share;
  };
  const std::vector<Case> cases{
      {"<fadeEdges>true</fadeEdges><fadeWidth>50</fadeWidth>", true,
       [](double _x, double _y) { return Fade(_x, _y, 50.0); }},
      {"<fadeEdges>true</fadeEdges>", true,
       [](double _x, double _y) { return Fade(_x, _y, 200.0); }},
      {"<fadeEdges>false</fadeEdges><fadeWidth>50</fadeWidth>", false,
       [](double, double) { return 1.0; }}};
  const auto whole = [](double, double) { return 1.0; };
  gsw::WavefieldData field = Built(Recipe());
  ASSERT_NE(nullptr, field.simulation);
  for (const Case &c : cases)
  {
    SCOPED_TRACE(c.parameters);
    Sea sea(World(kMeshGeometry +
        Plugin(c.parameters, "", "<tiles_radius>0</tiles_radius>"),
        DepthCamera(kWide)));
    ASSERT_TRUE(sea.Loaded());
    const std::vector<Frame> frames = DepthFrames(sea, 2);
    if (frames.empty())
      GTEST_SKIP() << kNoImage;
    for (const Frame &frame : frames)
    {
      gsw::Advance(field, frame.time);
      const std::vector<gz::math::Vector3d> seen = Seen(frame, kWide);
      ASSERT_GT(seen.size(), 5000u);
      const double faded = DifferenceRms(seen, [&](double _x, double _y)
          { return ShareHeight(field, _x, _y, c.share); });
      const double unfaded = DifferenceRms(seen, [&](double _x, double _y)
          { return ShareHeight(field, _x, _y, whole); });
      // The last metres before the edge
      const double edge = HeightRms(Where(seen, [](double _x, double _y)
          { return std::max(std::abs(_x), std::abs(_y)) > 88.0; }));
      std::cout << "t = " << frame.time << " s, " << c.parameters
                << ": drawn minus the faded field rms " << faded
                << " m, minus the whole field " << unfaded
                << " m; rms height at the edge " << edge << " m\n";
      EXPECT_LT(faded, 0.003);
      if (c.fades)
      {
        EXPECT_GT(unfaded, 0.05);
        EXPECT_LT(edge, 0.08);
      }
      else
      {
        EXPECT_GT(edge, 0.15);
      }
    }
  }
}

//////////////////////////////////////////////////
/// <shelterMap> scales the waves by a greyscale image laid north up over
/// the rectangle of <shelterOrigin> and <shelterSize>: calm where it is
/// black, the whole sea where it is white and outside the rectangle. The
/// image here is black in its north west quarter only.
TEST(WaterVisual, ShelterMapCalmsTheWaterItCovers)
{
  // The rectangle: 40 m by 40 m about the origin. The camera sees 25 m to
  // each side.
  Sea sea(World(kMeshGeometry + Plugin(
      "<shelterOrigin>-20 -20</shelterOrigin><shelterSize>40 40</shelterSize>",
      std::string("<shelterMap>") + TEST_WORLD_DIR +
      "/shelter_north_west.png</shelterMap>"), DepthCamera()));
  ASSERT_TRUE(sea.Loaded());
  const std::vector<Frame> frames = DepthFrames(sea, 2);
  if (frames.empty())
    GTEST_SKIP() << kNoImage;

  // Away from where the share changes, by more than the waves move the
  // water sideways and the image's pixels blend.
  const double margin = 3.0;
  const auto calm = [margin](double _x, double _y)
  {
    return _x > -20.0 + margin && _x < -margin &&
           _y > margin && _y < 20.0 - margin;
  };
  const auto open = [margin](double _x, double _y)
  {
    const bool inside = std::abs(_x) < 20.0 - margin &&
                        std::abs(_y) < 20.0 - margin;
    return inside && (_x > margin || _y < -margin);
  };
  const auto outside = [margin](double _x, double _y)
  {
    return std::max(std::abs(_x), std::abs(_y)) > 20.0 + margin;
  };
  gsw::WavefieldData field = Built(Recipe());
  ASSERT_NE(nullptr, field.simulation);
  for (const Frame &frame : frames)
  {
    SCOPED_TRACE(frame.time);
    gsw::Advance(field, frame.time);
    const std::vector<gz::math::Vector3d> seen = Seen(frame);
    const std::vector<gz::math::Vector3d> sheltered = Where(seen, calm);
    const Comparison inOpen = Compare(seen, field, frame.time, 0.0, open);
    const Comparison beyond = Compare(seen, field, frame.time, 0.0, outside);
    std::cout << "t = " << frame.time << " s: rms height "
              << HeightRms(sheltered) << " m where sheltered ("
              << sheltered.size() << " points), " << inOpen.seaRms
              << " m where open (" << inOpen.pixels << "), "
              << beyond.seaRms << " m outside the map (" << beyond.pixels
              << "); drawn minus field rms " << inOpen.differenceRms
              << " m and " << beyond.differenceRms << " m\n";
    ASSERT_GT(sheltered.size(), 100u);
    ASSERT_GT(inOpen.pixels, 300);
    ASSERT_GT(beyond.pixels, 300);
    EXPECT_LT(HeightRms(sheltered), 0.002);
    EXPECT_GT(inOpen.seaRms, 0.15);
    EXPECT_LT(inOpen.differenceRms, 0.002);
    EXPECT_GT(beyond.seaRms, 0.15);
    EXPECT_LT(beyond.differenceRms, 0.002);
  }
}

//////////////////////////////////////////////////
/// A <shelterMap> that is not found is reported, and the sea is open
/// everywhere.
TEST(WaterVisual, MissingShelterMapReportsAndLeavesTheSeaOpen)
{
  const std::string error =
      "shelterMap [no_such_shelter.png] not found; the sea is open";
  const std::size_t before = gLog->Count(error);
  Sea sea(World(kMeshGeometry + Plugin(
      "<shelterOrigin>-20 -20</shelterOrigin><shelterSize>40 40</shelterSize>",
      "<shelterMap>no_such_shelter.png</shelterMap>"), DepthCamera()));
  ASSERT_TRUE(sea.Loaded());
  const std::vector<Frame> frames = DepthFrames(sea, 1);
  if (frames.empty())
    GTEST_SKIP() << kNoImage;

  EXPECT_EQ(before + 1, gLog->Count(error));
  gsw::WavefieldData field = Built(Recipe());
  ASSERT_NE(nullptr, field.simulation);
  gsw::Advance(field, frames.front().time);
  const Comparison same =
      Compare(Seen(frames.front()), field, frames.front().time);
  ASSERT_GT(same.pixels, 1000);
  EXPECT_GT(same.seaRms, 0.15);
  EXPECT_LT(same.differenceRms, 0.002);
}

//////////////////////////////////////////////////
/// The world's waves changed while it runs, as a wave system's
/// set_parameters does: the visual draws the new field, with a tile of
/// another size, and then with a grid of another size, which takes a new
/// height texture.
TEST(WaterVisual, DrawsTheNewFieldWhenTheWavesChange)
{
  // Cells of 4 m, 3 m and 6 m: the mesh has a vertex every metre.
  std::vector<gsw::WavefieldData> recipes{
      Recipe(), Recipe(kEngine, 96.0, 32), Recipe(kEngine, 96.0, 16)};
  for (std::size_t i = 0; i < recipes.size(); ++i)
    recipes[i].generation = i + 1;
  const std::size_t recreated = gLog->Count("recreating the heightmap");
  const std::size_t filtered =
      gLog->Count("'bumpMap' filtering set to anisotropic");

  Sea sea(World(kMeshGeometry + Plugin(), DepthCamera()), recipes[0]);
  ASSERT_TRUE(sea.Loaded());
  Images images(kDepthTopic, 1.0, 2);
  ASSERT_TRUE(images.Subscribed());
  for (std::size_t i = 0; i < recipes.size(); ++i)
  {
    SCOPED_TRACE(i);
    if (i > 0)
    {
      sea.SetRecipe(recipes[i]);
      // From the server's time, not the last frame's: Wait runs another
      // second when a frame is late, and draws the field before in it.
      // Steps of 10 ms.
      const double now = 0.01 * sea.Server().IterationCount().value();
      images.Restart(now + 0.25);
    }
    const std::vector<gz::msgs::Image> frames = images.Wait(sea.Server());
    if (frames.empty())
      GTEST_SKIP() << kNoImage;
    ASSERT_EQ(2u, frames.size());

    gsw::WavefieldData field = Built(recipes[i]);
    gsw::WavefieldData before = Built(recipes[i > 0 ? i - 1 : 0]);
    ASSERT_NE(nullptr, field.simulation);
    ASSERT_NE(nullptr, before.simulation);
    for (const gz::msgs::Image &image : frames)
    {
      const Frame frame = DepthFrame(image);
      gsw::Advance(field, frame.time);
      gsw::Advance(before, frame.time);
      const std::vector<gz::math::Vector3d> seen = Seen(frame);
      const Comparison same = Compare(seen, field, frame.time);
      const Comparison old = Compare(seen, before, frame.time);
      std::cout << "field " << i << ", t = " << frame.time
                << " s: drawn minus field rms " << same.differenceRms
                << " m, minus the field before " << old.differenceRms
                << " m\n";
      ASSERT_GT(same.pixels, 1000);
      EXPECT_GT(same.seaRms, 0.15);
      EXPECT_LT(same.differenceRms, 0.002);
      if (i > 0)
      {
        EXPECT_GT(old.differenceRms, 0.01);
      }
    }
  }
  // One new texture, for the grid of 16 cells; and the textures of the
  // material filtered again each time its parameters were set again.
  EXPECT_EQ(recreated + 1, gLog->Count("recreating the heightmap"));
  EXPECT_EQ(filtered + 2,
      gLog->Count("'bumpMap' filtering set to anisotropic"));
}

namespace
{
/// \brief The state of a world with a wave field on it, as the server's
/// scene broadcaster answers its state service.
/// \param[in] _recipe The wave field's recipe.
/// \return The state.
gz::msgs::SerializedStepMap StateWith(const gsw::WavefieldData &_recipe)
{
  gz::sim::EntityComponentManager ecm;
  ecm.CreateComponent(ecm.CreateEntity(),
      gz::sim::components::Wavefield(_recipe));
  gz::msgs::SerializedStepMap state;
  ecm.State(*state.mutable_state(), {}, {}, true);
  return state;
}
}  // namespace

//////////////////////////////////////////////////
/// A GUI that joins a running world has no wave field on its copy of the
/// world yet. The visual asks the world's state service once, and draws the
/// sea of the recipe it finds there. The test stands in for the server: the
/// world here has no wave field at all, and the test answers the service.
TEST(WaterVisual, DrawsTheSeaOfTheWorldsStateWhenItHasNoRecipe)
{
  const gsw::WavefieldData recipe = Recipe();
  const gz::msgs::SerializedStepMap state = StateWith(recipe);
  int asked = 0;
  std::function<bool(gz::msgs::SerializedStepMap &)> answer =
    [&](gz::msgs::SerializedStepMap &_reply)
    {
      ++asked;
      _reply = state;
      return true;
    };
  gz::transport::Node node;
  ASSERT_TRUE(node.Advertise("/world/water_visual/state", answer));
  const std::size_t pulled = gLog->Count("via state pull");

  Sea sea(World(kMeshGeometry + Plugin(), DepthCamera()), std::nullopt);
  ASSERT_TRUE(sea.Loaded());
  const std::vector<Frame> frames = DepthFrames(sea, 2);
  if (frames.empty())
    GTEST_SKIP() << kNoImage;
  ASSERT_EQ(2u, frames.size());

  EXPECT_EQ(1, asked);
  EXPECT_EQ(pulled + 1, gLog->Count("via state pull"));
  gsw::WavefieldData field = Built(recipe);
  ASSERT_NE(nullptr, field.simulation);
  for (const Frame &frame : frames)
  {
    SCOPED_TRACE(frame.time);
    gsw::Advance(field, frame.time);
    const Comparison same = Compare(Seen(frame), field, frame.time);
    ASSERT_GT(same.pixels, 1000);
    EXPECT_GT(same.seaRms, 0.15);
    EXPECT_LT(same.differenceRms, 0.002);
  }
}

//////////////////////////////////////////////////
/// When the state service fails, or its state has no wave field, the visual
/// has no recipe: it draws no sea and the mesh stays flat.
TEST(WaterVisual, DrawsNoSeaWhenTheWorldsStateHasNoRecipe)
{
  for (const bool fails : {true, false})
  {
    SCOPED_TRACE(fails);
    int asked = 0;
    std::function<bool(gz::msgs::SerializedStepMap &)> answer =
      [&](gz::msgs::SerializedStepMap &_reply)
      {
        ++asked;
        gz::sim::EntityComponentManager ecm;
        ecm.CreateEntity();
        ecm.State(*_reply.mutable_state(), {}, {}, true);
        return !fails;
      };
    gz::transport::Node node;
    ASSERT_TRUE(node.Advertise("/world/water_visual/state", answer));

    Sea sea(World(kMeshGeometry + Plugin(), DepthCamera()), std::nullopt);
    ASSERT_TRUE(sea.Loaded());
    const std::vector<Frame> frames = DepthFrames(sea, 1);
    if (frames.empty())
      GTEST_SKIP() << kNoImage;

    EXPECT_EQ(1, asked);
    const std::vector<gz::math::Vector3d> seen = Seen(frames.front());
    ASSERT_GT(seen.size(), 1000u);
    EXPECT_LT(HeightRms(seen), 1e-3);
  }
}

namespace
{
/// \brief Mean grey of the middle of a colour frame of a foamy sea.
/// \param[in] _parameters What goes in the plugin's <shader><parameters>.
/// \param[in] _foam The folding metric the field hands out everywhere.
/// \param[out] _grey The mean, 0 to 255.
/// \param[in] _engine The foamy field's token.
/// \return False if no frame came: this machine cannot render.
bool FoamGrey(const std::string &_parameters, double _foam, double &_grey,
    const std::string &_engine = kFoamyEngine)
{
  gFoam = _foam;
  Sea sea(World(kMeshGeometry + Plugin(_parameters), kColourCamera),
      Recipe(_engine));
  EXPECT_TRUE(sea.Loaded());
  // The camera draws two frames a second: the third one.
  Images images(kColourTopic, 1.0, 1);
  EXPECT_TRUE(images.Subscribed());
  const std::vector<gz::msgs::Image> frames = images.Wait(sea.Server(), 10);
  if (frames.empty())
    return false;
  _grey = MiddleGrey(frames.front());
  return true;
}
}  // namespace

//////////////////////////////////////////////////
/// <foamStrength> is how far foam whitens the water: not at all at 0, to
/// white at 1, with the default, 0.7, in between. The water here is folded
/// right through, past the foam ramp, so all of it is foam.
TEST(WaterVisual, FoamStrengthSetsHowWhiteTheFoamIs)
{
  double unfolded = 0.0, none = 0.0, byDefault = 0.0, full = 0.0;
  if (!FoamGrey("", 1.0, unfolded))
    GTEST_SKIP() << kNoImage;
  ASSERT_TRUE(FoamGrey("<foamStrength>0</foamStrength>", -1.0, none));
  ASSERT_TRUE(FoamGrey("", -1.0, byDefault));
  ASSERT_TRUE(FoamGrey("<foamStrength>1</foamStrength>", -1.0, full));
  std::cout << "mean grey: " << unfolded << " folding nowhere; folded "
            << "through, " << none << " at strength 0, " << byDefault
            << " by default, " << full << " at strength 1\n";
  EXPECT_NEAR(unfolded, none, 2.0);
  EXPECT_GT(byDefault, none + 20.0);
  EXPECT_GT(full, byDefault + 20.0);
  EXPECT_GT(full, 250.0);
}

//////////////////////////////////////////////////
/// <foamThreshold> is the half width of the ramp from no foam to all foam,
/// about a folding metric of zero: water folded to 0.2 is past a narrow
/// ramp, foam free, and well inside a wide one, foamy.
TEST(WaterVisual, FoamThresholdSetsWhereFoamStarts)
{
  double unfolded = 0.0, narrow = 0.0, wide = 0.0;
  if (!FoamGrey("", 1.0, unfolded))
    GTEST_SKIP() << kNoImage;
  ASSERT_TRUE(FoamGrey("<foamThreshold>0.1</foamThreshold>", 0.2, narrow));
  ASSERT_TRUE(FoamGrey("<foamThreshold>1.0</foamThreshold>", 0.2, wide));
  std::cout << "mean grey: " << unfolded << " folding nowhere; folded to "
            << "0.2, " << narrow << " with a threshold of 0.1, " << wide
            << " with 1.0\n";
  EXPECT_NEAR(unfolded, narrow, 2.0);
  EXPECT_GT(wide, narrow + 20.0);
}

//////////////////////////////////////////////////
/// The Gerstner engine's folding metric says nothing of use, so its sea is
/// drawn without foam whatever it hands out.
TEST(WaterVisual, DrawsNoFoamForTheGerstnerEngine)
{
  double unfolded = 0.0, folded = 0.0;
  if (!FoamGrey("", 1.0, unfolded, kGerstnerKind))
    GTEST_SKIP() << kNoImage;
  ASSERT_TRUE(FoamGrey("", 0.0, folded, kGerstnerKind));
  std::cout << "mean grey: " << unfolded << " folding nowhere, " << folded
            << " folded through\n";
  EXPECT_NEAR(unfolded, folded, 2.0);
}

//////////////////////////////////////////////////
/// The tests use fixed topics, so each process takes a partition of its
/// own: two copies run at the same time do not hear each other. The
/// server's log is kept for the tests to read.
int main(int _argc, char **_argv)
{
  ::testing::InitGoogleTest(&_argc, _argv);
  const std::string partition =
      "gz_waves_rendering_test_" + std::to_string(::getpid());
  ::setenv("GZ_PARTITION", partition.c_str(), 1);
  gLog = ServerLog::Keep();
  RegisterEngines();
  gsw::RegisterWaveEngineFactory(kGerstnerKind,
      [] { return std::make_shared<GerstnerKindField>(); });
  return RUN_ALL_TESTS();
}

//////////////////////////////////////////////////
/// \brief A BlueBoat as the wakes see it, two hulls of 1.2 m by 0.18 m,
/// 8 cm deep, with no visual to hide its wake, starting at x = -12 m.
const char kWakeBoat[] = R"(
    <model name="boat">
      <static>true</static>
      <pose>-12 0 0.1 0 0 0</pose>
      <link name="link"/>
      <plugin filename="gz-maritime-wake-system"
              name="gz::sim::maritime::Wake">
        <hull><pose>0.027 0.361 0 0 0 0</pose><length>1.2</length>
          <beam>0.18</beam><draft>0.08</draft></hull>
        <hull><pose>0.027 -0.361 0 0 0 0</pose><length>1.2</length>
          <beam>0.18</beam><draft>0.08</draft></hull>
      </plugin>
    </model>
    <model name="colour_camera">
      <static>true</static>
      <pose>0 0 30 0 1.5707963267948966 0</pose>
      <link name="link">
        <sensor name="camera" type="camera">
          <camera>
            <horizontal_fov>0.8</horizontal_fov>
            <image><width>128</width><height>128</height></image>
            <clip><near>1</near><far>200</far></clip>
          </camera>
          <always_on>true</always_on>
          <update_rate>2</update_rate>
          <topic>water_visual/image</topic>
        </sensor>
      </link>
    </model>)";

/// \brief Grey of a pixel of a colour frame, from 0 to 1.
double Grey(const gz::msgs::Image &_msg, int _row, int _col)
{
  const auto *px = reinterpret_cast<const unsigned char *>(
      _msg.data().data()) + _row * _msg.step() + 3 * _col;
  return (px[0] + px[1] + px[2]) / (3.0 * 255.0);
}

/// \brief How much brighter than the frame's median the band through its
/// middle along the boat's track is: a row or a column of five pixels,
/// whichever is brighter, the camera's orientation aside.
double TrackBrightness(const gz::msgs::Image &_msg)
{
  const int w = static_cast<int>(_msg.width());
  const int h = static_cast<int>(_msg.height());
  std::vector<double> all;
  double row = 0.0, col = 0.0;
  int nr = 0, nc = 0;
  for (int r = 0; r < h; ++r)
  {
    for (int c = 0; c < w; ++c)
    {
      const double g = Grey(_msg, r, c);
      all.push_back(g);
      if (std::abs(r - h / 2) <= 2)
      {
        row += g;
        ++nr;
      }
      if (std::abs(c - w / 2) <= 2)
      {
        col += g;
        ++nc;
      }
    }
  }
  std::nth_element(all.begin(), all.begin() + all.size() / 2, all.end());
  return std::max(row / nr, col / nc) - all[all.size() / 2];
}

//////////////////////////////////////////////////
/// A boat on its way along x at 2 m/s leaves a wake the water draws: its
/// white water along the track, under a camera that looks straight down;
/// with <wake><enabled>false</enabled></wake> the track is the sea.
TEST(WaterVisual, AMovingBoatsWakeIsDrawn)
{
  std::vector<double> track;
  for (const bool enabled : {true, false})
  {
    // Synchronous: the world runs far faster than real time. The tests'
    // wave field gives no folding metric, which the shader reads as foam
    // over half the sea: none of it, so the wake's own shows
    Sea sea(World(kMeshGeometry + Plugin("<foamStrength>0</foamStrength>",
        "", std::string("<wake>") +
        (enabled ? "" : "<enabled>false</enabled>") +
        "<synchronous>true</synchronous></wake>"), kWakeBoat));
    ASSERT_TRUE(sea.Loaded());
    gz::sim::Entity boat = gz::sim::kNullEntity;
    sea.each = [&boat](const gz::sim::UpdateInfo &_info,
                       gz::sim::EntityComponentManager &_ecm)
    {
      if (boat == gz::sim::kNullEntity)
      {
        boat = _ecm.EntityByComponents(gz::sim::components::Name("boat"),
                                       gz::sim::components::Model());
      }
      const double t = std::chrono::duration<double>(_info.simTime).count();
      _ecm.SetComponentData<gz::sim::components::Pose>(
          boat, gz::math::Pose3d(-12.0 + 2.0 * t, 0, 0.1, 0, 0, 0));
      _ecm.SetChanged(boat, gz::sim::components::Pose::typeId,
                      gz::sim::ComponentState::PeriodicChange);
    };
    Images images(kColourTopic, 9.5, 1);
    const std::vector<gz::msgs::Image> frames = images.Wait(sea.Server());
    if (frames.empty())
      GTEST_SKIP() << kNoImage;
    track.push_back(TrackBrightness(frames[0]));
    std::cout << "wakes " << (enabled ? "on" : "off")
              << ": the track is " << track.back()
              << " brighter than the median\n";
  }
  // Two hulls of 0.18 m: two narrow lines of white water, widening behind
  // (0.10 brighter here)
  EXPECT_GT(track[0], 0.05) << "no white water along the track";
  EXPECT_LT(track[1], 0.01) << "the track shows with the wakes off";
}

