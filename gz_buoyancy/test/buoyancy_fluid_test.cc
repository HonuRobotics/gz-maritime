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
// The fluid the buoyancy system describes and the wrench it puts on each
// link for it: a uniform fluid, a fluid in layers, every collision shape, the
// <enable> list, and the configurations it warns about or refuses. The marked
// collisions have their tests in buoyancy_test.cc. The ideas are those of
// gz-sim's own test/integration/buoyancy.cc, with the forces checked against
// Archimedes instead of against a settled pose.
#include <gtest/gtest.h>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/entity_factory.pb.h>
#include <gz/msgs/Utility.hh>

#include <unistd.h>

#include <cmath>
#include <cstdlib>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/common/Filesystem.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/transport/Node.hh>

#include <gz/sim/components/CenterOfVolume.hh>
#include <gz/sim/components/ExternalWorldWrenchCmd.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Volume.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/sim/Util.hh>
#include <spdlog/sinks/base_sink.h>

using namespace gz;
using namespace sim;

namespace
{
/// \brief Gravity of the test worlds, m/s^2.
constexpr double kGravity{9.8};

/// \brief Step of the test worlds, s.
constexpr double kStep{0.002};

/// \brief Density of the seawater of the test worlds, kg/m^3.
constexpr double kSeawater{1025.0};

/// \brief Density of their air, kg/m^3.
constexpr double kAir{1.0};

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

  /// \brief Forget the messages so far.
  public: void Clear()
  {
    const std::lock_guard<std::mutex> lock(this->mutex_);
    this->lines.clear();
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

/// \brief What one step of the world tells us about a link.
struct LinkState
{
  /// \brief Whether the link was found at all.
  public: bool found{false};

  /// \brief The link.
  public: Entity entity{kNullEntity};

  /// \brief Whether it carries the volume and the centre of volume the
  /// buoyancy system floats a link by.
  public: bool measured{false};

  /// \brief Its volume component, if measured, m^3.
  public: double volume{0.0};

  /// \brief Its centre of volume component, if measured, in the link frame.
  public: math::Vector3d centerOfVolume;

  /// \brief Force pending on it in the step, in the world frame, N.
  public: math::Vector3d force;

  /// \brief Torque pending on it in the step, in the world frame, N m.
  public: math::Vector3d torque;

  /// \brief Its velocity after the step, m/s.
  public: math::Vector3d velocity;
};

/// \brief A world with the buoyancy system in it, and what its links carry.
class Fluid
{
  /// \brief Load a world from the test worlds.
  /// \param[in] _file World file name.
  /// \return The world.
  public: static std::unique_ptr<Fluid> FromFile(const std::string &_file)
  {
    gLog->Clear();
    ServerConfig config;
    config.SetSdfFile(common::joinPaths(TEST_WORLD_DIR, _file));
    return std::unique_ptr<Fluid>(new Fluid(config));
  }

  /// \brief Make a world of 1 m cubes of 500 kg, each a model of one link
  /// called link, around a buoyancy system.
  /// \param[in] _buoyancy The contents of the buoyancy <plugin> element.
  /// \param[in] _cubes World height of each cube's centre, by model name.
  /// \param[in] _models More models, as SDF.
  /// \return The world.
  public: static std::unique_ptr<Fluid> Make(const std::string &_buoyancy,
      const std::map<std::string, double> &_cubes,
      const std::string &_models = "")
  {
    gLog->Clear();
    std::string models;
    int count{0};
    for (const auto &[name, z] : _cubes)
    {
      models += "<model name='" + name + "'><pose>" +
          std::to_string(5 * count++) + " 0 " + std::to_string(z) +
          " 0 0 0</pose>" + Cube("link") + "</model>";
    }
    ServerConfig config;
    config.SetSdfString(R"(<?xml version="1.0"?>
<sdf version="1.9" xmlns:gz="http://gazebosim.org/schema">
  <world name="buoyancy_fluid">
    <gravity>0 0 -9.8</gravity>
    <physics name="fast" type="dart">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system"
            name="gz::sim::systems::Physics"/>
    <plugin filename="gz-maritime-buoyancy-system"
            name="gz::sim::maritime::Buoyancy">)" + _buoyancy + R"(
    </plugin>)" + models + _models + R"(
  </world>
</sdf>)");
    return std::unique_ptr<Fluid>(new Fluid(config));
  }

  /// \brief A link that is a 1 m cube of 500 kg, as SDF.
  /// \param[in] _name Name of the link.
  /// \param[in] _collision Attributes for its collision, such as the mark.
  /// \param[in] _pose Pose of the link in its model.
  /// \return The <link> element.
  public: static std::string Cube(const std::string &_name,
      const std::string &_collision = "",
      const std::string &_pose = "0 0 0 0 0 0")
  {
    return "<link name='" + _name + "'><pose>" + _pose + R"(</pose>
        <inertial>
          <mass>500</mass>
          <inertia>
            <ixx>83.333</ixx><iyy>83.333</iyy><izz>83.333</izz>
            <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
          </inertia>
        </inertial>
        <collision name="collision" )" + _collision + R"(>
          <geometry><box><size>1 1 1</size></box></geometry>
        </collision>
      </link>)";
  }

  /// \brief Take the first step: a paused one, in which the system measures
  /// the links, and then one that runs, in which it pushes them where the
  /// world file put them.
  /// \return True on success.
  public: bool Start()
  {
    return this->fixture.Server()->RunOnce(true) && this->Run(1);
  }

  /// \brief Run some steps.
  /// \param[in] _steps Steps.
  /// \return True on success.
  public: bool Run(std::size_t _steps)
  {
    return this->fixture.Server()->Run(true, _steps, false);
  }

  /// \brief A link as the last step left it.
  /// \param[in] _name Its name scoped from its top level model, such as
  /// model::link.
  /// \return Its state, not found if there is no such link.
  public: LinkState At(const std::string &_name) const
  {
    const auto it = this->links.find(_name);
    return it == this->links.end() ? LinkState() : it->second;
  }

  /// \brief Load a world.
  /// \param[in] _config The server configuration.
  private: explicit Fluid(const ServerConfig &_config)
    : fixture(_config)
  {
    // The fixture is added after the world's own systems, so this runs right
    // after the buoyancy system's PreUpdate: the wrench it added for this
    // step is still pending. Physics clears it.
    this->fixture.OnPreUpdate([this](const UpdateInfo &,
        EntityComponentManager &_ecm)
    {
      _ecm.Each<components::Link>([&](const Entity &_entity,
          const components::Link *)
      {
        Link(_entity).EnableVelocityChecks(_ecm);
        LinkState &state = this->links[removeParentScope(
            scopedName(_entity, _ecm, "::", false), "::")];
        state.found = true;
        state.entity = _entity;

        const auto *volume = _ecm.Component<components::Volume>(_entity);
        const auto *center = _ecm.Component<components::CenterOfVolume>(
            _entity);
        state.measured = nullptr != volume && nullptr != center;
        if (state.measured)
        {
          state.volume = volume->Data();
          state.centerOfVolume = center->Data();
        }

        state.force = math::Vector3d::Zero;
        state.torque = math::Vector3d::Zero;
        const auto *wrench =
            _ecm.Component<components::ExternalWorldWrenchCmd>(_entity);
        if (nullptr != wrench)
        {
          state.force = msgs::Convert(wrench->Data().force());
          state.torque = msgs::Convert(wrench->Data().torque());
        }
        return true;
      });
    });
    this->fixture.OnPostUpdate([this](const UpdateInfo &,
        const EntityComponentManager &_ecm)
    {
      for (auto &[name, state] : this->links)
      {
        state.velocity = Link(state.entity).WorldLinearVelocity(
            _ecm).value_or(math::Vector3d::Zero);
      }
    });
    this->fixture.Finalize();
  }

  /// \brief The fixture.
  public: TestFixture fixture;

  /// \brief The links, by scoped name.
  private: std::map<std::string, LinkState> links;
};

/// \brief The plugin configuration of the usual sea: seawater below z = 0 and
/// air above.
const char kSea[] = R"(
      <graded_buoyancy>
        <default_density>1025</default_density>
        <density_change>
          <above_depth>0</above_depth>
          <density>1</density>
        </density_change>
      </graded_buoyancy>)";

/// \brief The force on a body with part of it in seawater and the rest of it
/// in air, by Archimedes.
/// \param[in] _volume Its whole volume, m^3.
/// \param[in] _wet The part of that under the surface, m^3.
/// \return The force, up, N.
double Afloat(double _volume, double _wet)
{
  return kGravity * (kSeawater * _wet + kAir * (_volume - _wet));
}

/// \brief Expect a link to be pushed straight up through its origin.
/// \param[in] _link The link.
/// \param[in] _force The force, N.
/// \param[in] _what What the link is, for the failure message.
void ExpectLift(const LinkState &_link, double _force, const std::string &_what)
{
  ASSERT_TRUE(_link.found) << _what;
  EXPECT_TRUE(_link.measured) << _what;
  // A part in a million: some shapes are cut at the surface by quadrature.
  EXPECT_NEAR(0.0, _link.force.X(), 1e-6 * _force) << _what;
  EXPECT_NEAR(0.0, _link.force.Y(), 1e-6 * _force) << _what;
  EXPECT_NEAR(_force, _link.force.Z(), 1e-6 * _force) << _what;
  EXPECT_NEAR(0.0, _link.torque.Length(), 1e-6 * _force) << _what;
}

/// \brief Expect a link to be left alone by the fluid.
/// \param[in] _link The link.
/// \param[in] _what What the link is, for the failure message.
void ExpectNoLift(const LinkState &_link, const std::string &_what)
{
  ASSERT_TRUE(_link.found) << _what;
  EXPECT_FALSE(_link.measured) << _what;
  EXPECT_EQ(math::Vector3d::Zero, _link.force) << _what;
  EXPECT_EQ(math::Vector3d::Zero, _link.torque) << _what;
}
}  // namespace

/////////////////////////////////////////////////
/// In a uniform fluid every shape is pushed up by the weight of the fluid its
/// whole volume displaces, wherever it is.
TEST(UniformFluid, EveryShapeDisplacesItsVolume)
{
  auto world = Fluid::FromFile("buoyancy_uniform.sdf");
  ASSERT_TRUE(world->Start());

  const std::map<std::string, double> volumes{
    {"box", 1.0 * 2.0 * 0.5},
    {"sphere", 4.0 / 3.0 * GZ_PI * std::pow(0.5, 3)},
    {"cylinder", GZ_PI * std::pow(0.5, 2) * 2.0},
    {"capsule", GZ_PI * std::pow(0.25, 2) * 1.0 +
        4.0 / 3.0 * GZ_PI * std::pow(0.25, 3)},
    {"ellipsoid", 4.0 / 3.0 * GZ_PI * 0.5 * 1.0 * 0.25},
    {"cone", GZ_PI * std::pow(0.5, 2) * 1.5 / 3.0},
    {"mesh", 1.0}};
  for (const auto &[name, volume] : volumes)
  {
    const LinkState link = world->At(name + "::link");
    ExpectLift(link, 1000.0 * volume * kGravity, name);
    EXPECT_NEAR(volume, link.volume, 1e-9) << name;
  }
}

/////////////////////////////////////////////////
/// The force acts at the centre of volume of the link's collisions, each
/// weighted by its volume, so a link that displaces off its origin is turned
/// as well as lifted.
TEST(UniformFluid, ForceActsAtTheCentreOfVolume)
{
  auto world = Fluid::FromFile("buoyancy_uniform.sdf");
  ASSERT_TRUE(world->Start());

  // 1 m^3 at (1, 0, 0) and 2 m^3 at (-1, 0, 0.5).
  const LinkState link = world->At("two_floats::link");
  ASSERT_TRUE(link.measured);
  EXPECT_DOUBLE_EQ(3.0, link.volume);
  EXPECT_NEAR(-1.0 / 3.0, link.centerOfVolume.X(), 1e-12);
  EXPECT_NEAR(0.0, link.centerOfVolume.Y(), 1e-12);
  EXPECT_NEAR(1.0 / 3.0, link.centerOfVolume.Z(), 1e-12);

  const double lift = 1000.0 * 3.0 * kGravity;
  EXPECT_NEAR(lift, link.force.Z(), 1e-9);
  // The model is turned a quarter turn about Z, which puts the centre of
  // volume at (0, -1/3, 1/3) from the origin in the world: lift there is a
  // torque about X.
  EXPECT_NEAR(-lift / 3.0, link.torque.X(), 1e-6);
  EXPECT_NEAR(0.0, link.torque.Y(), 1e-6);
  EXPECT_NEAR(0.0, link.torque.Z(), 1e-6);
}

/////////////////////////////////////////////////
/// A body that weighs what it displaces hovers, a lighter one rises and a
/// heavier one sinks, each with the acceleration of the force left over.
TEST(UniformFluid, BodiesHoverRiseOrSinkByTheirDensity)
{
  auto world = Fluid::FromFile("buoyancy_uniform.sdf");
  ASSERT_TRUE(world->Start());
  const int steps{250};
  ASSERT_TRUE(world->Run(steps - 1));

  const double time = steps * kStep;
  const auto rise = [&](double _volume, double _mass)
  {
    return (1000.0 * _volume / _mass - 1.0) * kGravity * time;
  };

  // 1 m^3 and 1000 kg.
  EXPECT_NEAR(0.0, world->At("box::link").velocity.Z(), 1e-9);
  // 0.52 m^3 and 100 kg.
  const double sphere = world->At("sphere::link").velocity.Z();
  EXPECT_GT(sphere, 1.0);
  EXPECT_NEAR(rise(4.0 / 3.0 * GZ_PI * std::pow(0.5, 3), 100), sphere, 1e-6);
  // 1.57 m^3 and 3000 kg.
  const double cylinder = world->At("cylinder::link").velocity.Z();
  EXPECT_LT(cylinder, -1.0);
  EXPECT_NEAR(rise(GZ_PI * std::pow(0.5, 2) * 2.0, 3000), cylinder, 1e-6);
}

/////////////////////////////////////////////////
/// Shapes without a volume the system can find do not float, and the ones it
/// cannot read say why.
TEST(UniformFluid, ShapesWithoutAVolumeDoNotFloat)
{
  auto world = Fluid::FromFile("buoyancy_no_volume.sdf");
  ASSERT_TRUE(world->Start());

  ExpectLift(world->At("box::link"), 1000.0 * kGravity, "box");
  ExpectNoLift(world->At("plane::link"), "plane");
  ExpectNoLift(world->At("polyline::link"), "polyline");
  ExpectNoLift(world->At("not_a_mesh::link"), "not a mesh");
  EXPECT_GT(gLog->Count("Unsupported collision geometry["), 0u);
  EXPECT_GT(gLog->Count("Invalid mesh filename["), 0u);
  EXPECT_EQ(0u, gLog->Count("Unable to load mesh["));

  // They fall as if the fluid were not there.
  ASSERT_TRUE(world->Run(99));
  EXPECT_NEAR(0.0, world->At("box::link").velocity.Z(), 1e-9);
  for (const auto &name : {"plane", "polyline", "not_a_mesh"})
  {
    EXPECT_NEAR(-kGravity * 100 * kStep,
        world->At(std::string(name) + "::link").velocity.Z(), 1e-9) << name;
  }
}

/////////////////////////////////////////////////
/// A model spawned with a collision mesh whose file is missing does not
/// float, and the system names the file.
TEST(UniformFluid, SpawnedModelWithAMissingMeshDoesNotFloat)
{
  auto world = Fluid::FromFile("buoyancy_no_volume.sdf");
  ASSERT_TRUE(world->Start());

  const std::string file =
      common::joinPaths(TEST_WORLD_DIR, "meshes", "missing.obj");
  msgs::EntityFactory req;
  req.set_sdf(R"(<?xml version="1.0"?>
  <sdf version="1.9">
    <model name="missing_mesh">
      <link name="link">
        <inertial>
          <mass>100</mass>
          <inertia>
            <ixx>16</ixx><iyy>16</iyy><izz>16</izz>
            <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
          </inertia>
        </inertial>
        <collision name="collision">
          <geometry><mesh><uri>)" + file + R"(</uri></mesh></geometry>
        </collision>
      </link>
    </model>
  </sdf>)");
  req.mutable_pose()->mutable_position()->set_x(20.0);

  transport::Node node;
  msgs::Boolean rep;
  bool result{false};
  ASSERT_TRUE(node.Request("/world/buoyancy_no_volume/create", req, 5000, rep,
      result));
  ASSERT_TRUE(result);
  ASSERT_TRUE(rep.data());

  ASSERT_TRUE(world->Run(10));
  ExpectNoLift(world->At("missing_mesh::link"), "missing mesh");
  EXPECT_GT(gLog->Count("Unable to load mesh[" + file + "]"), 0u);
  ExpectLift(world->At("box::link"), 1000.0 * kGravity, "box");
}

/////////////////////////////////////////////////
/// With a surface, each shape is pushed by the seawater its wet part
/// displaces and by the air the rest does.
TEST(GradedFluid, EveryShapeIsCutAtTheSurface)
{
  auto world = Fluid::FromFile("buoyancy_graded_shapes.sdf");
  ASSERT_TRUE(world->Start());

  const double box = 1.0 * 2.0 * 0.5;
  ExpectLift(world->At("box::link"), Afloat(box, box / 2), "box");

  const double sphere = 4.0 / 3.0 * GZ_PI * std::pow(0.5, 3);
  ExpectLift(world->At("sphere::link"), Afloat(sphere, sphere / 2), "sphere");
  // Its centre 0.25 m above the surface leaves a cap 0.25 m deep under it.
  const double cap = GZ_PI * std::pow(0.25, 2) * (3 * 0.5 - 0.25) / 3.0;
  ExpectLift(world->At("sphere_riding_high::link"), Afloat(sphere, cap),
      "sphere riding high");

  const double cylinder = GZ_PI * std::pow(0.5, 2) * 2.0;
  ExpectLift(world->At("cylinder::link"), Afloat(cylinder, cylinder / 2),
      "cylinder");
  // Upright and 0.5 m higher: a quarter of its 2 m is under.
  ExpectLift(world->At("cylinder_riding_high::link"),
      Afloat(cylinder, cylinder / 4), "cylinder riding high");

  const double capsule = GZ_PI * std::pow(0.25, 2) * 1.0 +
      4.0 / 3.0 * GZ_PI * std::pow(0.25, 3);
  ExpectLift(world->At("capsule::link"), Afloat(capsule, capsule / 2),
      "capsule");

  const double ellipsoid = 4.0 / 3.0 * GZ_PI * 0.5 * 1.0 * 0.25;
  ExpectLift(world->At("ellipsoid::link"), Afloat(ellipsoid, ellipsoid / 2),
      "ellipsoid");

  // A cone stands on its base, so the half of its height under the surface
  // is all of it but the top cone of half the size: seven eighths.
  const double cone = GZ_PI * std::pow(0.5, 2) * 1.5 / 3.0;
  ExpectLift(world->At("cone::link"), Afloat(cone, cone * 7 / 8), "cone");
}

/////////////////////////////////////////////////
/// The surface is cut through a shape as the shape is posed, not along its
/// own axes.
TEST(GradedFluid, PosedBoxesAreCutByTheWorldsSurface)
{
  auto world = Fluid::FromFile("buoyancy_graded_shapes.sdf");
  ASSERT_TRUE(world->Start());

  // 1 x 1 x 2 m lying on its side, half of it under.
  ExpectLift(world->At("box_on_its_side::link"), Afloat(2.0, 1.0),
      "box on its side");

  // 2 x 2 x 1 m, 1e-10 rad off level: lifted, and not turned.
  ExpectLift(world->At("box_nearly_level::link"), Afloat(4.0, 2.0),
      "box nearly level");

  // The same box heeled 0.2 rad about X. Its wet part keeps its volume and
  // moves to the low side: for a wall sided hull of beam b and draft T
  // heeled by phi, to y = -b^2 tan(phi) / (12 T) and
  // z = b^2 tan^2(phi) / (24 T) - T / 2 in the hull's frame. The air it
  // displaces is centred opposite. Lift at those two points is a moment
  // about X that rights the hull.
  const LinkState heeled = world->At("box_heeled::link");
  ASSERT_TRUE(heeled.measured);
  EXPECT_NEAR(Afloat(4.0, 2.0), heeled.force.Z(), 1e-6);
  const double phi{0.2};
  const double beam{2.0};
  const double draft{0.5};
  const double y = -beam * beam * std::tan(phi) / (12 * draft);
  const double z = beam * beam * std::pow(std::tan(phi), 2) / (24 * draft) -
      draft / 2;
  const double arm = y * std::cos(phi) - z * std::sin(phi);
  const double righting = arm * kGravity * 2.0 * (kSeawater - kAir);
  EXPECT_LT(righting, -1000.0);
  EXPECT_NEAR(righting, heeled.torque.X(), 1e-6);
  EXPECT_NEAR(0.0, heeled.torque.Y(), 1e-6);
  EXPECT_NEAR(0.0, heeled.torque.Z(), 1e-6);
}

/////////////////////////////////////////////////
/// A mesh has a volume, but the system cannot cut one at a surface: in a
/// graded fluid a link with only a mesh is measured and gets no force. It
/// says so in a warning, once per process.
TEST(GradedFluid, MeshIsNotCutAndGetsNoForce)
{
  auto world = Fluid::FromFile("buoyancy_graded_shapes.sdf");
  ASSERT_TRUE(world->Start());

  const LinkState mesh = world->At("mesh::link");
  ASSERT_TRUE(mesh.found);
  EXPECT_TRUE(mesh.measured);
  EXPECT_NEAR(1.0, mesh.volume, 1e-9);
  EXPECT_EQ(math::Vector3d::Zero, mesh.force);
  EXPECT_EQ(math::Vector3d::Zero, mesh.torque);
}

/////////////////////////////////////////////////
/// With more than one <density_change>, each layer pushes with its own
/// density on the part of a body that is in it.
TEST(GradedFluid, EachLayerPushesWithItsOwnDensity)
{
  auto world = Fluid::FromFile("buoyancy_layers.sdf");
  ASSERT_TRUE(world->Start());

  ExpectLift(world->At("in_seawater::link"), kGravity * 1025.0, "in seawater");
  ExpectLift(world->At("in_fresh_water::link"), kGravity * 1000.0,
      "in fresh water");
  ExpectLift(world->At("in_air::link"), kGravity * 1.0, "in air");
  ExpectLift(world->At("column::link"),
      kGravity * (1025.0 * 1 + 1000.0 * 2 + 1.0 * 1), "column");
}

/////////////////////////////////////////////////
/// A surfaced body is pushed less the higher it rides, so a light cube
/// released half under comes up and a heavy one goes down.
TEST(GradedFluid, CubesRiseOrSinkTowardsTheirWaterline)
{
  auto world = Fluid::Make(kSea, {{"cube", 0.0}}, R"(
    <model name="heavy">
      <pose>10 0 0 0 0 0</pose>
      <link name="link">
        <inertial>
          <mass>800</mass>
          <inertia>
            <ixx>133</ixx><iyy>133</iyy><izz>133</izz>
            <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
          </inertia>
        </inertial>
        <collision name="collision">
          <geometry><box><size>1 1 1</size></box></geometry>
        </collision>
      </link>
    </model>)");
  ASSERT_TRUE(world->Start());

  // Half under, each is lifted by the weight of 513 kg of water and air:
  // more than the 500 kg cube weighs, less than the 800 kg one.
  ExpectLift(world->At("cube::link"), Afloat(1.0, 0.5), "cube");
  ExpectLift(world->At("heavy::link"), Afloat(1.0, 0.5), "heavy");

  ASSERT_TRUE(world->Run(100));
  const LinkState cube = world->At("cube::link");
  const LinkState heavy = world->At("heavy::link");
  EXPECT_GT(cube.velocity.Z(), 0.0);
  EXPECT_LT(cube.force.Z(), Afloat(1.0, 0.5)) << "less of it is under";
  EXPECT_LT(heavy.velocity.Z(), 0.0);
  EXPECT_GT(heavy.force.Z(), Afloat(1.0, 0.5)) << "more of it is under";
}

/////////////////////////////////////////////////
/// With an <enable> list, a link floats through its unmarked collisions only
/// if the list names it or something that contains it. A link that marks a
/// collision floats whatever the list says.
TEST(EnableList, OnlyListedEntitiesFloat)
{
  const std::string models =
      "<model name='partly'><pose>0 -10 0 0 0 0</pose>" +
      Fluid::Cube("float") +
      Fluid::Cube("ballast", "", "0 0 -2 0 0 0") + R"(
        <joint name="joint" type="fixed">
          <parent>float</parent><child>ballast</child>
        </joint>
      </model>
      <model name="carrier">
        <pose>0 10 0 0 0 0</pose>)" + Fluid::Cube("deck") +
      "<model name='pod'><pose>0 0 -2 0 0 0</pose>" + Fluid::Cube("link") +
      R"(</model>
        <joint name="joint" type="fixed">
          <parent>deck</parent><child>pod::link</child>
        </joint>
      </model>
      <model name="marked">
        <pose>0 20 0 0 0 0</pose>)" +
      Fluid::Cube("link", "gz:buoyancy='true'") + "</model>";
  auto world = Fluid::Make(std::string(kSea) + R"(
      <enable>listed</enable>
      <enable>partly::float</enable>
      <enable>carrier::pod</enable>)",
      {{"listed", 0.0}, {"unlisted", 0.0}}, models);
  ASSERT_TRUE(world->Start());

  const double lift = Afloat(1.0, 0.5);
  ExpectLift(world->At("listed::link"), lift, "a listed model");
  ExpectNoLift(world->At("unlisted::link"), "a model not listed");
  ExpectLift(world->At("partly::float"), lift, "a listed link");
  ExpectNoLift(world->At("partly::ballast"), "the link beside a listed one");
  ExpectLift(world->At("carrier::pod::link"), Afloat(1.0, 1.0),
      "a link of a listed nested model");
  ExpectNoLift(world->At("carrier::deck"), "the link beside a listed model");
  ExpectLift(world->At("marked::link"), lift, "a marked link not listed");
}

/////////////////////////////////////////////////
/// <enable_by_default>true beside an <enable> list floats everything: the
/// list changes nothing.
TEST(EnableList, EnableByDefaultFloatsTheRestToo)
{
  auto world = Fluid::Make(std::string(kSea) + R"(
      <enable>listed</enable>
      <enable_by_default>true</enable_by_default>)",
      {{"listed", 0.0}, {"unlisted", 0.0}});
  ASSERT_TRUE(world->Start());

  ExpectLift(world->At("listed::link"), Afloat(1.0, 0.5), "listed");
  ExpectLift(world->At("unlisted::link"), Afloat(1.0, 0.5), "unlisted");
}

/////////////////////////////////////////////////
/// <enable_by_default>false beside an <enable> list is the list alone.
TEST(EnableList, EnableByDefaultFalseKeepsTheList)
{
  auto world = Fluid::Make(std::string(kSea) + R"(
      <enable>listed</enable>
      <enable_by_default>false</enable_by_default>)",
      {{"listed", 0.0}, {"unlisted", 0.0}});
  ASSERT_TRUE(world->Start());

  ExpectLift(world->At("listed::link"), Afloat(1.0, 0.5), "listed");
  ExpectNoLift(world->At("unlisted::link"), "unlisted");
}

/////////////////////////////////////////////////
/// A system told nothing about its fluid warns and takes it for water,
/// 1000 kg/m^3 everywhere.
TEST(Configuration, NoFluidGivenIsWaterEverywhere)
{
  auto world = Fluid::Make("", {{"low", -10.0}, {"high", 10.0}});
  EXPECT_EQ(1u, gLog->Count(
      "Neither <graded_buoyancy> nor <uniform_fluid_density> specified"));
  ASSERT_TRUE(world->Start());

  ExpectLift(world->At("low::link"), 1000.0 * kGravity, "low");
  ExpectLift(world->At("high::link"), 1000.0 * kGravity, "high");
}

/////////////////////////////////////////////////
/// <uniform_fluid_density> sets the density of that fluid.
TEST(Configuration, UniformDensityScalesTheForce)
{
  auto world = Fluid::Make(
      "<uniform_fluid_density>680</uniform_fluid_density>",
      {{"low", -10.0}, {"high", 10.0}});
  EXPECT_EQ(0u, gLog->Count("Neither <graded_buoyancy> nor"));
  ASSERT_TRUE(world->Start());

  ExpectLift(world->At("low::link"), 680.0 * kGravity, "low");
  ExpectLift(world->At("high::link"), 680.0 * kGravity, "high");
}

/////////////////////////////////////////////////
/// A <graded_buoyancy> without a <density_change> has no surface: it warns
/// and behaves as a uniform fluid of the default density.
TEST(Configuration, GradedFluidWithoutLayersIsUniform)
{
  auto world = Fluid::Make(R"(
      <graded_buoyancy>
        <default_density>800</default_density>
      </graded_buoyancy>)", {{"low", -10.0}, {"high", 10.0}});
  EXPECT_EQ(1u, gLog->Count(
      "No <density_change> elements in <graded_buoyancy>"));
  ASSERT_TRUE(world->Start());

  ExpectLift(world->At("low::link"), 800.0 * kGravity, "low");
  ExpectLift(world->At("high::link"), 800.0 * kGravity, "high");
}

/////////////////////////////////////////////////
/// A <density_change> without <above_depth> is warned about and starts at
/// z = 0.
TEST(Configuration, LayerWithoutDepthStartsAtZero)
{
  auto world = Fluid::Make(R"(
      <graded_buoyancy>
        <default_density>1025</default_density>
        <density_change>
          <density>1</density>
        </density_change>
      </graded_buoyancy>)",
      {{"low", -10.0}, {"surfaced", 0.0}, {"high", 10.0}});
  EXPECT_EQ(1u, gLog->Count("No <above_depth> tag was found"));
  EXPECT_EQ(0u, gLog->Count("No <density> tag was found"));
  ASSERT_TRUE(world->Start());

  ExpectLift(world->At("low::link"), Afloat(1.0, 1.0), "low");
  ExpectLift(world->At("surfaced::link"), Afloat(1.0, 0.5), "surfaced");
  ExpectLift(world->At("high::link"), Afloat(1.0, 0.0), "high");
}

/////////////////////////////////////////////////
/// A <density_change> without <density> is warned about and is a layer of
/// nothing: above it a body is not pushed at all.
TEST(Configuration, LayerWithoutDensityIsEmpty)
{
  auto world = Fluid::Make(R"(
      <graded_buoyancy>
        <default_density>1025</default_density>
        <density_change>
          <above_depth>0</above_depth>
        </density_change>
      </graded_buoyancy>)",
      {{"low", -10.0}, {"surfaced", 0.0}, {"high", 10.0}});
  EXPECT_EQ(1u, gLog->Count("No <density> tag was found"));
  EXPECT_EQ(0u, gLog->Count("No <above_depth> tag was found"));
  ASSERT_TRUE(world->Start());

  ExpectLift(world->At("low::link"), kGravity * 1025.0, "low");
  ExpectLift(world->At("surfaced::link"), kGravity * 1025.0 / 2, "surfaced");
  const LinkState high = world->At("high::link");
  EXPECT_TRUE(high.measured);
  EXPECT_EQ(math::Vector3d::Zero, high.force);
}

/////////////////////////////////////////////////
/// The system belongs to a world. In a model it finds no gravity, says so,
/// and floats nothing: the model falls as if there were no fluid.
TEST(Configuration, AttachedToAModelIsRefused)
{
  gLog->Clear();
  ServerConfig config;
  config.SetSdfString(R"(<?xml version="1.0"?>
<sdf version="1.9">
  <world name="buoyancy_in_a_model">
    <gravity>0 0 -9.8</gravity>
    <physics name="fast" type="dart">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system"
            name="gz::sim::systems::Physics"/>
    <model name="cube">)" + Fluid::Cube("link") + R"(
      <plugin filename="gz-maritime-buoyancy-system"
              name="gz::sim::maritime::Buoyancy">
        <uniform_fluid_density>1000</uniform_fluid_density>
      </plugin>
    </model>
  </world>
</sdf>)");

  TestFixture fixture(config);
  math::Vector3d force;
  math::Vector3d velocity;
  fixture.OnPreUpdate([&](const UpdateInfo &, EntityComponentManager &_ecm)
  {
    _ecm.Each<components::Link>([&](const Entity &_entity,
        const components::Link *)
    {
      Link(_entity).EnableVelocityChecks(_ecm);
      const auto *wrench =
          _ecm.Component<components::ExternalWorldWrenchCmd>(_entity);
      if (nullptr != wrench)
        force = msgs::Convert(wrench->Data().force());
      velocity = Link(_entity).WorldLinearVelocity(_ecm).value_or(
          math::Vector3d::Zero);
      return true;
    });
  });
  fixture.Finalize();
  EXPECT_EQ(1u, gLog->Count("Make sure this plugin is attached to a <world>"));

  // One more step than the fall asserted on: the velocity is read before
  // each step.
  ASSERT_TRUE(fixture.Server()->Run(true, 11, false));
  EXPECT_EQ(math::Vector3d::Zero, force);
  EXPECT_NEAR(-kGravity * 10 * kStep, velocity.Z(), 1e-9);
}

/////////////////////////////////////////////////
/// Each run of the test keeps to a partition of its own, so the server's
/// services stay apart from any other simulation on the machine, and keeps
/// the server's warnings and errors for the tests to read.
int main(int _argc, char **_argv)
{
  ::testing::InitGoogleTest(&_argc, _argv);
  const std::string partition =
      "gz_buoyancy_fluid_test_" + std::to_string(::getpid());
  ::setenv("GZ_PARTITION", partition.c_str(), 1);
  common::Console::SetVerbosity(2);
  gLog = std::make_shared<Log>();
  common::Console::Root().RawLogger().sinks().push_back(gLog);
  return RUN_ALL_TESTS();
}
