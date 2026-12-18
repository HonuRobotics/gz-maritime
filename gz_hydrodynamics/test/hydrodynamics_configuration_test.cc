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
// What the plugin makes of its configuration: a link it cannot find, added
// mass given twice, the quadratic terms upstream warns about, its own
// current topic under a namespace, a paused world, a reset, and a current
// table that lacks a field, ends, starts later, does not reach the vehicle
// or cannot be placed in the world.
#include <gtest/gtest.h>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/entity_factory.pb.h>
#include <gz/msgs/vector3d.pb.h>
#include <gz/msgs/wrench.pb.h>

#include <chrono>
#include <cstddef>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <spdlog/sinks/base_sink.h>

#include <gz/common/Console.hh>
#include <gz/common/Filesystem.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/Utility.hh>
#include <gz/transport/Node.hh>

#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/sim/components/ExternalWorldWrenchCmd.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>

using namespace gz;
using namespace sim;

namespace
{
/// \brief Keeps what the server logs, so a test can ask what was reported.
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

/// \brief The sink every test reads, added to the server's log at its first
/// use, with warnings let through.
/// \return The sink.
Log &ServerLog()
{
  static std::shared_ptr<Log> log;
  if (!log)
  {
    common::Console::SetVerbosity(2);
    log = std::make_shared<Log>();
    common::Console::Root().RawLogger().sinks().push_back(log);
  }
  return *log;
}

/// \brief Linear damping alone, 20 N s/m: a 10 kg body catches the water up
/// with a time constant of half a second, and at rest in 0.5 m/s of water
/// it is pushed with 10 N.
const char kDamping[] =
    "<xU>-20</xU><yV>-20</yV><zW>-20</zW><kP>-1</kP><mQ>-1</mQ><nR>-1</nR>";

/// \brief The plugin's own current, 0.5 m/s along +y.
const char kOwnCurrent[] = "<default_current>0 0.5 0</default_current>";

/// \brief A 10 kg sphere with the plugin.
/// \param[in] _name Model name.
/// \param[in] _x Where it is along x, m.
/// \param[in] _plugin What the plugin element holds.
/// \param[in] _inertial More for the link's <inertial>.
/// \param[in] _link Link name.
/// \return The <model> element.
std::string Sphere(const std::string &_name, const double _x,
    const std::string &_plugin, const std::string &_inertial = "",
    const std::string &_link = "link")
{
  return R"(
    <model name=")" + _name + R"(">
      <pose>)" + std::to_string(_x) + R"( 0 0 0 0 0</pose>
      <link name=")" + _link + R"(">
        <inertial>
          <mass>10</mass>
          <inertia>
            <ixx>0.1</ixx><iyy>0.1</iyy><izz>0.1</izz>
            <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
          </inertia>)" + _inertial + R"(
        </inertial>
        <collision name="collision">
          <geometry><sphere><radius>0.25</radius></sphere></geometry>
        </collision>
      </link>
      <plugin filename="gz-maritime-hydrodynamics-system"
              name="gz::sim::maritime::Hydrodynamics">)" + _plugin + R"(
      </plugin>
    </model>)";
}

/// \brief A current table for the world, loaded by EnvironmentPreload.
/// \param[in] _file The table, a file of the test worlds.
/// \param[in] _space Attributes of its <space>.
/// \return The <plugin> element.
std::string Table(const std::string &_file, const std::string &_space = "")
{
  return R"(
    <plugin filename="gz-sim-environment-preload-system"
            name="gz::sim::systems::EnvironmentPreload">
      <data>)" + common::joinPaths(TEST_WORLD_DIR, _file) + R"(</data>
      <dimensions>
        <time>timestamp</time>
        <space )" + _space + R"(><x>x</x><y>y</y><z>z</z></space>
      </dimensions>
    </plugin>)";
}

/// \brief A world without gravity, called "configuration", that keeps the
/// velocity of every model's link and the force waiting on it.
class ConfiguredWorld
{
  /// \brief Constructor.
  /// \param[in] _content The world's models and plugins.
  public: explicit ConfiguredWorld(const std::string &_content)
  {
    ServerLog().Clear();
    ServerConfig config;
    config.SetSdfString(R"(<?xml version="1.0"?>
<sdf version="1.11">
  <world name="configuration">
    <gravity>0 0 0</gravity>
    <physics name="1ms" type="dart">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system"
            name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system"
            name="gz::sim::systems::UserCommands"/>)" + _content + R"(
  </world>
</sdf>)");
    this->fixture = std::make_unique<TestFixture>(config);

    // The fixture comes after the world's systems, so this runs after the
    // plugin's PreUpdate: the force it added for this step is still
    // waiting. Physics clears it.
    this->fixture->OnPreUpdate([this](const UpdateInfo &,
        EntityComponentManager &_ecm)
    {
      this->force.clear();
      _ecm.Each<components::Model, components::Name>(
          [&](const Entity &_model, const components::Model *,
              const components::Name *_name) -> bool
          {
            const Entity link = _ecm.EntityByComponents(
                components::Link(), components::ParentEntity(_model));
            Link(link).EnableVelocityChecks(_ecm);
            const auto *wrench =
                _ecm.Component<components::ExternalWorldWrenchCmd>(link);
            this->force[_name->Data()] = nullptr == wrench ?
                math::Vector3d::Zero : msgs::Convert(wrench->Data().force());
            return true;
          });
    });
    this->fixture->OnPostUpdate([this](const UpdateInfo &,
        const EntityComponentManager &_ecm)
    {
      _ecm.Each<components::Model, components::Name>(
          [&](const Entity &_model, const components::Model *,
              const components::Name *_name) -> bool
          {
            const Entity link = _ecm.EntityByComponents(
                components::Link(), components::ParentEntity(_model));
            const auto *vel =
                _ecm.Component<components::WorldLinearVelocity>(link);
            if (nullptr != vel)
              this->velocity[_name->Data()] = vel->Data();
            return true;
          });
    });
    this->fixture->Finalize();
  }

  /// \brief Run some steps.
  /// \param[in] _steps Steps.
  /// \return True on success.
  public: bool Run(const std::size_t _steps)
  {
    return this->fixture->Server()->Run(true, _steps, false);
  }

  /// \brief Add a model to the running world.
  /// \param[in] _model Its <model> element.
  /// \return True if it was created.
  public: bool Spawn(const std::string &_model)
  {
    transport::Node node;
    msgs::EntityFactory req;
    req.set_sdf("<?xml version=\"1.0\"?><sdf version=\"1.11\">" + _model +
        "</sdf>");
    msgs::Boolean rep;
    bool result{false};
    return node.Request("/world/configuration/create", req, 5000, rep,
        result) && result && rep.data();
  }

  /// \brief The fixture.
  public: std::unique_ptr<TestFixture> fixture;

  /// \brief World linear velocity of each model's link, by model name.
  public: std::map<std::string, math::Vector3d> velocity;

  /// \brief The force on each model's link that the last step found
  /// waiting, in the world, by model name.
  public: std::map<std::string, math::Vector3d> force;
};

/// \brief Publish a current on a topic once somebody listens to it.
/// \param[in] _topic The topic.
/// \param[in] _current The current, m/s.
/// \return True if somebody listened and it was sent.
bool SendCurrent(const std::string &_topic, const math::Vector3d &_current)
{
  transport::Node node;
  auto pub = node.Advertise<msgs::Vector3d>(_topic);
  for (int i = 0; i < 100 && !pub.HasConnections(); ++i)
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  if (!pub.HasConnections() || !pub.Publish(msgs::Convert(_current)))
    return false;
  // Delivery is asynchronous; the plugin keeps it for its next step.
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  return true;
}

/// \brief Tolerance on a settled drift, m/s.
constexpr double kTol{0.01};
}  // namespace

/////////////////////////////////////////////////
/// A plugin without <link_name> says so and pushes nothing: its own
/// current would carry the sphere along +y.
TEST(HydrodynamicsConfiguration, MissingLinkNameIsReported)
{
  ConfiguredWorld world(Sphere("sphere", 0,
      std::string(kDamping) + kOwnCurrent));
  EXPECT_EQ(1u, ServerLog().Count("You must specify a <link_name>"));

  ASSERT_TRUE(world.Run(200));
  EXPECT_EQ(math::Vector3d::Zero, world.velocity["sphere"]);
}

/////////////////////////////////////////////////
/// So does one whose link is not in its model.
TEST(HydrodynamicsConfiguration, UnknownLinkIsReported)
{
  ConfiguredWorld world(Sphere("sphere", 0,
      std::string("<link_name>hull</link_name>") + kDamping + kOwnCurrent));
  EXPECT_EQ(1u, ServerLog().Count("does not exist"));

  ASSERT_TRUE(world.Run(200));
  EXPECT_EQ(math::Vector3d::Zero, world.velocity["sphere"]);
}

/////////////////////////////////////////////////
/// The quadratic terms without "abs", such as <xUU>, may make the
/// simulation unstable: one warning for the plugin that sets one, none for
/// the one that keeps to <xUabsU>.
TEST(HydrodynamicsConfiguration, QuadraticTermsWithoutAbsWarn)
{
  const std::string warning = "parameters that may cause instabilities";
  {
    ConfiguredWorld world(Sphere("sphere", 0,
        std::string("<link_name>link</link_name>") + kDamping +
        "<xUabsU>-20</xUabsU>"));
    EXPECT_EQ(0u, ServerLog().Count(warning));
  }
  ConfiguredWorld world(Sphere("sphere", 0,
      std::string("<link_name>link</link_name>") + kDamping +
      "<xUU>-20</xUU><yVV>-20</yVV>"));
  EXPECT_EQ(1u, ServerLog().Count(warning));
}

/////////////////////////////////////////////////
/// Added mass in the link's <fluid_added_mass> and in the plugin as well
/// counts twice, which is an error; with the plugin's added mass disabled
/// it is not, and neither is added mass in one place alone.
TEST(HydrodynamicsConfiguration, AddedMassGivenTwiceIsAnError)
{
  const std::string native =
      "<fluid_added_mass><xx>1</xx><yy>6</yy><zz>3</zz></fluid_added_mass>";
  const std::string own = "<xDotU>-1</xDotU><yDotV>-6</yDotV>";
  auto plugin = [](const std::string &_link, const std::string &_rest)
  {
    return "<link_name>" + _link + "</link_name>" + kDamping + _rest;
  };
  ConfiguredWorld world(
      Sphere("twice", 0, plugin("twice_link", own), native, "twice_link") +
      Sphere("disabled", 5, plugin("disabled_link",
          own + "<disable_added_mass>true</disable_added_mass>"), native,
          "disabled_link") +
      Sphere("native", 10, plugin("native_link", ""), native,
          "native_link") +
      Sphere("own", 15, plugin("own_link", own), "", "own_link"));

  const std::string error = "] has <fluid_added_mass> in SDF and added mass "
      "parameters in the Hydrodynamics plugin";
  EXPECT_EQ(1u, ServerLog().Count("Link [twice_link" + error));
  EXPECT_EQ(1u, ServerLog().Count(error));
  ASSERT_TRUE(world.Run(1));
}

/////////////////////////////////////////////////
/// With a <namespace> the plugin listens to the current on
/// /model/<namespace>/ocean_current and not on /ocean_current: the sphere
/// settles at the current sent there.
TEST(HydrodynamicsConfiguration, NamespaceMovesTheCurrentTopic)
{
  ConfiguredWorld world(Sphere("sphere", 0,
      std::string("<link_name>link</link_name>") + kDamping +
      "<namespace>tethys</namespace>"));
  ASSERT_TRUE(world.Run(100));
  EXPECT_EQ(math::Vector3d::Zero, world.velocity["sphere"]);

  transport::Node node;
  auto plain = node.Advertise<msgs::Vector3d>("/ocean_current");
  ASSERT_TRUE(SendCurrent("/model/tethys/ocean_current", {0, 0.5, 0}));
  EXPECT_FALSE(plain.HasConnections());
  ASSERT_TRUE(world.Run(3000));
  const math::Vector3d v = world.velocity["sphere"];
  EXPECT_NEAR(0.0, v.X(), kTol);
  EXPECT_NEAR(0.5, v.Y(), kTol);
}

/////////////////////////////////////////////////
/// A paused world is not pushed: the plugin adds nothing in a paused step
/// and 10 N, its damping against 0.5 m/s of water, in one that runs.
TEST(HydrodynamicsConfiguration, PausedWorldIsNotPushed)
{
  ConfiguredWorld world(Sphere("sphere", 0,
      std::string("<link_name>link</link_name>") + kDamping + kOwnCurrent));

  ASSERT_TRUE(world.fixture->Server()->RunOnce(true));
  EXPECT_EQ(math::Vector3d::Zero, world.force["sphere"]);

  ASSERT_TRUE(world.Run(1));
  EXPECT_LT((math::Vector3d(0, 10, 0) - world.force["sphere"]).Length(),
      1e-9);

  ASSERT_TRUE(world.fixture->Server()->RunOnce(true));
  EXPECT_EQ(math::Vector3d::Zero, world.force["sphere"]);
}

/////////////////////////////////////////////////
/// A reset starts the plugin again with the world: the body is back at rest
/// and its first step is the first step of a new world. The added mass
/// works on the change of velocity between two steps, so a plugin that
/// kept the velocity from before the reset would take the return to rest
/// for a deceleration of 500 m/s2 and kick the body.
TEST(HydrodynamicsConfiguration, AResetStartsFromRestAgain)
{
  ConfiguredWorld world(Sphere("sphere", 0,
      std::string("<link_name>link</link_name>") + kDamping + kOwnCurrent +
      "<xDotU>-5</xDotU><yDotV>-5</yDotV><zDotW>-5</zDotW>"));
  ASSERT_TRUE(world.Run(1));
  const math::Vector3d first = world.velocity["sphere"];
  // 10 N of damping on 10 kg for 1 ms.
  EXPECT_NEAR(0.001, first.Y(), 1e-6);

  ASSERT_TRUE(world.Run(4000));
  ASSERT_NEAR(0.5, world.velocity["sphere"].Y(), kTol);

  world.fixture->Server()->ResetAll();
  // The reset itself takes the server a run without a step.
  const auto server = world.fixture->Server();
  for (int i = 0; i < 5 && server->IterationCount() != 1u; ++i)
    ASSERT_TRUE(world.Run(1));
  ASSERT_EQ(1u, server->IterationCount());
  EXPECT_LT((math::Vector3d(0, 10, 0) - world.force["sphere"]).Length(),
      1e-9);
  EXPECT_LT((first - world.velocity["sphere"]).Length(), 1e-9);
}

/////////////////////////////////////////////////
/// A plugin looks up only the fields it names, and one the table does not
/// have is reported once and gives no current: the sphere is carried along
/// x by the table's current_x and not at all along y, and one that names
/// nothing the table has stays at rest.
TEST(HydrodynamicsConfiguration, AFieldTheTableLacksIsReported)
{
  const std::string plugin =
      std::string("<link_name>link</link_name>") + kDamping;
  ConfiguredWorld world(Table("current_table.csv") +
      Sphere("partly", 0, plugin +
          "<lookup_current_x>current_x</lookup_current_x>"
          "<lookup_current_y>tide_y</lookup_current_y>") +
      Sphere("lost", 5, plugin +
          "<lookup_current_z>tide_z</lookup_current_z>"));
  ASSERT_TRUE(world.Run(3000));

  EXPECT_EQ(1u, ServerLog().Count("could not find field tide_y"));
  EXPECT_EQ(1u, ServerLog().Count("could not find field tide_z"));
  const math::Vector3d v = world.velocity["partly"];
  EXPECT_NEAR(0.5, v.X(), kTol);
  EXPECT_NEAR(0.0, v.Y(), 1e-9);
  EXPECT_NEAR(0.0, v.Z(), 1e-9);
  EXPECT_EQ(math::Vector3d::Zero, world.velocity["lost"]);
}

/////////////////////////////////////////////////
/// A vehicle outside the table's volume finds no water there, which is
/// reported, and stays at rest; the one inside is carried.
TEST(HydrodynamicsConfiguration, OutsideTheTableTheWaterIsSlack)
{
  const std::string plugin =
      std::string("<link_name>link</link_name>") + kDamping +
      "<lookup_current_x>current_x</lookup_current_x>";
  // The table reaches 20 m from the origin.
  ConfiguredWorld world(Table("current_table.csv") +
      Sphere("inside", 0, plugin) + Sphere("outside", 100, plugin));
  ASSERT_TRUE(world.Run(3000));

  EXPECT_GT(ServerLog().Count("Failed to acquire value perhaps out of field"),
      0u);
  EXPECT_NEAR(0.5, world.velocity["inside"].X(), kTol);
  EXPECT_EQ(math::Vector3d::Zero, world.velocity["outside"]);
}

/////////////////////////////////////////////////
/// A table in latitude and longitude cannot be placed in a world without
/// <spherical_coordinates>: it is reported and the water is slack.
TEST(HydrodynamicsConfiguration, ATableTheWorldCannotPlaceIsReported)
{
  ConfiguredWorld world(Table("current_table.csv",
      "reference=\"spherical\"") +
      Sphere("sphere", 0, std::string("<link_name>link</link_name>") +
          kDamping + "<lookup_current_x>current_x</lookup_current_x>"));
  ASSERT_TRUE(world.Run(200));

  EXPECT_GT(ServerLog().Count("Coordinate conversion failed"), 0u);
  EXPECT_EQ(math::Vector3d::Zero, world.velocity["sphere"]);
}

/////////////////////////////////////////////////
/// A table that covers the second second of the run alone. A vehicle that
/// looks it up before it starts is told the time is out of the table and
/// gets no current. One spawned during that second is carried until the
/// table ends, which is reported once for each field it looks up, and then
/// slows down in slack water.
TEST(HydrodynamicsConfiguration, ATableGivesNoCurrentOutsideItsTime)
{
  const std::string plugin =
      std::string("<link_name>link</link_name>") + kDamping;
  ConfiguredWorld world(Table("current_table_brief.csv") +
      Sphere("early", 0, plugin +
          "<lookup_current_x>current_x</lookup_current_x>"));
  ASSERT_TRUE(world.Run(1100));
  EXPECT_EQ(1u, ServerLog().Count("Exceeded time stamp."));
  EXPECT_EQ(math::Vector3d::Zero, world.velocity["early"]);

  ASSERT_TRUE(world.Spawn(Sphere("timely", 5, plugin +
      "<lookup_current_x>current_x</lookup_current_x>"
      "<lookup_current_y>current_y</lookup_current_y>")));
  // To 1.9 s: carried for most of 0.8 s, 0.5 (1 - e^-1.6) = 0.4 m/s.
  ASSERT_TRUE(world.Run(800));
  EXPECT_EQ(0u, ServerLog().Count("Time exceeded"));
  EXPECT_GT(world.velocity["timely"].X(), 0.35);

  // To 5.9 s: eight time constants in slack water.
  ASSERT_TRUE(world.Run(4000));
  EXPECT_EQ(2u, ServerLog().Count("Time exceeded"));
  EXPECT_NEAR(0.0, world.velocity["timely"].Length(), kTol);
}
