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
// The thruster in a running world: the wrench it puts on the propeller link,
// what it tells the propeller joint, what it publishes, and what each SDF
// parameter changes. The ideas are those of gz-sim's own
// test/integration/thruster.cc, on the vendored plugin and its normalized
// mode. The scaling of a normalized command alone, without a world, is in
// normalized_cmd_test.cc.
#include <gtest/gtest.h>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/Utility.hh>

#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/transport/Node.hh>

#include <gz/sim/components/BatteryPowerLoad.hh>
#include <gz/sim/components/BatterySoC.hh>
#include <gz/sim/components/ExternalWorldWrenchCmd.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/World.hh>
#include <spdlog/sinks/base_sink.h>

using namespace gz;
using namespace sim;

namespace
{
/// \brief Density of the fluid the test propeller turns in, kg/m^3.
constexpr double kDensity{950.0};

/// \brief Diameter of the test propeller, m.
constexpr double kDiameter{0.25};

/// \brief Thrust coefficient of the test propeller.
constexpr double kCoefficient{0.005};

/// \brief Mass of the vehicle, body and propeller, kg.
constexpr double kMass{100.1};

/// \brief Step of the test world, s.
constexpr double kStep{0.001};

/// \brief The parameters that describe the test propeller, which most tests
/// start their plugin configuration with.
const char kPropeller[] = R"(
        <joint_name>propeller_joint</joint_name>
        <thrust_coefficient>0.005</thrust_coefficient>
        <fluid_density>950</fluid_density>
        <propeller_diameter>0.25</propeller_diameter>)";

/// \brief A thruster configuration for the test propeller.
/// \param[in] _more What a test adds to it.
/// \return The contents of the thruster's <plugin> element.
std::string Propeller(const std::string &_more = "")
{
  return kPropeller + _more;
}

/// \brief A topic of a thruster left to name its topics itself, on the test
/// vehicle.
/// \param[in] _name Last part of the topic, such as cmd_thrust.
/// \return The topic.
std::string JointTopic(const std::string &_name)
{
  return "/model/sub/joint/propeller_joint/" + _name;
}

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

/// \brief The propeller speed the thruster gives a thrust, by the relation
/// its documentation states:
/// omega = sqrt(thrust / (density * coefficient * diameter^4)), turning the
/// other way when thrust and coefficient differ in sign.
/// \param[in] _thrust Thrust, N.
/// \param[in] _coefficient Thrust coefficient.
/// \return Speed, rad/s.
double SpeedOf(double _thrust, double _coefficient = kCoefficient)
{
  const double speed = std::sqrt(std::abs(
      _thrust / (kDensity * _coefficient * std::pow(kDiameter, 4))));
  return _thrust * _coefficient > 0 ? speed : -speed;
}

/// \brief The thrust of a propeller speed, the same relation the other way.
/// \param[in] _speed Speed, rad/s.
/// \param[in] _coefficient Thrust coefficient.
/// \return Thrust, N.
double ThrustOf(double _speed, double _coefficient = kCoefficient)
{
  return _coefficient * std::pow(kDiameter, 4) * std::abs(_speed) * _speed *
      kDensity;
}

/// \brief The last value published on a topic.
class Feedback
{
  /// \brief Subscribe.
  /// \param[in] _topic Topic.
  public: explicit Feedback(const std::string &_topic)
  {
    this->node.Subscribe(_topic, &Feedback::OnMsg, this);
  }

  /// \brief The last value, if any came.
  /// \return The value.
  public: std::optional<double> Last()
  {
    const std::lock_guard<std::mutex> lock(this->mutex);
    return this->last;
  }

  /// \brief Handler.
  /// \param[in] _msg Message.
  private: void OnMsg(const msgs::Double &_msg)
  {
    const std::lock_guard<std::mutex> lock(this->mutex);
    this->last = _msg.data();
  }

  /// \brief Transport node.
  private: transport::Node node;

  /// \brief Guards the value.
  private: std::mutex mutex;

  /// \brief The value.
  private: std::optional<double> last;
};

/// \brief The test vehicle in a world of its own: a 100 kg body and a 0.1 kg
/// propeller on a revolute joint along the body's X, with no gravity and no
/// water, so the thruster is the only thing that pushes it. Each test gives
/// the thruster's configuration.
class Sub
{
  /// \brief Something a test does to the world before its first step.
  public: using Setup = std::function<void(EntityComponentManager &, Entity)>;

  /// \brief Load the world.
  /// \param[in] _thruster The contents of the thruster's <plugin> element.
  /// \param[in] _setup Called once with the vehicle's model entity before the
  /// first step.
  /// \param[in] _more More SDF for the vehicle, such as another plugin.
  /// \param[in] _pose Pose of the vehicle in the world.
  public: explicit Sub(const std::string &_thruster,
      const Setup &_setup = nullptr, const std::string &_more = "",
      const std::string &_pose = "0 0 0 0 0 0")
    : fixture(Config(_thruster, _more, _pose))
  {
    this->fixture.OnConfigure([this, _setup](const Entity &_world,
        const std::shared_ptr<const sdf::Element> &,
        EntityComponentManager &_ecm, EventManager &)
    {
      this->model = World(_world).ModelByName(_ecm, "sub");
      const Model sub(this->model);
      this->body = sub.LinkByName(_ecm, "body");
      this->propeller = sub.LinkByName(_ecm, "propeller");
      this->joint = sub.JointByName(_ecm, "propeller_joint");
      Link(this->body).EnableVelocityChecks(_ecm);
      Link(this->propeller).EnableVelocityChecks(_ecm);
      _ecm.CreateComponent(this->joint, components::JointVelocity());
      if (_setup)
        _setup(_ecm, this->model);
    });
    // The fixture is added after the world's own systems, so this runs
    // right after the thruster's PreUpdate: the wrench and the joint command
    // it added for this step are still pending. Physics clears both.
    this->fixture.OnPreUpdate([this](const UpdateInfo &,
        EntityComponentManager &_ecm)
    {
      if (this->edit)
      {
        this->edit(_ecm);
        this->edit = nullptr;
      }

      this->force = math::Vector3d::Zero;
      this->torque = math::Vector3d::Zero;
      const auto *wrench = _ecm.Component<components::ExternalWorldWrenchCmd>(
          this->propeller);
      if (nullptr != wrench)
      {
        this->force = msgs::Convert(wrench->Data().force());
        this->torque = msgs::Convert(wrench->Data().torque());
      }

      this->jointSpeedCmd.reset();
      const auto *cmd = _ecm.Component<components::JointVelocityCmd>(
          this->joint);
      if (nullptr != cmd && !cmd->Data().empty())
        this->jointSpeedCmd = cmd->Data().front();

      this->propellerLinearSpeed = Link(this->propeller).WorldLinearVelocity(
          _ecm).value_or(math::Vector3d::Zero).Length();
    });
    this->fixture.OnPostUpdate([this](const UpdateInfo &,
        const EntityComponentManager &_ecm)
    {
      this->pose = worldPose(this->model, _ecm);
      this->velocity = Link(this->body).WorldLinearVelocity(_ecm).value_or(
          math::Vector3d::Zero);
      this->propellerSpin = Link(this->propeller).WorldAngularVelocity(
          _ecm).value_or(math::Vector3d::Zero);
      const auto *turning = _ecm.Component<components::JointVelocity>(
          this->joint);
      if (nullptr != turning && !turning->Data().empty())
        this->jointSpeed = turning->Data().front();

      this->consumers.clear();
      _ecm.Each<components::BatteryPowerLoad>([this](const Entity &,
          const components::BatteryPowerLoad *_load)
      {
        this->consumers.push_back(_load->Data());
        return true;
      });
    });
    this->fixture.Finalize();
  }

  /// \brief Run some steps.
  /// \param[in] _steps Steps.
  /// \return True on success.
  public: bool Run(std::size_t _steps)
  {
    return this->fixture.Server()->Run(true, _steps, false);
  }

  /// \brief The velocity the body gains over some steps. gz-sim's physics
  /// leaves the pose and the velocity it reports for a link as they were on
  /// a step that moves the link less than a micrometre, so the vehicle is
  /// given 50 steps to pick up speed first. Call it under a steady thrust.
  /// \param[in] _steps Steps to measure over.
  /// \return The gain, m/s.
  public: math::Vector3d Gain(std::size_t _steps)
  {
    this->Run(50);
    const math::Vector3d before = this->velocity;
    this->Run(_steps);
    return this->velocity - before;
  }

  /// \brief Step until something holds. Commands and feedback travel on
  /// transport's threads, so the number of steps before one lands is not
  /// fixed. What the thruster does once it has landed is, and that is what
  /// the tests assert on.
  /// \param[in] _done What to wait for, checked after every step.
  /// \return Whether it came to hold within five seconds.
  public: bool RunUntil(const std::function<bool()> &_done)
  {
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (std::chrono::steady_clock::now() < deadline)
    {
      if (!this->Run(1))
        return false;
      if (_done())
        return true;
    }
    return false;
  }

  /// \brief Step until the thruster pushes with a force along the
  /// propeller joint's axis.
  /// \param[in] _thrust The thrust to wait for, N.
  /// \return Whether it came.
  public: bool RunUntilThrust(double _thrust)
  {
    return this->RunUntil([&]
    {
      return this->force.Equal(this->axis * _thrust, 1e-9);
    });
  }

  /// \brief Publish a number.
  /// \param[in] _topic Topic.
  /// \param[in] _value The number.
  /// \return Whether somebody listens on the topic and it was sent.
  public: bool Send(const std::string &_topic, double _value)
  {
    auto pub = this->Publisher<msgs::Double>(_topic);
    msgs::Double msg;
    msg.set_data(_value);
    return pub.HasConnections() && pub.Publish(msg);
  }

  /// \brief Publish a flag.
  /// \param[in] _topic Topic.
  /// \param[in] _value The flag.
  /// \return Whether somebody listens on the topic and it was sent.
  public: bool SendFlag(const std::string &_topic, bool _value)
  {
    auto pub = this->Publisher<msgs::Boolean>(_topic);
    msgs::Boolean msg;
    msg.set_data(_value);
    return pub.HasConnections() && pub.Publish(msg);
  }

  /// \brief Whether anything in this process listens on a topic. The thruster
  /// subscribes while the world loads, so this needs no wait.
  /// \param[in] _topic Topic.
  /// \return True if so.
  public: bool Listens(const std::string &_topic)
  {
    return this->Publisher<msgs::Double>(_topic).HasConnections();
  }

  /// \brief A publisher on a topic, made on first use and kept.
  /// \param[in] _topic Topic.
  /// \return The publisher.
  private: template<typename T>
  transport::Node::Publisher &Publisher(const std::string &_topic)
  {
    auto it = this->publishers.find(_topic);
    if (it == this->publishers.end())
      it = this->publishers.emplace(_topic, this->node.Advertise<T>(_topic))
          .first;
    return it->second;
  }

  /// \brief The server configuration of the world.
  /// \param[in] _thruster The contents of the thruster's <plugin> element.
  /// \param[in] _more More SDF for the vehicle.
  /// \param[in] _pose Pose of the vehicle in the world.
  /// \return The configuration.
  private: static ServerConfig Config(const std::string &_thruster,
      const std::string &_more, const std::string &_pose)
  {
    gLog->Clear();
    ServerConfig config;
    config.SetSdfString(R"(<?xml version="1.0"?>
<sdf version="1.9">
  <world name="thruster">
    <gravity>0 0 0</gravity>
    <physics name="fast" type="dart">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system"
            name="gz::sim::systems::Physics"/>
    <model name="sub">
      <pose>)" + _pose + R"(</pose>
      <link name="body">
        <inertial>
          <mass>100</mass>
          <inertia>
            <ixx>1.125</ixx><iyy>33.89</iyy><izz>33.89</izz>
            <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
          </inertia>
        </inertial>
      </link>
      <link name="propeller">
        <pose>-1.05 0 0 0 0 0</pose>
        <inertial>
          <mass>0.1</mass>
          <inertia>
            <ixx>0.000354167</ixx><iyy>0.000021667</iyy><izz>0.000334167</izz>
            <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
          </inertia>
        </inertial>
      </link>
      <joint name="propeller_joint" type="revolute">
        <parent>body</parent>
        <child>propeller</child>
        <axis>
          <xyz>1 0 0</xyz>
          <limit>
            <lower>-1e+12</lower>
            <upper>1e+12</upper>
            <effort>1e6</effort>
            <velocity>1e6</velocity>
          </limit>
        </axis>
      </joint>
      <plugin filename="gz-maritime-thruster-system"
              name="gz::sim::maritime::Thruster">)" + _thruster + R"(
      </plugin>)" + _more + R"(
    </model>
  </world>
</sdf>)");
    return config;
  }

  /// \brief The fixture.
  public: TestFixture fixture;

  /// \brief The propeller joint's axis in the world. The vehicle does not
  /// turn in these tests, so a test that poses the vehicle sets it once.
  public: math::Vector3d axis{math::Vector3d::UnitX};

  /// \brief Force on the propeller link pending in the last step, N.
  public: math::Vector3d force;

  /// \brief Torque on the propeller link pending in the last step, N m.
  public: math::Vector3d torque;

  /// \brief Speed commanded to the propeller joint in the last step, rad/s,
  /// if any was.
  public: std::optional<double> jointSpeedCmd;

  /// \brief Speed of the propeller link through the world as the thruster
  /// read it in the last step, m/s.
  public: double propellerLinearSpeed{0.0};

  /// \brief Pose of the vehicle after the last step.
  public: math::Pose3d pose;

  /// \brief Velocity of the body after the last step, m/s.
  public: math::Vector3d velocity;

  /// \brief Angular velocity of the propeller after the last step, rad/s.
  public: math::Vector3d propellerSpin;

  /// \brief Speed of the propeller joint after the last step, rad/s.
  public: double jointSpeed{0.0};

  /// \brief Every power load there is on a battery after the last step.
  public: std::vector<components::BatteryPowerLoadInfo> consumers;

  /// \brief Something to do to the world in the next step, once.
  public: std::function<void(EntityComponentManager &)> edit;

  /// \brief The vehicle.
  public: Entity model{kNullEntity};

  /// \brief Its body link.
  private: Entity body{kNullEntity};

  /// \brief Its propeller link.
  private: Entity propeller{kNullEntity};

  /// \brief Its propeller joint.
  private: Entity joint{kNullEntity};

  /// \brief Transport node.
  private: transport::Node node;

  /// \brief The publishers, by topic.
  private: std::map<std::string, transport::Node::Publisher> publishers;
};

/// \brief A battery as the thruster looks for one: an entity with a name and
/// a state of charge, a child of the vehicle.
/// \param[in] _ecm Entity component manager.
/// \param[in] _model The vehicle.
/// \param[in] _name The battery's name.
/// \return The battery.
Entity MakeBattery(EntityComponentManager &_ecm, Entity _model,
    const std::string &_name)
{
  const Entity battery = _ecm.CreateEntity();
  _ecm.CreateComponent(battery, components::Name(_name));
  _ecm.CreateComponent(battery, components::BatterySoC(1.0));
  _ecm.SetParentEntity(battery, _model);
  return battery;
}
}  // namespace

/////////////////////////////////////////////////
/// The default mode: a force in newtons on the joint's cmd_thrust topic is the
/// force on the propeller link, along the joint axis, and the vehicle
/// accelerates by it.
TEST(Thruster, ForceCommandPushesAlongTheJointAxis)
{
  Sub sub(Propeller(R"(
        <max_thrust_cmd>300</max_thrust_cmd>
        <min_thrust_cmd>-200</min_thrust_cmd>)"));

  // Nothing is commanded yet, so nothing pushes and nothing moves.
  ASSERT_TRUE(sub.Run(50));
  EXPECT_EQ(math::Vector3d::Zero, sub.force);
  EXPECT_EQ(math::Pose3d::Zero, sub.pose);
  EXPECT_EQ(math::Vector3d::Zero, sub.propellerSpin);

  const std::string topic = JointTopic("cmd_thrust");
  ASSERT_TRUE(sub.Send(topic, 120.0));
  ASSERT_TRUE(sub.RunUntilThrust(120.0));
  EXPECT_EQ(math::Vector3d(120, 0, 0), sub.force);

  // The command latches: the same force every step, and F = m a.
  const math::Vector3d gained = sub.Gain(200);
  EXPECT_EQ(math::Vector3d(120, 0, 0), sub.force);
  EXPECT_NEAR(120.0 / kMass * 200 * kStep, gained.X(), 1e-6);
  EXPECT_NEAR(0.0, gained.Y(), 1e-9);
  EXPECT_NEAR(0.0, gained.Z(), 1e-9);

  // Astern.
  ASSERT_TRUE(sub.Send(topic, -80.0));
  ASSERT_TRUE(sub.RunUntilThrust(-80.0));
  EXPECT_EQ(math::Vector3d(-80, 0, 0), sub.force);
}

/////////////////////////////////////////////////
/// The force follows the joint axis as the vehicle is posed: a vehicle that
/// points along the world's Y is pushed along Y.
TEST(Thruster, ForceFollowsTheVehiclesHeading)
{
  Sub sub(Propeller(), nullptr, "", "0 0 0 0 0 1.5707963267948966");
  sub.axis = math::Vector3d::UnitY;

  ASSERT_TRUE(sub.Send(JointTopic("cmd_thrust"), 50.0));
  ASSERT_TRUE(sub.RunUntilThrust(50.0));
  EXPECT_NEAR(0.0, sub.force.X(), 1e-9);
  EXPECT_NEAR(50.0, sub.force.Y(), 1e-9);
  EXPECT_NEAR(0.0, sub.force.Z(), 1e-9);

  const math::Vector3d gained = sub.Gain(100);
  EXPECT_NEAR(0.0, gained.X(), 1e-6);
  EXPECT_NEAR(50.0 / kMass * 100 * kStep, gained.Y(), 1e-6);
}

/////////////////////////////////////////////////
/// Without <velocity_control> a PID controller turns the propeller with a
/// torque about the joint axis, up to the speed the thrust stands for, and the
/// thruster publishes the speed the propeller has.
TEST(Thruster, PidTurnsThePropellerAtTheSpeedOfTheThrust)
{
  Sub sub(Propeller());
  Feedback speed(JointTopic("ang_vel"));

  ASSERT_TRUE(sub.Send(JointTopic("cmd_thrust"), 300.0));
  ASSERT_TRUE(sub.RunUntilThrust(300.0));

  // The propeller stands still, so the controller pushes it the way it has
  // to turn, with a torque about the joint axis only, and commands no speed.
  EXPECT_GT(sub.torque.X(), 0.0);
  EXPECT_DOUBLE_EQ(0.0, sub.torque.Y());
  EXPECT_DOUBLE_EQ(0.0, sub.torque.Z());
  EXPECT_FALSE(sub.jointSpeedCmd.has_value());

  // The controller leaves errors under 0.1 rad/s alone.
  const double expected = SpeedOf(300.0);
  ASSERT_TRUE(sub.Run(200));
  EXPECT_NEAR(expected, sub.propellerSpin.X(), 0.1 + 1e-6);
  EXPECT_NEAR(0.0, sub.propellerSpin.Y(), 1e-6);
  EXPECT_NEAR(0.0, sub.propellerSpin.Z(), 1e-6);
  EXPECT_DOUBLE_EQ(0.0, sub.torque.X()) << "settled, so no more torque";

  EXPECT_TRUE(sub.RunUntil([&]
  {
    return std::abs(speed.Last().value_or(0.0) - expected) < 0.1 + 1e-6;
  })) << "ang_vel should carry the propeller's speed";
}

/////////////////////////////////////////////////
/// Each PID gain is read: with the proportional gain at zero the propeller
/// stands still, and the integral or the derivative gain alone turn it.
TEST(Thruster, EachPidGainActsOnThePropeller)
{
  const std::string topic = JointTopic("cmd_thrust");
  {
    Sub sub(Propeller("<p_gain>0</p_gain>"));
    ASSERT_TRUE(sub.Send(topic, 300.0));
    ASSERT_TRUE(sub.RunUntilThrust(300.0));
    ASSERT_TRUE(sub.Run(100));
    EXPECT_DOUBLE_EQ(0.0, sub.propellerSpin.X());
  }
  {
    Sub sub(Propeller("<p_gain>0</p_gain><i_gain>1</i_gain>"));
    ASSERT_TRUE(sub.Send(topic, 300.0));
    ASSERT_TRUE(sub.RunUntilThrust(300.0));
    ASSERT_TRUE(sub.Run(100));
    EXPECT_GT(sub.propellerSpin.X(), 1.0) << "<i_gain> should turn it";
  }
  {
    Sub sub(Propeller("<p_gain>0</p_gain><d_gain>1e-6</d_gain>"));
    ASSERT_TRUE(sub.Send(topic, 300.0));
    ASSERT_TRUE(sub.RunUntilThrust(300.0));
    ASSERT_TRUE(sub.Run(100));
    EXPECT_GT(sub.propellerSpin.X(), 0.1) << "<d_gain> should turn it";
  }
}

/////////////////////////////////////////////////
/// With <velocity_control> the thruster commands the joint's speed instead of
/// applying a torque, and publishes the speed it commands.
TEST(Thruster, VelocityControlCommandsTheJointSpeed)
{
  Sub sub(Propeller("<velocity_control>true</velocity_control>"));
  Feedback speed(JointTopic("ang_vel"));

  ASSERT_TRUE(sub.Send(JointTopic("cmd_thrust"), 300.0));
  ASSERT_TRUE(sub.RunUntilThrust(300.0));

  const double expected = SpeedOf(300.0);
  ASSERT_TRUE(sub.jointSpeedCmd.has_value());
  EXPECT_DOUBLE_EQ(expected, *sub.jointSpeedCmd);
  EXPECT_EQ(math::Vector3d::Zero, sub.torque);

  ASSERT_TRUE(sub.Run(50));
  EXPECT_NEAR(expected, sub.jointSpeed, 1e-6);
  EXPECT_TRUE(sub.RunUntil([&]
  {
    return speed.Last().has_value() && *speed.Last() == expected;
  })) << "ang_vel should carry the commanded speed";
}

/////////////////////////////////////////////////
/// A negative thrust coefficient is a propeller of the other hand: the same
/// thrust, turning the other way.
TEST(Thruster, NegativeCoefficientTurnsThePropellerTheOtherWay)
{
  Sub sub(R"(
        <joint_name>propeller_joint</joint_name>
        <thrust_coefficient>-0.005</thrust_coefficient>
        <fluid_density>950</fluid_density>
        <propeller_diameter>0.25</propeller_diameter>
        <velocity_control>true</velocity_control>)");

  ASSERT_TRUE(sub.Send(JointTopic("cmd_thrust"), 300.0));
  ASSERT_TRUE(sub.RunUntilThrust(300.0));
  ASSERT_TRUE(sub.jointSpeedCmd.has_value());
  EXPECT_DOUBLE_EQ(-SpeedOf(300.0), *sub.jointSpeedCmd);
  EXPECT_DOUBLE_EQ(SpeedOf(300.0, -kCoefficient), *sub.jointSpeedCmd);
}

/////////////////////////////////////////////////
/// A force command outside <min_thrust_cmd> and <max_thrust_cmd> is clamped
/// to them. An explicit <use_angvel_cmd>false is the default mode.
TEST(Thruster, ForceCommandIsClampedToTheLimits)
{
  Sub sub(Propeller(R"(
        <use_angvel_cmd>false</use_angvel_cmd>
        <max_thrust_cmd>300</max_thrust_cmd>
        <min_thrust_cmd>-200</min_thrust_cmd>)"));

  const std::string topic = JointTopic("cmd_thrust");
  EXPECT_FALSE(sub.Listens(JointTopic("cmd_vel")));
  ASSERT_TRUE(sub.Send(topic, 1e4));
  EXPECT_TRUE(sub.RunUntilThrust(300.0));
  ASSERT_TRUE(sub.Send(topic, -1e4));
  EXPECT_TRUE(sub.RunUntilThrust(-200.0));
}

/////////////////////////////////////////////////
/// Limits the wrong way round are refused with an error, and the thruster
/// keeps its default limits of 1000 N each way.
TEST(Thruster, LimitsInTheWrongOrderAreRefused)
{
  Sub sub(Propeller(R"(
        <max_thrust_cmd>100</max_thrust_cmd>
        <min_thrust_cmd>200</min_thrust_cmd>)"));
  EXPECT_EQ(1u, gLog->Count(
      "<max_thrust_cmd> must be greater than or equal to <min_thrust_cmd>"));

  const std::string topic = JointTopic("cmd_thrust");
  ASSERT_TRUE(sub.Send(topic, 150.0));
  EXPECT_TRUE(sub.RunUntilThrust(150.0)) << "150 N is outside the bad limits";
  ASSERT_TRUE(sub.Send(topic, 1e4));
  EXPECT_TRUE(sub.RunUntilThrust(1000.0));
  ASSERT_TRUE(sub.Send(topic, -1e4));
  EXPECT_TRUE(sub.RunUntilThrust(-1000.0));
}

/////////////////////////////////////////////////
/// With <use_angvel_cmd> the command is the propeller's speed on cmd_vel, the
/// thrust follows from it, and the thruster publishes that thrust on force.
TEST(Thruster, SpeedCommandGivesTheThrustOfThatSpeed)
{
  Sub sub(Propeller(R"(
        <use_angvel_cmd>true</use_angvel_cmd>
        <velocity_control>true</velocity_control>
        <max_thrust_cmd>150</max_thrust_cmd>
        <min_thrust_cmd>-100</min_thrust_cmd>)"));
  Feedback thrust(JointTopic("force"));

  const std::string topic = JointTopic("cmd_vel");
  EXPECT_FALSE(sub.Listens(JointTopic("cmd_thrust")));

  ASSERT_TRUE(sub.Send(topic, 80.0));
  ASSERT_TRUE(sub.RunUntilThrust(ThrustOf(80.0)));
  EXPECT_GT(sub.force.X(), 100.0) << "80 rad/s is some 119 N";
  ASSERT_TRUE(sub.jointSpeedCmd.has_value());
  EXPECT_NEAR(80.0, *sub.jointSpeedCmd, 1e-9);
  EXPECT_TRUE(sub.RunUntil([&]
  {
    return std::abs(thrust.Last().value_or(0.0) - ThrustOf(80.0)) < 1e-9;
  })) << "force should carry the thrust";

  // Astern.
  ASSERT_TRUE(sub.Send(topic, -50.0));
  ASSERT_TRUE(sub.RunUntilThrust(ThrustOf(-50.0)));
  EXPECT_LT(sub.force.X(), 0.0);
  ASSERT_TRUE(sub.jointSpeedCmd.has_value());
  EXPECT_NEAR(-50.0, *sub.jointSpeedCmd, 1e-9);

  // In this mode the limits are speeds, in rad/s.
  ASSERT_TRUE(sub.Send(topic, 1e4));
  EXPECT_TRUE(sub.RunUntilThrust(ThrustOf(150.0)));
  ASSERT_TRUE(sub.Send(topic, -1e4));
  EXPECT_TRUE(sub.RunUntilThrust(ThrustOf(-100.0)));
}

/////////////////////////////////////////////////
/// <namespace> replaces the model's name in the topics the thruster names
/// itself.
TEST(Thruster, NamespaceReplacesTheModelNameInTheTopics)
{
  Sub sub(Propeller("<namespace>fleet/a</namespace>"));

  EXPECT_FALSE(sub.Listens(JointTopic("cmd_thrust")));
  ASSERT_TRUE(sub.Send(
      "/model/fleet/a/joint/propeller_joint/cmd_thrust", 40.0));
  EXPECT_TRUE(sub.RunUntilThrust(40.0));
}

/////////////////////////////////////////////////
/// With a <topic> the thruster listens on {namespace}/{topic} and publishes
/// the propeller's speed on {namespace}/{topic}/ang_vel.
TEST(Thruster, CustomTopicCarriesForceCommands)
{
  Sub sub(Propeller(R"(
        <namespace>boat</namespace>
        <topic>motor_port/cmd</topic>
        <velocity_control>true</velocity_control>)"));
  Feedback speed("/boat/motor_port/cmd/ang_vel");

  EXPECT_FALSE(sub.Listens(JointTopic("cmd_thrust")));
  EXPECT_FALSE(sub.Listens("/model/boat/joint/propeller_joint/cmd_thrust"));
  ASSERT_TRUE(sub.Send("/boat/motor_port/cmd", 75.0));
  ASSERT_TRUE(sub.RunUntilThrust(75.0));
  EXPECT_TRUE(sub.RunUntil([&]
  {
    return speed.Last().has_value() && *speed.Last() == SpeedOf(75.0);
  }));
}

/////////////////////////////////////////////////
/// A <topic> in angular velocity mode takes speeds, and the thrust is
/// published on {namespace}/{topic}/force.
TEST(Thruster, CustomTopicCarriesSpeedCommands)
{
  Sub sub(Propeller(R"(
        <namespace>boat</namespace>
        <topic>motor_port/cmd</topic>
        <use_angvel_cmd>true</use_angvel_cmd>
        <velocity_control>true</velocity_control>)"));
  Feedback thrust("/boat/motor_port/cmd/force");

  ASSERT_TRUE(sub.Send("/boat/motor_port/cmd", -60.0));
  ASSERT_TRUE(sub.RunUntilThrust(ThrustOf(-60.0)));
  ASSERT_TRUE(sub.jointSpeedCmd.has_value());
  EXPECT_NEAR(-60.0, *sub.jointSpeedCmd, 1e-9);
  EXPECT_TRUE(sub.RunUntil([&]
  {
    return std::abs(thrust.Last().value_or(0.0) - ThrustOf(-60.0)) < 1e-9;
  }));
}

/////////////////////////////////////////////////
/// Normalized mode in a running world: the command is a fraction of full
/// thrust on cmd_normalized, each direction scaled onto its own limit.
TEST(Thruster, NormalizedCommandScalesOntoTheLimits)
{
  Sub sub(Propeller(R"(
        <use_normalized_cmd>true</use_normalized_cmd>
        <velocity_control>true</velocity_control>
        <max_thrust_cmd>51.5</max_thrust_cmd>
        <min_thrust_cmd>-40.2</min_thrust_cmd>)"));
  Feedback speed(JointTopic("ang_vel"));
  EXPECT_EQ(0u, gLog->Count("Normalized command mode expects"));

  const std::string topic = JointTopic("cmd_normalized");
  EXPECT_FALSE(sub.Listens(JointTopic("cmd_thrust")));

  ASSERT_TRUE(sub.Send(topic, 1.0));
  EXPECT_TRUE(sub.RunUntilThrust(51.5));
  ASSERT_TRUE(sub.Send(topic, -1.0));
  EXPECT_TRUE(sub.RunUntilThrust(-40.2));
  ASSERT_TRUE(sub.Send(topic, 0.5));
  EXPECT_TRUE(sub.RunUntilThrust(0.5 * 51.5));
  ASSERT_TRUE(sub.Send(topic, -0.5));
  EXPECT_TRUE(sub.RunUntilThrust(0.5 * -40.2));
  ASSERT_TRUE(sub.Send(topic, 7.0));
  EXPECT_TRUE(sub.RunUntilThrust(51.5));
  ASSERT_TRUE(sub.Send(topic, 0.0));
  EXPECT_TRUE(sub.RunUntilThrust(0.0));

  // Feedback is the propeller's speed, as in the default mode.
  ASSERT_TRUE(sub.Send(topic, 1.0));
  ASSERT_TRUE(sub.RunUntilThrust(51.5));
  EXPECT_TRUE(sub.RunUntil([&]
  {
    return speed.Last().has_value() && *speed.Last() == SpeedOf(51.5);
  }));
}

/////////////////////////////////////////////////
/// Normalized mode wins over angular velocity mode when a model sets both,
/// with a warning.
TEST(Thruster, NormalizedModeWinsOverSpeedMode)
{
  Sub sub(Propeller(R"(
        <use_normalized_cmd>true</use_normalized_cmd>
        <use_angvel_cmd>true</use_angvel_cmd>
        <max_thrust_cmd>60</max_thrust_cmd>
        <min_thrust_cmd>-30</min_thrust_cmd>)"));
  EXPECT_EQ(1u, gLog->Count(
      "Both [use_normalized_cmd] and [use_angvel_cmd] are set"));

  EXPECT_FALSE(sub.Listens(JointTopic("cmd_vel")));
  ASSERT_TRUE(sub.Send(JointTopic("cmd_normalized"), -1.0));
  EXPECT_TRUE(sub.RunUntilThrust(-30.0));
}

/////////////////////////////////////////////////
/// Normalized mode reads the limits as ahead and astern. A range that does
/// not straddle zero is warned about, since the vehicle cannot back down, and
/// the scaling stays what it says: -1 is <min_thrust_cmd>.
TEST(Thruster, NormalizedRangeThatDoesNotStraddleZeroIsWarnedAbout)
{
  Sub sub(Propeller(R"(
        <use_normalized_cmd>true</use_normalized_cmd>
        <max_thrust_cmd>80</max_thrust_cmd>
        <min_thrust_cmd>0</min_thrust_cmd>)"));
  EXPECT_EQ(1u, gLog->Count(
      "Normalized command mode expects a thrust range that straddles zero"));

  const std::string topic = JointTopic("cmd_normalized");
  ASSERT_TRUE(sub.Send(topic, 1.0));
  EXPECT_TRUE(sub.RunUntilThrust(80.0));
  ASSERT_TRUE(sub.Send(topic, -1.0));
  EXPECT_TRUE(sub.RunUntilThrust(0.0));
}

/////////////////////////////////////////////////
/// Under the <deadband> the thruster neither pushes nor turns, until the
/// deadband is turned off on enable_deadband.
TEST(Thruster, DeadbandSilencesSmallCommands)
{
  Sub sub(Propeller(R"(
        <velocity_control>true</velocity_control>
        <deadband>50</deadband>)"));

  const std::string topic = JointTopic("cmd_thrust");
  const std::string enable = JointTopic("enable_deadband");

  // Above the deadband.
  ASSERT_TRUE(sub.Send(topic, 100.0));
  ASSERT_TRUE(sub.RunUntilThrust(100.0));
  ASSERT_TRUE(sub.jointSpeedCmd.has_value());
  EXPECT_DOUBLE_EQ(SpeedOf(100.0), *sub.jointSpeedCmd);

  // Below it, ahead and astern: the push stops, and so does the propeller.
  ASSERT_TRUE(sub.Send(topic, 25.0));
  ASSERT_TRUE(sub.RunUntilThrust(0.0));
  ASSERT_TRUE(sub.jointSpeedCmd.has_value());
  EXPECT_DOUBLE_EQ(0.0, *sub.jointSpeedCmd);

  // With the deadband off the command still held goes through.
  ASSERT_TRUE(sub.SendFlag(enable, false));
  ASSERT_TRUE(sub.RunUntilThrust(25.0));
  ASSERT_TRUE(sub.jointSpeedCmd.has_value());
  EXPECT_DOUBLE_EQ(SpeedOf(25.0), *sub.jointSpeedCmd);
  ASSERT_TRUE(sub.Send(topic, -25.0));
  ASSERT_TRUE(sub.RunUntilThrust(-25.0));

  // And on again.
  ASSERT_TRUE(sub.SendFlag(enable, true));
  ASSERT_TRUE(sub.RunUntilThrust(0.0));
  ASSERT_TRUE(sub.Send(topic, -100.0));
  EXPECT_TRUE(sub.RunUntilThrust(-100.0));
}

/////////////////////////////////////////////////
/// With a <topic>, the deadband is switched on {namespace}/{topic}
/// /enable_deadband. A thruster with no <deadband> has none until it is
/// switched on, and then it is zero wide, so nothing is silenced.
TEST(Thruster, DeadbandTopicFollowsTheCustomTopic)
{
  Sub sub(Propeller(R"(
        <namespace>boat</namespace>
        <topic>motor/cmd</topic>
        <deadband>10</deadband>)"));

  EXPECT_FALSE(sub.Listens("/model/boat/joint/propeller_joint/cmd_thrust"));
  ASSERT_TRUE(sub.Send("/boat/motor/cmd", 20.0));
  ASSERT_TRUE(sub.RunUntilThrust(20.0));
  ASSERT_TRUE(sub.Send("/boat/motor/cmd", 5.0));
  ASSERT_TRUE(sub.RunUntilThrust(0.0));
  ASSERT_TRUE(sub.SendFlag("/boat/motor/cmd/enable_deadband", false));
  EXPECT_TRUE(sub.RunUntilThrust(5.0));
}

/////////////////////////////////////////////////
/// Without <thrust_coefficient> the thruster works the coefficient out from
/// the open water diagram's constants: Kt = alpha_1 + alpha_2 * J, where
/// J = (1 - wake_fraction) * speed through the water / (omega * diameter).
/// The thrust stays what was commanded and the propeller's speed follows.
TEST(Thruster, CoefficientComesFromTheOpenWaterConstants)
{
  const double alpha1{0.005};
  const double alpha2{-0.05};
  const double wake{0.5};
  Sub sub(R"(
        <joint_name>propeller_joint</joint_name>
        <fluid_density>950</fluid_density>
        <propeller_diameter>0.25</propeller_diameter>
        <velocity_control>true</velocity_control>
        <alpha_1>0.005</alpha_1>
        <alpha_2>-0.05</alpha_2>
        <wake_fraction>0.5</wake_fraction>)");
  EXPECT_EQ(0u, gLog->Count("value will be ignored"));

  ASSERT_TRUE(sub.Send(JointTopic("cmd_thrust"), 300.0));
  ASSERT_TRUE(sub.RunUntilThrust(300.0));

  // The vehicle still stands, so J is zero and Kt is alpha_1.
  ASSERT_TRUE(sub.Run(1));
  ASSERT_TRUE(sub.jointSpeedCmd.has_value());
  const double first = *sub.jointSpeedCmd;
  EXPECT_NEAR(SpeedOf(300.0, alpha1), first, 1e-9);

  // From then on each step's speed follows from the one before it.
  for (int i = 0; i < 300; ++i)
  {
    const double advance = (1 - wake) * sub.propellerLinearSpeed /
        (*sub.jointSpeedCmd * kDiameter);
    const double expected = SpeedOf(300.0, alpha1 + alpha2 * advance);
    ASSERT_TRUE(sub.Run(1));
    ASSERT_TRUE(sub.jointSpeedCmd.has_value());
    ASSERT_NEAR(expected, *sub.jointSpeedCmd, 1e-9) << "step " << i;
    ASSERT_EQ(math::Vector3d(300, 0, 0), sub.force);
  }

  // A propeller moving through the water loses coefficient, so the same
  // thrust takes more speed.
  EXPECT_GT(*sub.jointSpeedCmd, first * 1.01);
}

/////////////////////////////////////////////////
/// A <thrust_coefficient> wins over the open water constants, with a warning
/// for each constant given.
TEST(Thruster, GivenCoefficientWinsOverTheOpenWaterConstants)
{
  Sub sub(Propeller(R"(
        <velocity_control>true</velocity_control>
        <alpha_1>0.02</alpha_1>
        <alpha_2>-0.05</alpha_2>)"));
  EXPECT_EQ(2u, gLog->Count("value will be ignored as a [thrust_coefficient]"));

  ASSERT_TRUE(sub.Send(JointTopic("cmd_thrust"), 300.0));
  ASSERT_TRUE(sub.RunUntilThrust(300.0));
  ASSERT_TRUE(sub.Run(200));
  ASSERT_TRUE(sub.jointSpeedCmd.has_value());
  EXPECT_DOUBLE_EQ(SpeedOf(300.0), *sub.jointSpeedCmd);
}

/////////////////////////////////////////////////
/// A paused world is not pushed: the thruster adds nothing in a paused step
/// and picks the command up again when the world runs.
TEST(Thruster, PausedWorldIsNotPushed)
{
  Sub sub(Propeller());

  ASSERT_TRUE(sub.Send(JointTopic("cmd_thrust"), 90.0));
  ASSERT_TRUE(sub.RunUntilThrust(90.0));

  ASSERT_TRUE(sub.fixture.Server()->RunOnce(true));
  EXPECT_EQ(math::Vector3d::Zero, sub.force);

  ASSERT_TRUE(sub.Run(1));
  EXPECT_EQ(math::Vector3d(90, 0, 0), sub.force);
}

/////////////////////////////////////////////////
/// A thruster without <joint_name> says so and does nothing: it listens to no
/// command and pushes nothing.
TEST(Thruster, MissingJointNameIsRefused)
{
  Sub sub("<thrust_coefficient>0.005</thrust_coefficient>");
  EXPECT_EQ(1u, gLog->Count("Missing <joint_name>. Plugin won't be"));

  EXPECT_FALSE(sub.Listens(JointTopic("cmd_thrust")));
  ASSERT_TRUE(sub.Run(10));
  EXPECT_EQ(math::Vector3d::Zero, sub.force);
}

/////////////////////////////////////////////////
/// So does a thruster whose joint is not in its model.
TEST(Thruster, UnknownJointIsRefused)
{
  Sub sub("<joint_name>rudder_joint</joint_name>");
  EXPECT_EQ(1u, gLog->Count(
      "Failed to find joint [rudder_joint] in model [sub]"));

  EXPECT_FALSE(sub.Listens("/model/sub/joint/rudder_joint/cmd_thrust"));
  ASSERT_TRUE(sub.Run(10));
  EXPECT_EQ(math::Vector3d::Zero, sub.force);
}

/////////////////////////////////////////////////
/// A <power_load> with a <battery_name> puts that load on the battery of that
/// name, once.
TEST(Thruster, PowerLoadIsPutOnTheNamedBattery)
{
  Entity battery{kNullEntity};
  Sub sub(Propeller(R"(
        <power_load>28.8</power_load>
        <battery_name>main</battery_name>)"),
      [&](EntityComponentManager &_ecm, Entity _model)
      {
        MakeBattery(_ecm, _model, "spare");
        battery = MakeBattery(_ecm, _model, "main");
      });
  ASSERT_NE(kNullEntity, battery);

  ASSERT_TRUE(sub.Run(20));
  ASSERT_EQ(1u, sub.consumers.size());
  EXPECT_EQ(battery, sub.consumers.front().batteryId);
  EXPECT_DOUBLE_EQ(28.8, sub.consumers.front().batteryPowerLoad);
  EXPECT_EQ(0u, gLog->Count("Can't assign battery consumption"));
  EXPECT_EQ(0u, gLog->Count("More than one battery found"));
}

/////////////////////////////////////////////////
/// The load reaches a real battery: the linear battery plugin drains by the
/// thruster's load alone, and the thruster stops pushing once it is flat.
TEST(Thruster, DrainsItsBatteryAndStopsWhenItIsFlat)
{
  // A battery with nothing to feed but what consumers put on it.
  const std::string battery = R"(
      <plugin filename="gz-sim-linearbatteryplugin-system"
              name="gz::sim::systems::LinearBatteryPlugin">
        <battery_name>main</battery_name>
        <voltage>14.4</voltage>
        <open_circuit_voltage_constant_coef>14.4
        </open_circuit_voltage_constant_coef>
        <initial_charge>0.00002</initial_charge>
        <capacity>400</capacity>
        <resistance>0.003</resistance>
        <smooth_current_tau>0.001</smooth_current_tau>
        <power_load>0</power_load>
        <start_draining>true</start_draining>
        <fix_issue_225>true</fix_issue_225>
      </plugin>)";

  const std::string topic = JointTopic("cmd_thrust");
  {
    // Without a load on it the battery keeps its charge and the thruster
    // keeps pushing.
    Sub sub(Propeller(), nullptr, battery);
    ASSERT_TRUE(sub.Send(topic, 60.0));
    ASSERT_TRUE(sub.RunUntilThrust(60.0));
    ASSERT_TRUE(sub.Run(1000));
    EXPECT_TRUE(sub.consumers.empty());
    EXPECT_EQ(math::Vector3d(60, 0, 0), sub.force);
  }
  {
    Sub sub(Propeller(R"(
        <power_load>28.8</power_load>
        <battery_name>main</battery_name>)"), nullptr, battery);
    ASSERT_TRUE(sub.Send(topic, 60.0));
    ASSERT_TRUE(sub.RunUntilThrust(60.0));
    ASSERT_EQ(1u, sub.consumers.size());

    // 0.00002 Ah at 2 A lasts 36 ms.
    ASSERT_TRUE(sub.Run(1000));
    EXPECT_EQ(math::Vector3d::Zero, sub.force)
        << "a flat battery should stop the thruster";
    const double coasting = sub.velocity.X();
    EXPECT_GT(coasting, 0.0);
    ASSERT_TRUE(sub.Run(100));
    EXPECT_DOUBLE_EQ(coasting, sub.velocity.X());
  }
}

/////////////////////////////////////////////////
/// The thruster stops when a battery of its model is flat and pushes again,
/// with the command it held, once the battery has charge.
TEST(Thruster, FlatBatteryStopsItAndChargeBringsItBack)
{
  Entity battery{kNullEntity};
  Sub sub(Propeller(),
      [&](EntityComponentManager &_ecm, Entity _model)
      {
        battery = MakeBattery(_ecm, _model, "main");
      });
  const auto setCharge = [&](double _charge)
  {
    sub.edit = [&battery, _charge](EntityComponentManager &_ecm)
    {
      _ecm.SetComponentData<components::BatterySoC>(battery, _charge);
    };
  };

  ASSERT_TRUE(sub.Send(JointTopic("cmd_thrust"), 60.0));
  ASSERT_TRUE(sub.RunUntilThrust(60.0));

  // The charge is read after a step, so the step after that is the first
  // one without a push.
  setCharge(0.0);
  ASSERT_TRUE(sub.Run(2));
  EXPECT_EQ(math::Vector3d::Zero, sub.force);
  ASSERT_TRUE(sub.Run(50));
  EXPECT_EQ(math::Vector3d::Zero, sub.force);

  setCharge(0.4);
  ASSERT_TRUE(sub.Run(2));
  EXPECT_EQ(math::Vector3d(60, 0, 0), sub.force);
}

/////////////////////////////////////////////////
/// A flat battery on another model does not stop this one's thruster.
TEST(Thruster, AnotherModelsFlatBatteryDoesNotStopIt)
{
  Sub sub(Propeller(),
      [](EntityComponentManager &_ecm, Entity _model)
      {
        const Entity battery = MakeBattery(_ecm,
            _ecm.ParentEntity(_model), "main");
        _ecm.SetComponentData<components::BatterySoC>(battery, 0.0);
      });

  ASSERT_TRUE(sub.Send(JointTopic("cmd_thrust"), 60.0));
  ASSERT_TRUE(sub.RunUntilThrust(60.0));
  ASSERT_TRUE(sub.Run(50));
  EXPECT_EQ(math::Vector3d(60, 0, 0), sub.force);
}

/////////////////////////////////////////////////
/// A <power_load> without a <battery_name> is refused with an error and
/// loads no battery.
TEST(Thruster, PowerLoadWithoutBatteryNameIsRefused)
{
  Sub sub(Propeller("<power_load>28.8</power_load>"),

      [](EntityComponentManager &_ecm, Entity _model)
      {
        MakeBattery(_ecm, _model, "main");
      });
  EXPECT_EQ(1u, gLog->Count(
      "Specified a <power_load> but missing <battery_name>."));

  ASSERT_TRUE(sub.Run(20));
  EXPECT_TRUE(sub.consumers.empty());
}

/////////////////////////////////////////////////
/// A <battery_name> no battery has is an error, said once, and loads none.
/// The thruster itself still works.
TEST(Thruster, UnknownBatteryIsRefused)
{
  Sub sub(Propeller(R"(
        <power_load>28.8</power_load>
        <battery_name>main</battery_name>)"),
      [](EntityComponentManager &_ecm, Entity _model)
      {
        MakeBattery(_ecm, _model, "spare");
      });

  ASSERT_TRUE(sub.Run(20));
  EXPECT_EQ(1u, gLog->Count(
      "Can't assign battery consumption to battery: [main]"));
  EXPECT_TRUE(sub.consumers.empty());

  ASSERT_TRUE(sub.Send(JointTopic("cmd_thrust"), 60.0));
  EXPECT_TRUE(sub.RunUntilThrust(60.0));
}

/////////////////////////////////////////////////
/// So is a <battery_name> that more than one battery has: the thruster
/// cannot tell which one to load, so it loads none.
TEST(Thruster, AmbiguousBatteryIsRefused)
{
  Sub sub(Propeller(R"(
        <power_load>28.8</power_load>
        <battery_name>main</battery_name>)"),
      [](EntityComponentManager &_ecm, Entity _model)
      {
        MakeBattery(_ecm, _model, "main");
        MakeBattery(_ecm, _ecm.ParentEntity(_model), "main");
      });

  ASSERT_TRUE(sub.Run(20));
  EXPECT_EQ(1u, gLog->Count("More than one battery found with name: [main]"));
  EXPECT_TRUE(sub.consumers.empty());

  ASSERT_TRUE(sub.Send(JointTopic("cmd_thrust"), 60.0));
  EXPECT_TRUE(sub.RunUntilThrust(60.0));
}

/////////////////////////////////////////////////
/// Each run of the test keeps to a partition of its own, so its fixed topics
/// stay apart from any other simulation on the machine, and keeps the
/// server's warnings and errors for the tests to read.
int main(int _argc, char **_argv)
{
  ::testing::InitGoogleTest(&_argc, _argv);
  const std::string partition =
      "gz_thruster_test_" + std::to_string(::getpid());
  ::setenv("GZ_PARTITION", partition.c_str(), 1);
  common::Console::SetVerbosity(2);
  gLog = std::make_shared<Log>();
  common::Console::Root().RawLogger().sinks().push_back(gLog);
  return RUN_ALL_TESTS();
}
