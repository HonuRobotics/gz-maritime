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
// The locator pinger panel itself, without QML or a display: the pingers and
// the receivers it lists and what it says of each, what its switches and
// fields send on the `set` topics, the plane it draws on, and what it draws
// through MarkerManager when a setting changes. A publisher in this process
// stands for the locator pinger system.

#include <gtest/gtest.h>

#include <gz/msgs/param.pb.h>

#include <chrono>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <QColor>
#include <QString>
#include <QVariantList>
#include <QVariantMap>

#include <gz/math/AxisAlignedBox.hh>
#include <gz/math/Helpers.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/Utility.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport/Node.hh>

#include "gz/sim/components/LocatorPinger.hh"
#include "gz/sim/maritime_gui/LocatorPinger.hh"

#include "LocatorPingerPanel.hh"
#include "panel_test.hh"

using namespace gz;
using namespace sim;
using namespace maritime_gui;
using namespace maritime_gui::test;

namespace
{
/// \brief Set a text of a message.
/// \param[in,out] _msg The message.
/// \param[in] _key The key.
/// \param[in] _value The text.
void SetText(msgs::Param &_msg, const std::string &_key,
             const std::string &_value)
{
  auto &any = (*_msg.mutable_params())[_key];
  any.set_type(msgs::Any::STRING);
  any.set_string_value(_value);
}

/// \brief Set a number of a message.
/// \param[in,out] _msg The message.
/// \param[in] _key The key.
/// \param[in] _value The number.
void SetNumber(msgs::Param &_msg, const std::string &_key, double _value)
{
  auto &any = (*_msg.mutable_params())[_key];
  any.set_type(msgs::Any::DOUBLE);
  any.set_double_value(_value);
}

/// \brief Set a flag of a message.
/// \param[in,out] _msg The message.
/// \param[in] _key The key.
/// \param[in] _value The flag.
void SetFlag(msgs::Param &_msg, const std::string &_key, bool _value)
{
  auto &any = (*_msg.mutable_params())[_key];
  any.set_type(msgs::Any::BOOLEAN);
  any.set_bool_value(_value);
}

/// \brief Stands for the locator pinger system: lists the pingers and the
/// receivers on its two topics, and publishes a receiver's readings.
class FakeLocatorPingers
{
  /// \brief Constructor.
  /// \param[in] _world The world's name.
  public: explicit FakeLocatorPingers(const std::string &_world)
    : pingers(this->node.Advertise<msgs::Param>(
          "/world/" + _world + "/locator_pinger/pingers")),
      receivers(this->node.Advertise<msgs::Param>(
          "/world/" + _world + "/locator_pinger/receivers"))
  {
  }

  /// \brief List the pingers.
  /// \param[in] _pingers The pingers.
  public: void List(const std::vector<PingerView> &_pingers)
  {
    msgs::Param msg;
    for (const auto &p : _pingers)
    {
      auto &child = *msg.add_children();
      SetText(child, "name", p.data.name);
      SetFlag(child, "active", p.data.active);
      SetNumber(child, "frequency", p.data.frequency);
      SetNumber(child, "period", p.data.period);
      SetNumber(child, "offset", p.data.offset);
      SetNumber(child, "max_range", p.data.max_range);
      SetNumber(child, "x", p.position.X());
      SetNumber(child, "y", p.position.Y());
      SetNumber(child, "z", p.position.Z());
    }
    EXPECT_TRUE(this->pingers.Publish(msg));
  }

  /// \brief List the receivers.
  /// \param[in] _receivers The receivers.
  public: void List(const std::vector<ReceiverInfo> &_receivers)
  {
    msgs::Param msg;
    for (const auto &r : _receivers)
    {
      auto &child = *msg.add_children();
      SetText(child, "name", r.name);
      SetText(child, "topic", r.topic);
      SetText(child, "frame_id", r.frameId);
      SetNumber(child, "frequency", r.frequency);
      SetNumber(child, "bandwidth", r.bandwidth);
      SetNumber(child, "dropout_start", r.dropoutStart);
    }
    EXPECT_TRUE(this->receivers.Publish(msg));
  }

  /// \brief Publish a reading of a receiver.
  /// \param[in] _topic The receiver's topic.
  /// \param[in] _bearing Degrees, in the sensor frame.
  /// \param[in] _valid Whether it overlapped no other.
  /// \param[in] _stamp Simulation time it arrived, s.
  public: void Reading(const std::string &_topic, double _bearing,
                       bool _valid, double _stamp)
  {
    msgs::Param msg;
    *msg.mutable_header()->mutable_stamp() = msgs::Convert(
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(_stamp)));
    SetNumber(msg, "bearing", GZ_DTOR(_bearing));
    SetNumber(msg, "elevation", 0.0);
    SetNumber(msg, "frequency", 30000.0);
    SetNumber(msg, "amplitude", -20.0);
    SetFlag(msg, "valid", _valid);
    auto it = this->readings.find(_topic);
    if (it == this->readings.end())
    {
      it = this->readings.emplace(_topic,
          this->node.Advertise<msgs::Param>(_topic)).first;
    }
    it->second.Publish(msg);
  }

  /// \brief Transport node.
  private: transport::Node node;

  /// \brief The two lists' publishers.
  private: transport::Node::Publisher pingers;
  private: transport::Node::Publisher receivers;

  /// \brief The readings' publishers, by topic.
  private: std::map<std::string, transport::Node::Publisher> readings;
};

/// \brief The locator pinger panel in a world of the test's own: the GUI's ECM,
/// the locator pinger system and MarkerManager.
class LocatorPingerPanelTest : public PanelFixture
{
  /// \brief Build the world, the locator pinger system and the panel.
  /// \param[in] _config The panel's configuration, besides the marker
  /// service.
  protected: void Start(const std::string &_config = "")
  {
    const auto *info = testing::UnitTest::GetInstance()->current_test_info();
    this->world = std::make_unique<GuiWorld>(
        std::string("locator_pinger_") + info->name());
    this->system = std::make_unique<FakeLocatorPingers>(this->world->name);
    const std::string service = "/" + this->world->name + "/marker";
    this->markers = std::make_unique<FakeMarkerManager>(service);

    this->panel = std::make_unique<LocatorPingerPanel>();
    auto *p = this->panel.get();
    this->pingerChanges = Count(p, &LocatorPingerPanel::PingersChanged);
    this->receiverChanges = Count(p, &LocatorPingerPanel::ReceiversChanged);
    this->readingChanges = Count(p, &LocatorPingerPanel::ReadingsChanged);
    this->statusChanges = Count(p, &LocatorPingerPanel::StatusChanged);
    const Config config(
        "<marker_service>" + service + "</marker_service>" + _config);
    this->panel->LoadConfig(config.Element());
  }

  /// \brief Moor a pinger: a buoy of its name with the pinger on its link.
  /// \param[in] _name The pinger's name.
  /// \param[in] _position Its world position.
  /// \param[in] _hz Its frequency, Hz.
  /// \param[in] _maxRange Its max range, m.
  /// \return The link that carries it.
  protected: Entity AddPinger(const std::string &_name,
      const math::Vector3d &_position, double _hz, double _maxRange)
  {
    const Entity link = this->world->AddVehicle(_name + "_buoy",
        math::Pose3d(_position, math::Quaterniond::Identity));
    locator_pinger::PingerData data;
    data.name = _name;
    data.frequency = _hz;
    data.max_range = _maxRange;
    this->world->ecm.CreateComponent(link, components::LocatorPinger(data));
    return link;
  }

  /// \brief Change a pinger, as the pinger system does: a new generation.
  /// \param[in] _link The link that carries it.
  /// \param[in] _change What to change of it.
  protected: void ChangePinger(Entity _link,
      const std::function<void(locator_pinger::PingerData &)> &_change)
  {
    auto data = this->world->ecm.Component<components::LocatorPinger>(
        _link)->Data();
    _change(data);
    ++data.generation;
    this->world->ecm.SetComponentData<components::LocatorPinger>(
        _link, data);
  }

  /// \brief Put a vehicle with a receiver in the world.
  /// \param[in] _model The vehicle's name.
  /// \param[in] _pose Its world pose, and its receiver's.
  /// \return The receiver as the locator pinger system lists it.
  protected: ReceiverInfo AddReceiver(const std::string &_model,
                                      const math::Pose3d &_pose)
  {
    const Entity link = this->world->AddVehicle(_model, _pose);
    const Entity sensor = this->world->ecm.CreateEntity();
    this->world->ecm.CreateComponent(sensor,
        components::Name("acoustic_receiver"));
    this->world->ecm.CreateComponent(sensor, components::ParentEntity(link));
    this->world->ecm.CreateComponent(sensor,
        components::Pose(math::Pose3d::Zero));
    return this->Receiver(_model);
  }

  /// \brief A receiver as the locator pinger system lists it, in the ECM or
  /// not.
  /// \param[in] _model The name of the vehicle that carries it.
  /// \return The receiver, at 30 kHz.
  protected: ReceiverInfo Receiver(const std::string &_model) const
  {
    ReceiverInfo r;
    r.name = this->world->name + "::" + _model + "::link::acoustic_receiver";
    r.topic = "/" + this->world->name + "/" + _model + "/acoustic_receiver";
    r.frameId = _model + "/acoustic_receiver";
    r.frequency = 30000.0;
    r.bandwidth = 2000.0;
    return r;
  }

  // Documentation inherited.
  protected: void UpdatePanel(const UpdateInfo &_info) override
  {
    this->panel->Update(_info, this->world->ecm);
  }

  /// \brief Step until the panel lists a number of pingers and receivers.
  /// \param[in] _pingers How many pingers.
  /// \param[in] _receivers How many receivers.
  /// \return True if it did in time.
  protected: bool StepUntilListed(int _pingers, int _receivers)
  {
    return this->StepUntil([&]()
        {
          return this->panel->Pingers().size() == _pingers &&
              this->panel->Receivers().size() == _receivers;
        });
  }

  /// \brief Publish a reading until the panel says something of it: the
  /// listener subscribes to a receiver's topic a moment after it is listed.
  /// \param[in] _topic The receiver's topic.
  /// \param[in] _bearing Degrees, in the sensor frame.
  /// \param[in] _valid Whether it overlapped no other.
  /// \param[in] _stamp Simulation time it arrived, s.
  /// \return What the panel says of the receiver's last reading.
  protected: std::string Hear(const std::string &_topic, double _bearing,
                              bool _valid, double _stamp)
  {
    const std::string before = this->Reading(_topic);
    this->StepUntil([&]()
        {
          this->system->Reading(_topic, _bearing, _valid, _stamp);
          return this->Reading(_topic) != before;
        });
    return this->Reading(_topic);
  }

  /// \brief What the panel says of a receiver's last reading.
  /// \param[in] _topic The receiver's topic.
  /// \return The text.
  protected: std::string Reading(const std::string &_topic) const
  {
    return this->panel->Readings()[QString::fromStdString(_topic)]
        .toString().toStdString();
  }

  /// \brief The status line.
  /// \return Its text.
  protected: std::string Status() const
  {
    return this->panel->Status().toStdString();
  }

  /// \brief What the panel says of the plane it draws on.
  /// \return The text.
  protected: std::string PlaneText() const
  {
    return this->panel->PlaneText().toStdString();
  }

  /// \brief What one of the panel's drawings has on the scene.
  /// \param[in] _kind max_range, pings or readings.
  /// \return Its markers.
  protected: Drawing Drawn(const std::string &_kind) const
  {
    return this->markers->Drawn("gz_maritime_gui/locator_pinger/" + _kind);
  }

  /// \brief How many markers one of the panel's drawings was ever sent.
  /// \param[in] _kind max_range, pings or readings.
  /// \return The count.
  protected: int Sent(const std::string &_kind) const
  {
    return this->markers->Sent("gz_maritime_gui/locator_pinger/" + _kind);
  }

  /// \brief The world as the GUI has it.
  protected: std::unique_ptr<GuiWorld> world;

  /// \brief The locator pinger system.
  protected: std::unique_ptr<FakeLocatorPingers> system;

  /// \brief MarkerManager.
  protected: std::unique_ptr<FakeMarkerManager> markers;

  /// \brief How often the panel said each thing changed.
  protected: std::shared_ptr<int> pingerChanges;
  protected: std::shared_ptr<int> receiverChanges;
  protected: std::shared_ptr<int> readingChanges;
  protected: std::shared_ptr<int> statusChanges;

  /// \brief The panel. Last, so it goes first, while MarkerManager still
  /// answers.
  protected: std::unique_ptr<LocatorPingerPanel> panel;
};

/// \brief A row of one of the panel's lists.
/// \param[in] _list The list.
/// \param[in] _row The row.
/// \return Its values.
QVariantMap Row(const QVariantList &_list, int _row)
{
  return _list.at(_row).toMap();
}
}  // namespace

/////////////////////////////////////////////////
/// With no configuration the panel draws nothing, on the water, slowed down
/// 50 times; a configuration changes that, and a value out of range is
/// left out.
TEST_F(LocatorPingerPanelTest, Configuration)
{
  LocatorPingerPanel plain;
  const auto told = Count(&plain, &LocatorPingerPanel::PlaneChanged);
  plain.LoadConfig(nullptr);
  EXPECT_EQ(1, *told) << "the QML was built before the configuration";
  EXPECT_EQ("Locator pingers", plain.Title());
  EXPECT_FALSE(plain.ShowMaxRange());
  EXPECT_FALSE(plain.ShowPings());
  EXPECT_FALSE(plain.ShowReadings());
  EXPECT_DOUBLE_EQ(50.0, plain.SlowDown());
  EXPECT_EQ("water", plain.CurrentPlane().toStdString());
  EXPECT_DOUBLE_EQ(5.0, plain.PlaneDepth());
  EXPECT_EQ("", plain.PlaneReceiver().toStdString());
  EXPECT_TRUE(plain.Pingers().empty());
  EXPECT_TRUE(plain.Receivers().empty());
  EXPECT_TRUE(plain.Readings().empty());

  LocatorPingerPanel configured;
  const Config config("<max_range>true</max_range><pings>true</pings>"
      "<readings>true</readings><slow_down>10</slow_down>"
      "<plane>depth</plane><plane_depth>7.5</plane_depth>"
      "<plane_receiver>/boat/acoustic_receiver</plane_receiver>");
  configured.LoadConfig(config.Element());
  EXPECT_TRUE(configured.ShowMaxRange());
  EXPECT_TRUE(configured.ShowPings());
  EXPECT_TRUE(configured.ShowReadings());
  EXPECT_DOUBLE_EQ(10.0, configured.SlowDown());
  EXPECT_EQ("depth", configured.CurrentPlane().toStdString());
  EXPECT_DOUBLE_EQ(7.5, configured.PlaneDepth());
  EXPECT_EQ("/boat/acoustic_receiver",
            configured.PlaneReceiver().toStdString());

  // Faster than sound, a plane that is none, a depth above the water.
  LocatorPingerPanel wrong;
  const Config bad("<slow_down>0.5</slow_down><plane>sideways</plane>"
      "<plane_depth>-2</plane_depth><plane_receiver/><marker_service/>");
  wrong.LoadConfig(bad.Element());
  EXPECT_DOUBLE_EQ(50.0, wrong.SlowDown());
  EXPECT_EQ("water", wrong.CurrentPlane().toStdString());
  EXPECT_DOUBLE_EQ(5.0, wrong.PlaneDepth());
  EXPECT_EQ("", wrong.PlaneReceiver().toStdString());
}

/////////////////////////////////////////////////
/// In a world without the locator pinger system, the normal case, the panel
/// says so, lists nothing and draws nothing, whatever it is set to draw.
TEST_F(LocatorPingerPanelTest, WorldWithoutLocatorPingers)
{
  this->Start("<max_range>true</max_range><pings>true</pings>"
              "<readings>true</readings>");
  EXPECT_EQ("", this->Status()) << "before the first update";
  this->Step();
  EXPECT_EQ("No locator pinger system in this world.", this->Status());
  EXPECT_EQ("on the water", this->PlaneText());
  for (int i = 0; i < 40; ++i)
    this->Step(0.1);
  EXPECT_TRUE(this->panel->Pingers().empty());
  EXPECT_TRUE(this->panel->Receivers().empty());
  EXPECT_EQ(0, *this->pingerChanges);
  EXPECT_EQ(0, *this->receiverChanges);
  EXPECT_EQ(0, this->markers->Requests());
}

/////////////////////////////////////////////////
/// The pingers of the GUI's state are listed by name, each with what its
/// row shows: frequency in kHz, period, offset, max range, whether it is on,
/// and its frequency's colour. A row is rebuilt only when it changes.
TEST_F(LocatorPingerPanelTest, ListsThePingersOfTheGuiState)
{
  this->Start();
  const Entity bravo = this->AddPinger("bravo", {40, 0, -2}, 37000.0, 0.0);
  const Entity alpha = this->AddPinger("alpha", {0, 0, -3}, 27000.0, 100.0);
  this->ChangePinger(alpha, [](locator_pinger::PingerData &_p)
      {
        _p.period = 2.0;
        _p.offset = 0.5;
      });
  this->ChangePinger(bravo, [](locator_pinger::PingerData &_p)
      {
        _p.active = false;
      });

  this->Step();
  ASSERT_EQ(2, this->panel->Pingers().size());
  EXPECT_EQ(1, *this->pingerChanges);
  EXPECT_EQ("2 pingers, 0 receivers.", this->Status());
  auto row = Row(this->panel->Pingers(), 0);
  EXPECT_EQ("alpha", row["name"].toString().toStdString());
  EXPECT_DOUBLE_EQ(27.0, row["frequency"].toDouble());
  EXPECT_DOUBLE_EQ(2.0, row["period"].toDouble());
  EXPECT_DOUBLE_EQ(0.5, row["offset"].toDouble());
  EXPECT_DOUBLE_EQ(100.0, row["max_range"].toDouble());
  EXPECT_TRUE(row["active"].toBool());
  const QColor low(row["colour"].toString());
  row = Row(this->panel->Pingers(), 1);
  EXPECT_EQ("bravo", row["name"].toString().toStdString());
  EXPECT_DOUBLE_EQ(37.0, row["frequency"].toDouble());
  EXPECT_FALSE(row["active"].toBool());
  const QColor high(row["colour"].toString());
  // From orange at 25 kHz to violet at 40 kHz.
  ASSERT_TRUE(low.isValid());
  ASSERT_TRUE(high.isValid());
  EXPECT_GT(low.red(), low.blue());
  EXPECT_GT(high.blue(), high.green());
  EXPECT_NE(low, high);

  // Nothing changed: the rows are not rebuilt under the user's hands.
  this->StepForAWhile();
  EXPECT_EQ(1, *this->pingerChanges);

  // Switched on, whoever did it: the row follows.
  this->ChangePinger(bravo, [](locator_pinger::PingerData &_p)
      {
        _p.active = true;
      });
  ASSERT_TRUE(this->StepUntil([&]()
      {
        return Row(this->panel->Pingers(), 1)["active"].toBool();
      }));
  EXPECT_EQ(2, *this->pingerChanges);
}

/////////////////////////////////////////////////
/// A panel added from the plugin menu has in its state only the pingers
/// that changed since: the locator pinger system's list fills in the rest, and
/// the GUI's own state of a pinger, which is newer, wins.
TEST_F(LocatorPingerPanelTest, TakesThePingersTheSystemLists)
{
  this->Start();
  this->Step();
  EXPECT_EQ("No locator pinger system in this world.", this->Status());

  // The list has two; the GUI's state has neither.
  PingerView alpha;
  alpha.data.name = "alpha";
  alpha.data.frequency = 27000.0;
  alpha.data.max_range = 50.0;
  alpha.position.Set(0, 0, -3);
  PingerView bravo = alpha;
  bravo.data.name = "bravo";
  bravo.data.frequency = 37000.0;
  this->system->List({alpha, bravo});
  ASSERT_TRUE(this->StepUntilListed(2, 0));
  EXPECT_EQ("2 pingers, 0 receivers.", this->Status());
  EXPECT_DOUBLE_EQ(50.0,
                   Row(this->panel->Pingers(), 0)["max_range"].toDouble());
  EXPECT_TRUE(Row(this->panel->Pingers(), 0)["active"].toBool());

  // One changes, so the GUI's state gets it: off, with a longer max range.
  const Entity link = this->AddPinger("alpha", {0, 0, -3}, 27000.0, 100.0);
  this->ChangePinger(link, [](locator_pinger::PingerData &_p)
      {
        _p.active = false;
      });
  ASSERT_TRUE(this->StepUntil([&]()
      {
        return !Row(this->panel->Pingers(), 0)["active"].toBool();
      }));
  ASSERT_EQ(2, this->panel->Pingers().size());
  EXPECT_DOUBLE_EQ(100.0,
                   Row(this->panel->Pingers(), 0)["max_range"].toDouble());
  EXPECT_EQ("bravo",
      Row(this->panel->Pingers(), 1)["name"].toString().toStdString());
  // It goes on doing so past the updates it waits for the GUI's state.
  for (int i = 0; i < 40; ++i)
    this->Step();
  EXPECT_EQ(2, this->panel->Pingers().size());
}

/////////////////////////////////////////////////
/// The receivers the locator pinger system lists are shown with a short name,
/// their band in kHz and their last reading, which ages with simulation
/// time.
TEST_F(LocatorPingerPanelTest, ListsTheReceiversAndTheirReadings)
{
  this->Start();
  this->Step();
  const auto boat = this->AddReceiver("boat", math::Pose3d(20, 0, -1, 0, 0, 0));
  // One more that the GUI's state does not have, named without a model.
  ReceiverInfo mooring;
  mooring.name = this->world->name + "::hydrophone";
  mooring.topic = "/" + this->world->name + "/hydrophone";
  mooring.frequency = 40000.0;
  this->system->List({boat, mooring});
  ASSERT_TRUE(this->StepUntilListed(0, 2));
  EXPECT_EQ(1, *this->receiverChanges);
  EXPECT_EQ("0 pingers, 2 receivers.", this->Status());

  auto row = Row(this->panel->Receivers(), 0);
  EXPECT_EQ("boat / acoustic_receiver",
            row["name"].toString().toStdString());
  EXPECT_EQ(boat.topic, row["topic"].toString().toStdString());
  EXPECT_DOUBLE_EQ(30.0, row["frequency"].toDouble());
  EXPECT_DOUBLE_EQ(2.0, row["bandwidth"].toDouble());
  EXPECT_TRUE(QColor(row["colour"].toString()).isValid());
  row = Row(this->panel->Receivers(), 1);
  EXPECT_EQ("hydrophone", row["name"].toString().toStdString());
  EXPECT_DOUBLE_EQ(40.0, row["frequency"].toDouble());
  EXPECT_EQ("nothing heard", this->Reading(boat.topic));
  EXPECT_EQ("nothing heard", this->Reading(mooring.topic));

  // A ping from 45 degrees to port, heard at 10 s; the panel is at 12 s.
  this->Step(12.0);
  const int told = *this->readingChanges;
  EXPECT_EQ("+45° 30.0 kHz -20 dB, 2 s ago",
            this->Hear(boat.topic, 45.0, true, 10.0));
  EXPECT_EQ(told + 1, *this->readingChanges);
  EXPECT_EQ("nothing heard", this->Reading(mooring.topic));

  // It ages.
  this->simTime = 15.0;
  ASSERT_TRUE(this->StepUntil([&]()
      {
        return this->Reading(boat.topic) == "+45° 30.0 kHz -20 dB, 5 s ago";
      })) << this->Reading(boat.topic);

  // One to starboard that overlapped another.
  EXPECT_EQ("-30° 30.0 kHz -20 dB invalid, 0 s ago",
            this->Hear(boat.topic, -30.0, false, 15.0));

  // A receiver is retuned: the list is replaced.
  auto retuned = boat;
  retuned.frequency = 25000.0;
  this->system->List({retuned, mooring});
  ASSERT_TRUE(this->StepUntil([&]()
      {
        return Row(this->panel->Receivers(), 0)["frequency"].toDouble() ==
            25.0;
      }));
  EXPECT_EQ(2, *this->receiverChanges);
}

/////////////////////////////////////////////////
/// A pinger's switch sends `active` on that pinger's `set` topic. A click
/// before anybody listens waits for a subscriber, the last one per pinger,
/// so none is lost to discovery and none is sent twice.
TEST_F(LocatorPingerPanelTest, SwitchesAPinger)
{
  this->Start();
  const std::string prefix = "/world/" + this->world->name + "/locator_pinger/";
  ParamRecorder alpha(prefix + "alpha/set");
  // Before the first update the world's name is not known, so there is no
  // topic to send on: the click is dropped, not kept for later.
  this->panel->SetActive("alpha", true);
  this->Step();
  this->Step();

  this->panel->SetActive("alpha", false);
  ASSERT_TRUE(WaitFor([&]() { return alpha.Count() >= 1u; }));
  ASSERT_EQ(1u, Heard(alpha));
  auto msg = alpha.Received().back();
  ASSERT_EQ(1, msg.params().size()) << msg.DebugString();
  ASSERT_EQ(msgs::Any::BOOLEAN, msg.params().at("active").type());
  EXPECT_FALSE(msg.params().at("active").bool_value());

  // Nobody listens to bravo yet: off, then on again.
  this->panel->SetActive("bravo", false);
  this->panel->SetActive("bravo", true);
  this->Step();
  ParamRecorder bravo(prefix + "bravo/set");
  ASSERT_TRUE(this->StepUntil([&]() { return bravo.Count() == 1u; }));
  EXPECT_TRUE(bravo.Received().back().params().at("active").bool_value());

  // Later clicks go out at once, each once.
  this->panel->SetActive("alpha", true);
  ASSERT_TRUE(WaitFor([&]() { return alpha.Count() == 2u; }));
  EXPECT_TRUE(alpha.Received().back().params().at("active").bool_value());
  this->StepForAWhile();
  EXPECT_EQ(2u, Heard(alpha));
  EXPECT_EQ(1u, Heard(bravo));
}

/////////////////////////////////////////////////
/// A receiver's field retunes it: the frequency typed in kHz, with a point
/// or a comma, goes in Hz on the receiver's `set` topic; what is not a
/// frequency is not sent.
TEST_F(LocatorPingerPanelTest, RetunesAReceiver)
{
  this->Start();
  this->Step();
  const std::string topic = this->Receiver("boat").topic;
  ParamRecorder server(topic + "/set");
  const QString field = QString::fromStdString(topic);

  EXPECT_FALSE(this->panel->SetReceiverFrequency(field, "high"));
  EXPECT_FALSE(this->panel->SetReceiverFrequency(field, "-30"));
  EXPECT_FALSE(this->panel->SetReceiverFrequency(field, ""));
  EXPECT_TRUE(this->panel->SetReceiverFrequency(field, "37,5"));
  ASSERT_TRUE(WaitFor([&]() { return server.Count() >= 1u; }));
  // The first the server got: what was refused was not sent.
  const auto msg = server.Received().front();
  ASSERT_EQ(1, msg.params().size()) << msg.DebugString();
  EXPECT_DOUBLE_EQ(37500.0, Number(msg, "frequency"));

  // Zero hears every frequency.
  EXPECT_TRUE(this->panel->SetReceiverFrequency(field, "0"));
  ASSERT_TRUE(WaitFor([&]() { return server.Count() >= 2u; }));
  EXPECT_EQ(2u, Heard(server));
  EXPECT_DOUBLE_EQ(0.0, Number(server.Received().back(), "frequency"));
}

/////////////////////////////////////////////////
/// The plane the max range and the pings are drawn on is the panel's to pick,
/// and the panel says which it is: the water, a depth, a receiver's depth
/// following it, or none, in 3D. A receiver that is not listed, or not
/// found yet, is said so, and the water drawn on.
TEST_F(LocatorPingerPanelTest, PicksThePlane)
{
  this->Start("<water_level>0.5</water_level>");
  const auto planes =
      Count(this->panel.get(), &LocatorPingerPanel::PlaneChanged);
  const auto depths =
      Count(this->panel.get(), &LocatorPingerPanel::PlaneDepthChanged);
  const auto followed =
      Count(this->panel.get(), &LocatorPingerPanel::PlaneReceiverChanged);
  this->Step();
  EXPECT_EQ("on the water", this->PlaneText());

  this->panel->SetPlane("depth");
  EXPECT_EQ("depth", this->panel->CurrentPlane().toStdString());
  EXPECT_EQ(1, *planes);
  int told = *this->statusChanges;
  this->Step();
  EXPECT_EQ("5.0 m under the water", this->PlaneText());
  EXPECT_EQ(told + 1, *this->statusChanges);

  EXPECT_TRUE(this->panel->SetPlaneDepth("7,5"));
  EXPECT_DOUBLE_EQ(7.5, this->panel->PlaneDepth());
  EXPECT_EQ(1, *depths);
  this->Step();
  EXPECT_EQ("7.5 m under the water", this->PlaneText());
  EXPECT_FALSE(this->panel->SetPlaneDepth("-1"));
  EXPECT_FALSE(this->panel->SetPlaneDepth("deep"));
  EXPECT_DOUBLE_EQ(7.5, this->panel->PlaneDepth());
  EXPECT_EQ(1, *depths);

  this->panel->SetPlane("3d");
  this->Step();
  EXPECT_EQ("in 3D, under the water", this->PlaneText());

  this->panel->SetPlane("sideways");
  EXPECT_EQ("3d", this->panel->CurrentPlane().toStdString());
  EXPECT_EQ(2, *planes);

  // A receiver's depth, before any is listed.
  this->panel->SetPlane("receiver");
  this->Step();
  EXPECT_EQ("on the water: no receiver found yet", this->PlaneText());

  // Two listed: the first is followed, 1.5 m under the water at 0.5 m.
  const auto boat = this->AddReceiver("boat", math::Pose3d(20, 0, -1, 0, 0, 0));
  const auto diver =
      this->AddReceiver("diver", math::Pose3d(0, 9, -6, 0, 0, 0));
  this->system->List({boat, diver});
  ASSERT_TRUE(this->StepUntilListed(0, 2));
  EXPECT_EQ("at boat / acoustic_receiver's depth, 1.5 m", this->PlaneText());

  // The other is picked, and followed as it dives.
  this->panel->SetPlaneReceiver(QString::fromStdString(diver.topic));
  EXPECT_EQ(diver.topic, this->panel->PlaneReceiver().toStdString());
  EXPECT_EQ(1, *followed);
  this->Step();
  EXPECT_EQ("at diver / acoustic_receiver's depth, 6.5 m", this->PlaneText());
  this->world->MoveVehicle("diver", math::Pose3d(0, 9, -9.5, 0, 0, 0));
  this->Step();
  EXPECT_EQ("at diver / acoustic_receiver's depth, 10.0 m",
            this->PlaneText());

  // One nobody lists.
  this->panel->SetPlaneReceiver("/nobody/acoustic_receiver");
  this->Step();
  EXPECT_EQ("on the water: /nobody/acoustic_receiver is not among the "
            "receivers", this->PlaneText());

  // One listed that the GUI's state does not have yet.
  const auto late = this->Receiver("late");
  this->system->List({boat, diver, late});
  ASSERT_TRUE(this->StepUntilListed(0, 3));
  this->panel->SetPlaneReceiver(QString::fromStdString(late.topic));
  this->Step();
  EXPECT_EQ("on the water: no receiver found yet", this->PlaneText());
}

/////////////////////////////////////////////////
/// Max range: the circle where each pinger's max range meets the plane picked,
/// sent when it changes and not again while it stays, and a sphere cut at the
/// water in 3D; unticked, it is taken off the scene.
TEST_F(LocatorPingerPanelTest, DrawsTheMaxRange)
{
  // A pinger 3 m down that reaches 5 m: about 4 m around it on the water.
  this->Start();
  const auto shown = Count(this->panel.get(),
                           &LocatorPingerPanel::ShowMaxRangeChanged);
  const Entity link = this->AddPinger("alpha", {10, -2, -3}, 30000.0, 5.0);
  this->Step();
  EXPECT_TRUE(this->Drawn("max_range").empty()) << "nothing until asked";

  this->panel->SetShowMaxRange(true);
  EXPECT_TRUE(this->panel->ShowMaxRange());
  EXPECT_EQ(1, *shown);
  this->panel->SetShowMaxRange(true);
  EXPECT_EQ(1, *shown) << "it was on";
  this->Step();
  ASSERT_EQ(1u, this->Drawn("max_range").size());
  auto box = Bounds(this->Drawn("max_range"));
  // Drawn a little above the water, so the sea does not hide it.
  const double onTheWater = PlaneZ(Plane::kWater, 0.0, 0.0, std::nullopt);
  const double radius = CutRadius(5.0, 3.0 + onTheWater);
  EXPECT_NEAR(4.0, radius, 0.1);
  EXPECT_NEAR(10.0 - radius, box.Min().X(), 1e-6);
  EXPECT_NEAR(10.0 + radius, box.Max().X(), 1e-6);
  EXPECT_NEAR(-2.0, box.Center().Y(), 1e-6);
  EXPECT_NEAR(onTheWater, box.Min().Z(), 1e-6);
  EXPECT_NEAR(onTheWater, box.Max().Z(), 1e-6);

  // It stays: not sent again.
  int sent = this->Sent("max_range");
  for (int i = 0; i < 10; ++i)
    this->Step(0.1);
  EXPECT_EQ(sent, this->Sent("max_range"));

  // At the pinger's own depth it is the whole 5 m.
  this->panel->SetPlane("depth");
  EXPECT_TRUE(this->panel->SetPlaneDepth("3"));
  this->Step(0.1);
  box = Bounds(this->Drawn("max_range"));
  EXPECT_NEAR(5.0, box.Min().X(), 1e-6);
  EXPECT_NEAR(15.0, box.Max().X(), 1e-6);
  EXPECT_NEAR(-3.0, box.Min().Z(), 1e-6);
  EXPECT_NEAR(-3.0, box.Max().Z(), 1e-6);

  // The buoy is dragged while the world is paused: redrawn at once.
  this->world->MoveVehicle("alpha_buoy", math::Pose3d(0, 0, -3, 0, 0, 0));
  this->Step(0.0, true);
  box = Bounds(this->Drawn("max_range"));
  EXPECT_NEAR(-5.0, box.Min().X(), 1e-6);
  EXPECT_NEAR(5.0, box.Max().X(), 1e-6);

  // Switched off, the circle is drawn dashed: half the segments.
  const int solid = this->Drawn("max_range").at(1).point_size();
  this->ChangePinger(link, [](locator_pinger::PingerData &_p)
      {
        _p.active = false;
      });
  this->Step(0.0, true);
  EXPECT_EQ(solid / 2, this->Drawn("max_range").at(1).point_size());

  // In 3D: a sphere around the pinger, cut at the water.
  this->panel->SetPlane("3d");
  this->Step(0.1);
  box = Bounds(this->Drawn("max_range"));
  EXPECT_NEAR(-5.0, box.Min().X(), 1e-6);
  EXPECT_NEAR(5.0, box.Max().X(), 1e-6);
  EXPECT_NEAR(-8.0, box.Min().Z(), 1e-6);
  EXPECT_LE(box.Max().Z(), onTheWater + 1e-6);
  EXPECT_GT(box.Max().Z(), -1.0);

  // Unticked: off the scene.
  this->panel->SetShowMaxRange(false);
  EXPECT_FALSE(this->panel->ShowMaxRange());
  EXPECT_EQ(2, *shown);
  this->Step(0.1);
  EXPECT_TRUE(this->Drawn("max_range").empty());
}

/////////////////////////////////////////////////
/// Where the receivers start to lose pings is a ring inside the max range, one
/// per dropout start the receivers use.
TEST_F(LocatorPingerPanelTest, DrawsWherePingsStartToDrop)
{
  // On the pinger's own plane: a 10 m max range, and pings dropping from 6 m.
  this->Start("<max_range>true</max_range><plane>depth</plane>"
              "<plane_depth>3</plane_depth>");
  this->AddPinger("alpha", {0, 0, -3}, 30000.0, 10.0);
  this->Step();
  ASSERT_EQ(1u, this->Drawn("max_range").size());

  auto boat = this->Receiver("boat");
  boat.dropoutStart = 0.6;
  this->system->List({boat});
  ASSERT_TRUE(this->StepUntil([&]()
      {
        return this->Drawn("max_range").size() == 2u;
      }));
  const auto drawn = this->Drawn("max_range");
  EXPECT_NEAR(10.0, Bounds(drawn, 1, 1).Max().X(), 1e-6);
  const auto ring = Bounds(drawn, kDropoutFirstId, kDropoutFirstId);
  EXPECT_NEAR(-6.0, ring.Min().X(), 1e-6);
  EXPECT_NEAR(6.0, ring.Max().X(), 1e-6);
}

/////////////////////////////////////////////////
/// Pings: a ring per ping where its sound meets the plane, spreading at the
/// speed of sound slowed down as the panel says; unticked, the rings are
/// taken off the scene.
TEST_F(LocatorPingerPanelTest, DrawsThePingsSpreading)
{
  // On the pinger's own plane, where a ring is as wide as its sound went.
  this->Start("<plane>depth</plane><plane_depth>3</plane_depth>"
              "<speed_of_sound>1500</speed_of_sound>");
  const auto shown = Count(this->panel.get(),
                           &LocatorPingerPanel::ShowPingsChanged);
  const auto slowed = Count(this->panel.get(),
                            &LocatorPingerPanel::SlowDownChanged);
  this->AddPinger("alpha", {10, -2, -3}, 30000.0, 20.0);
  this->Step(0.1);
  EXPECT_TRUE(this->Drawn("pings").empty()) << "nothing until asked";

  // The ping of 0 s, 0.1 s later, at 1500 m/s slowed down 50 times: 3 m.
  this->panel->SetShowPings(true);
  EXPECT_TRUE(this->panel->ShowPings());
  this->panel->SetShowPings(true);
  EXPECT_EQ(1, *shown);
  this->Step();
  ASSERT_FALSE(this->Drawn("pings").empty());
  auto box = Bounds(this->Drawn("pings"));
  EXPECT_NEAR(7.0, box.Min().X(), 1e-6);
  EXPECT_NEAR(13.0, box.Max().X(), 1e-6);
  EXPECT_NEAR(-2.0, box.Center().Y(), 1e-6);
  EXPECT_NEAR(-3.0, box.Min().Z(), 1e-6);
  EXPECT_NEAR(-3.0, box.Max().Z(), 1e-6);

  // Slowed down twice as much, it has gone half as far: redrawn at once,
  // the world paused or not.
  EXPECT_TRUE(this->panel->SetSlowDown("100"));
  EXPECT_DOUBLE_EQ(100.0, this->panel->SlowDown());
  EXPECT_EQ(1, *slowed);
  this->Step(0.0, true);
  box = Bounds(this->Drawn("pings"));
  EXPECT_NEAR(8.5, box.Min().X(), 1e-6);
  EXPECT_NEAR(11.5, box.Max().X(), 1e-6);

  // Never faster than sound, and only a number.
  EXPECT_FALSE(this->panel->SetSlowDown("0,5"));
  EXPECT_FALSE(this->panel->SetSlowDown("slow"));
  EXPECT_DOUBLE_EQ(100.0, this->panel->SlowDown());
  EXPECT_EQ(1, *slowed);

  // In 3D each ping is a sphere growing out of the pinger, under the water.
  this->panel->SetPlane("3d");
  this->Step(0.0, true);
  box = Bounds(this->Drawn("pings"));
  EXPECT_NEAR(8.5, box.Min().X(), 1e-6);
  EXPECT_NEAR(11.5, box.Max().X(), 1e-6);
  EXPECT_NEAR(-4.5, box.Min().Z(), 1e-6);
  EXPECT_NEAR(-1.5, box.Max().Z(), 1e-6);

  // Unticked: off the scene.
  this->panel->SetShowPings(false);
  EXPECT_FALSE(this->panel->ShowPings());
  EXPECT_EQ(2, *shown);
  this->Step(0.0, true);
  EXPECT_TRUE(this->Drawn("pings").empty());
}

/////////////////////////////////////////////////
/// Bearings heard: a ray from each receiver along its last reading's
/// bearing, from where the receiver was when it heard it, for a while of
/// simulation time; unticked, it is taken off the scene.
TEST_F(LocatorPingerPanelTest, DrawsTheBearingsHeard)
{
  this->Start("<ray_length>10</ray_length><ray_lifetime>2</ray_lifetime>");
  const auto shown = Count(this->panel.get(),
                           &LocatorPingerPanel::ShowReadingsChanged);
  this->Step(10.0);
  const auto boat = this->AddReceiver("boat", math::Pose3d(20, 0, -1, 0, 0, 0));
  this->system->List({boat});
  ASSERT_TRUE(this->StepUntilListed(0, 1));

  // A ping from 90 degrees to port, which is +y for a boat heading +x.
  ASSERT_NE("nothing heard", this->Hear(boat.topic, 90.0, true, 10.0));
  EXPECT_TRUE(this->Drawn("readings").empty()) << "nothing until asked";
  this->panel->SetShowReadings(true);
  EXPECT_TRUE(this->panel->ShowReadings());
  this->panel->SetShowReadings(true);
  EXPECT_EQ(1, *shown);
  this->Step();
  ASSERT_EQ(1u, this->Drawn("readings").size());
  auto box = Bounds(this->Drawn("readings"));
  EXPECT_NEAR(20.0, box.Min().X(), 1e-6);
  EXPECT_NEAR(20.0, box.Max().X(), 1e-6);
  EXPECT_NEAR(0.0, box.Min().Y(), 1e-6);
  EXPECT_NEAR(10.0, box.Max().Y(), 1e-6);
  EXPECT_NEAR(-1.0, box.Min().Z(), 1e-6);

  // The boat turns and moves on: the ray stays where it was heard.
  this->world->MoveVehicle("boat", math::Pose3d(25, 5, -1, 0, 0, 1.0));
  this->Step(0.5);
  box = Bounds(this->Drawn("readings"));
  EXPECT_NEAR(20.0, box.Min().X(), 1e-6);
  EXPECT_NEAR(20.0, box.Max().X(), 1e-6);
  EXPECT_NEAR(10.0, box.Max().Y(), 1e-6);

  // Unticked it goes; ticked again within its 2 s, it is back as heard.
  this->panel->SetShowReadings(false);
  EXPECT_FALSE(this->panel->ShowReadings());
  EXPECT_EQ(2, *shown);
  this->Step(0.5);
  EXPECT_TRUE(this->Drawn("readings").empty());
  this->panel->SetShowReadings(true);
  this->Step(0.5);
  box = Bounds(this->Drawn("readings"));
  EXPECT_NEAR(20.0, box.Min().X(), 1e-6);
  EXPECT_NEAR(10.0, box.Max().Y(), 1e-6);

  // After its 2 s of simulation time it is gone.
  this->Step(1.0);
  EXPECT_TRUE(this->Drawn("readings").empty());
}

/////////////////////////////////////////////////
int main(int _argc, char **_argv)
{
  return RunPanelTests(_argc, _argv);
}
