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
// The wind panel and the ocean current panel themselves, without QML or a
// display: what each shows of the world's field, what it sends on the
// field's `set` topic when the user applies an edit or steers, what its
// status line says of a change, and what it draws through MarkerManager.
// What both panels promise is tested once, for each of them; what only one
// does (the wind's height and socks, the apparent wind, the water past a
// hull and its track) follows.

#include <gtest/gtest.h>

#include <gz/msgs/param.pb.h>
#include <gz/msgs/serialized_map.pb.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <functional>
#include <initializer_list>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <QColor>
#include <QCoreApplication>
#include <QString>
#include <QStringList>
#include <QVariantMap>

#include <gz/gui/Application.hh>
#include <gz/gui/MainWindow.hh>
#include <gz/math/AxisAlignedBox.hh>
#include <gz/math/Helpers.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/OceanCurrentfield.hh>
#include <gz/sim/components/Windfield.hh>
#include <gz/sim/wind/WindSampler.hh>
#include <gz/transport/Node.hh>

#include "gz/sim/maritime_gui/Fields.hh"

#include "Events.hh"
#include "OceanCurrentPanel.hh"
#include "WindPanel.hh"
#include "panel_test.hh"

using namespace gz;
using namespace sim;
using namespace maritime_gui;
using namespace maritime_gui::test;
using std::chrono::milliseconds;

namespace
{
/// \brief What tells the wind panel from the ocean current panel in a test
/// of what both do.
struct WindCase
{
  /// \brief The panel.
  using Panel = WindPanel;

  /// \brief The recipe's component.
  using Component = components::Windfield;

  /// \brief The field's name on its topics, and the other field's.
  static constexpr const char *kField{"wind"};
  static constexpr const char *kOtherField{"ocean_current"};

  /// \brief The panel's title when its configuration gives none.
  static constexpr const char *kTitle{"Wind"};

  /// \brief Fastest change of speed the controls send, m/s per second.
  static constexpr double kSpeedRate{5.0};

  /// \brief The speed of the colour map's last colour by default, m/s.
  static constexpr double kMaxSpeed{20.0};

  /// \brief m of arrow per m/s.
  static constexpr double kScale{0.3};

  /// \brief m above the water the field is drawn at by default.
  static constexpr double kAboveWater{3.0};

  /// \brief The signal that says the field's values changed.
  static constexpr void (WindPanel::*kChanged)() = &WindPanel::WindChanged;

  /// \brief The direction, in the field's own convention, of a flow that
  /// goes towards a heading: a wind is named for where it comes from.
  /// \param[in] _flowHeading Degrees clockwise from north.
  /// \return The direction, degrees.
  static double Direction(double _flowHeading)
  {
    return WrapDegrees(_flowHeading + 180.0);
  }

  /// \brief The field as the panel's QML reads it.
  /// \param[in] _panel The panel.
  /// \return Its values.
  static QVariantMap Values(const Panel &_panel)
  {
    return _panel.Wind();
  }
};

/// \brief The same for the ocean current panel.
struct OceanCurrentCase
{
  /// \brief The panel.
  using Panel = OceanCurrentPanel;

  /// \brief The recipe's component.
  using Component = components::OceanCurrentfield;

  /// \brief The field's name on its topics, and the other field's.
  static constexpr const char *kField{"ocean_current"};
  static constexpr const char *kOtherField{"wind"};

  /// \brief The panel's title when its configuration gives none.
  static constexpr const char *kTitle{"Ocean current"};

  /// \brief Fastest change of speed the controls send, m/s per second.
  static constexpr double kSpeedRate{0.5};

  /// \brief The speed of the colour map's last colour by default, m/s.
  static constexpr double kMaxSpeed{1.0};

  /// \brief m of arrow per m/s.
  static constexpr double kScale{4.0};

  /// \brief m above the water the field is drawn at.
  static constexpr double kAboveWater{0.1};

  /// \brief The signal that says the field's values changed.
  static constexpr void (OceanCurrentPanel::*kChanged)() =
      &OceanCurrentPanel::CurrentChanged;

  /// \brief The direction, in the field's own convention, of a flow that
  /// goes towards a heading: a current is named for where it sets towards.
  /// \param[in] _flowHeading Degrees clockwise from north.
  /// \return The direction, degrees.
  static double Direction(double _flowHeading)
  {
    return WrapDegrees(_flowHeading);
  }

  /// \brief The field as the panel's QML reads it.
  /// \param[in] _panel The panel.
  /// \return Its values.
  static QVariantMap Values(const Panel &_panel)
  {
    return _panel.Current();
  }
};

/// \brief The steering's period: a step every 100 ms of wall clock.
constexpr double kStepPeriod{0.1};

/// \brief Fastest turn the controls send, degrees per second, both fields.
constexpr double kTurnRate{90.0};

/// \brief A panel in a world of the test's own: the GUI's ECM with the
/// field's recipe, whoever listens on the field's `set` topic, which does
/// with a message what the server does, and MarkerManager.
template<typename CaseT>
class FieldPanel : public PanelFixture
{
  /// \brief The panel.
  protected: using Panel = typename CaseT::Panel;

  /// \brief The recipe.
  protected: using RecipeData = typename CaseT::Component::Type;

  /// \brief Build the world, the server and the panel.
  /// \param[in] _speed The field's speed, m/s.
  /// \param[in] _flowHeading Degrees clockwise from north the flow goes
  /// towards, whatever the field's convention.
  /// \param[in] _config The panel's configuration, besides the marker
  /// service.
  /// \param[in] _field Whether the world has the field.
  protected: void Start(double _speed, double _flowHeading,
      const std::string &_config = "", bool _field = true)
  {
    const auto *info = testing::UnitTest::GetInstance()->current_test_info();
    this->name = std::string(CaseT::kField) + "_" + info->name();
    this->world = std::make_unique<GuiWorld>(this->name);
    if (_field)
    {
      RecipeData recipe;
      recipe.generation = 1;
      recipe.params.speed = _speed;
      recipe.params.direction = CaseT::Direction(_flowHeading);
      this->world->ecm.CreateComponent(this->world->entity,
          typename CaseT::Component(recipe));
    }
    this->server = std::make_unique<ParamRecorder>(this->Topic());
    const std::string service = "/" + this->name + "/marker";
    this->markers = std::make_unique<FakeMarkerManager>(service);

    this->panel = std::make_unique<Panel>();
    this->fieldChanges = Count(this->panel.get(), CaseT::kChanged);
    this->statusChanges = Count(this->panel.get(), &Panel::StatusChanged);
    this->drawingChanges = Count(this->panel.get(), &Panel::ArrowsChanged);
    this->staleEdits = Count(this->panel.get(), &Panel::EditsStale);
    const Config config(
        "<marker_service>" + service + "</marker_service>" + _config);
    this->panel->LoadConfig(config.Element());
  }

  /// \brief The field's `set` topic.
  /// \return The topic.
  protected: std::string Topic() const
  {
    return "/world/" + this->name + "/" + CaseT::kField + "/set";
  }

  /// \brief The namespace of one of the panel's drawings.
  /// \param[in] _kind arrows, trails, vessels or socks.
  /// \return The namespace.
  protected: std::string Ns(const std::string &_kind) const
  {
    return std::string("gz_maritime_gui/") + CaseT::kField + "/" + _kind;
  }

  /// \brief The recipe as the world has it.
  /// \return A copy.
  protected: RecipeData Recipe() const
  {
    return this->world->ecm.template Component<typename CaseT::Component>(
        this->world->entity)->Data();
  }

  /// \brief Change the recipe as someone else would: another panel, a
  /// second GUI, `gz topic` or ROS.
  /// \param[in] _recipe The new recipe; its generation is set here.
  protected: void ChangeElsewhere(RecipeData _recipe)
  {
    _recipe.generation = this->Recipe().generation + 1u;
    this->world->ecm.template SetComponentData<typename CaseT::Component>(
        this->world->entity, _recipe);
  }

  // Documentation inherited.
  protected: void UpdatePanel(const UpdateInfo &_info) override
  {
    this->panel->Update(_info, this->world->ecm);
  }

  // Documentation inherited.
  protected: void Serve() override
  {
    test::Serve<typename CaseT::Component>(*this->server, *this->world);
  }

  /// \brief Press Apply.
  /// \param[in] _edits The fields the user edited, their text by key.
  /// \return What the panel returns.
  protected: bool Apply(
      std::initializer_list<std::pair<QString, QString>> _edits)
  {
    QVariantMap edits;
    for (const auto &[key, text] : _edits)
      edits[key] = text;
    return this->panel->Apply(edits);
  }

  /// \brief Press Apply until the topic's subscriber is heard, as the docs
  /// tell a user to, then wait for the world to take the change.
  /// \param[in] _edits The fields the user edited, their text by key.
  /// \return True once the status line says it was applied.
  protected: bool ApplyAndWait(
      std::initializer_list<std::pair<QString, QString>> _edits)
  {
    const bool sent = WaitFor([&]()
        {
          return this->Apply(_edits) &&
              !StartsWith(this->Status(), "Not sent");
        });
    return sent && this->StepUntil([&]()
        {
          return this->Status() == "Applied.";
        });
  }

  /// \brief The status line.
  /// \return Its text.
  protected: std::string Status() const
  {
    return this->panel->Status().toStdString();
  }

  /// \brief One of the field's values, as the panel's QML reads it.
  /// \param[in] _key The value's key.
  /// \return The value; NaN when the panel has none.
  protected: double Value(const QString &_key) const
  {
    const auto values = CaseT::Values(*this->panel);
    return values.contains(_key) ? values[_key].toDouble() :
        std::numeric_limits<double>::quiet_NaN();
  }

  /// \brief Whether the panel shows the field.
  /// \return True if it does.
  protected: bool Available() const
  {
    return CaseT::Values(*this->panel)["available"].toBool();
  }

  /// \brief How many points a drawing has on the scene.
  /// \param[in] _kind arrows, trails, vessels or socks.
  /// \return The count.
  protected: int Points(const std::string &_kind) const
  {
    int count{0};
    for (const auto &[id, marker] : this->markers->Drawn(this->Ns(_kind)))
      count += marker.point_size();
    return count;
  }

  /// \brief The world's name, the test's own.
  protected: std::string name;

  /// \brief The world as the GUI has it.
  protected: std::unique_ptr<GuiWorld> world;

  /// \brief Whoever listens on the field's `set` topic.
  protected: std::unique_ptr<ParamRecorder> server;

  /// \brief MarkerManager.
  protected: std::unique_ptr<FakeMarkerManager> markers;

  /// \brief How often the panel said each thing changed.
  protected: std::shared_ptr<int> fieldChanges;
  protected: std::shared_ptr<int> statusChanges;
  protected: std::shared_ptr<int> drawingChanges;
  protected: std::shared_ptr<int> staleEdits;

  /// \brief The panel. Last, so it goes first, while MarkerManager still
  /// answers.
  protected: std::unique_ptr<Panel> panel;
};

using Cases = testing::Types<WindCase, OceanCurrentCase>;
TYPED_TEST_SUITE(FieldPanel, Cases);

/// \brief The wind panel's own tests.
using WindPanelTest = FieldPanel<WindCase>;

/// \brief The ocean current panel's own tests.
using OceanCurrentPanelTest = FieldPanel<OceanCurrentCase>;

/// \brief A degrees to text conversion for a field of the panel.
/// \param[in] _value The number.
/// \return Its text, with a decimal point.
QString Text(double _value)
{
  return QString::number(_value, 'g', 12);
}
}  // namespace

/////////////////////////////////////////////////
/// With no configuration a panel draws nothing, over 40 m every 5 m, and
/// has its field's title, colours and scale; a configuration changes them.
TYPED_TEST(FieldPanel, Configuration)
{
  typename TypeParam::Panel plain;
  const auto changes = Count(&plain, &TypeParam::Panel::ArrowsChanged);
  plain.LoadConfig(nullptr);
  EXPECT_EQ(1, *changes) << "the QML was built before the configuration";
  EXPECT_EQ(TypeParam::kTitle, plain.Title());
  EXPECT_EQ("off", plain.CurrentDisplay().toStdString());
  EXPECT_DOUBLE_EQ(40.0, plain.Extent());
  EXPECT_DOUBLE_EQ(5.0, plain.Spacing());
  EXPECT_DOUBLE_EQ(TypeParam::kMaxSpeed, plain.MaxSpeed());
  EXPECT_DOUBLE_EQ(TypeParam::kScale, plain.Scale());
  EXPECT_FALSE(plain.OnVehicles());
  EXPECT_FALSE(TypeParam::Values(plain)["available"].toBool());
  EXPECT_EQ("", plain.Status().toStdString()) << "nothing was sent";

  // The legend: the colour map's stops, slowest first, from a dark blue.
  const QStringList legend = plain.Legend();
  ASSERT_GE(legend.size(), 2);
  for (const auto &stop : legend)
  {
    EXPECT_EQ(7, stop.size()) << stop.toStdString();
    EXPECT_TRUE(QColor(stop).isValid()) << stop.toStdString();
  }
  const QColor slowest(legend.front());
  EXPECT_GT(slowest.blue(), slowest.red());
  EXPECT_GT(slowest.blue(), slowest.green());
  EXPECT_GT(QColor(legend.back()).lightness(), slowest.lightness());

  typename TypeParam::Panel configured;
  const Config config("<display>trails</display><max_speed>7</max_speed>"
      "<extent>30</extent><spacing>3</spacing><scale>2</scale>"
      "<on_vehicles>true</on_vehicles>");
  configured.LoadConfig(config.Element());
  EXPECT_EQ("trails", configured.CurrentDisplay().toStdString());
  EXPECT_DOUBLE_EQ(7.0, configured.MaxSpeed());
  EXPECT_DOUBLE_EQ(30.0, configured.Extent());
  EXPECT_DOUBLE_EQ(3.0, configured.Spacing());
  EXPECT_DOUBLE_EQ(2.0, configured.Scale());
  EXPECT_TRUE(configured.OnVehicles());
}

/////////////////////////////////////////////////
/// A panel shows the field as the world has it, whoever changed it, with
/// the heading its compass draws, and says so only when it changes.
TYPED_TEST(FieldPanel, ShowsTheWorldsField)
{
  this->Start(0.5, 60.0);
  EXPECT_FALSE(this->Available()) << "before the first update";

  this->Step();
  EXPECT_TRUE(this->Available());
  EXPECT_EQ("standard",
      TypeParam::Values(*this->panel)["model"].toString().toStdString());
  EXPECT_DOUBLE_EQ(0.5, this->Value("speed"));
  EXPECT_DOUBLE_EQ(TypeParam::Direction(60.0), this->Value("direction"));
  EXPECT_DOUBLE_EQ(60.0, this->Value("flowHeading"));
  EXPECT_EQ(1, *this->fieldChanges);

  // Nothing changed: the QML is not told to read it again.
  for (int i = 0; i < 5; ++i)
    this->Step();
  EXPECT_EQ(1, *this->fieldChanges);

  // Someone else changes it.
  auto recipe = this->Recipe();
  recipe.params.speed = 0.8;
  recipe.params.direction = TypeParam::Direction(350.0);
  this->ChangeElsewhere(recipe);
  this->Step();
  EXPECT_DOUBLE_EQ(0.8, this->Value("speed"));
  EXPECT_DOUBLE_EQ(350.0, this->Value("flowHeading"));
  EXPECT_EQ(2, *this->fieldChanges);
  EXPECT_EQ("", this->Status()) << "the panel sent nothing";

  // The field goes: the panel says the world has none, and sends nothing.
  this->world->ecm.template RemoveComponent<typename TypeParam::Component>(
      this->world->entity);
  this->Step();
  EXPECT_FALSE(this->Available());
  EXPECT_EQ(3, *this->fieldChanges);
  EXPECT_FALSE(this->Apply({{"speed", "1"}}));
}

/////////////////////////////////////////////////
/// In a world without the field a panel says so, sends nothing and draws
/// nothing, also after it asked the state service and nobody answered.
TYPED_TEST(FieldPanel, WorldWithoutTheField)
{
  this->Start(0.0, 0.0, "<display>arrows</display>", false);
  for (int i = 0; i < 60; ++i)
    this->Update(0.1);
  EXPECT_FALSE(this->Available());
  EXPECT_EQ(1, TypeParam::Values(*this->panel).size()) << "only available";
  EXPECT_EQ(0, *this->fieldChanges);
  EXPECT_FALSE(this->Apply({{"speed", "1"}}));
  EXPECT_EQ("", this->Status());
  EXPECT_EQ(0u, Heard(*this->server));
  EXPECT_EQ(0, this->markers->Requests());
}

/////////////////////////////////////////////////
/// A panel added from the plugin menu missed the recipe in the GUI's state:
/// after about a second of updates it asks the world's state service, once,
/// shows the field from that copy, and reads the GUI's own state again as
/// soon as the recipe is there.
TYPED_TEST(FieldPanel, AsksTheStateServiceWhenAddedLate)
{
  this->Start(0.0, 0.0, "", false);

  // The world as the server has it, with the recipe.
  GuiWorld full(this->name);
  typename TypeParam::Component::Type recipe;
  recipe.generation = 4;
  recipe.params.speed = 0.25;
  recipe.params.direction = TypeParam::Direction(135.0);
  full.ecm.CreateComponent(full.entity, typename TypeParam::Component(recipe));
  std::atomic<int> asked{0};
  transport::Node service;
  std::function<bool(msgs::SerializedStepMap &)> cb =
      [&](msgs::SerializedStepMap &_rep)
      {
        ++asked;
        full.ecm.State(*_rep.mutable_state(), {}, {}, true);
        return true;
      };
  ASSERT_TRUE(service.Advertise("/world/" + this->name + "/state", cb));

  for (int i = 0; i < 25; ++i)
    this->Update();
  EXPECT_EQ(0, asked.load()) << "not before about a second of updates";
  ASSERT_TRUE(WaitFor([&]()
      {
        this->Update();
        return this->Available();
      }));
  EXPECT_DOUBLE_EQ(0.25, this->Value("speed"));
  EXPECT_DOUBLE_EQ(135.0, this->Value("flowHeading"));
  EXPECT_EQ(1, *this->fieldChanges);

  // The GUI's state gets the recipe at its next change: that one is shown.
  recipe.generation = 5;
  recipe.params.speed = 0.4;
  this->world->ecm.CreateComponent(this->world->entity,
      typename TypeParam::Component(recipe));
  this->Update();
  EXPECT_DOUBLE_EQ(0.4, this->Value("speed"));
  EXPECT_EQ(2, *this->fieldChanges);
  EXPECT_EQ(1, asked.load()) << "asked once";
}

/////////////////////////////////////////////////
/// Apply sends the fields that differ from the world's values, and only
/// those, as one message on the field's `set` topic; a decimal comma is a
/// decimal point; the status line follows the change until the world took
/// it.
TYPED_TEST(FieldPanel, ApplySendsWhatChanged)
{
  this->Start(0.5, 60.0);
  this->Step();
  const QString direction = Text(TypeParam::Direction(60.0));

  // The speed was edited; the direction was typed over with what it was.
  ASSERT_TRUE(WaitFor([&]()
      {
        return this->Apply({{"speed", "0,75"}, {"direction", direction}}) &&
            !StartsWith(this->Status(), "Not sent");
      }));
  EXPECT_EQ("Sending...", this->Status());
  const int told = *this->statusChanges;
  ASSERT_TRUE(this->StepUntil([&]()
      {
        return this->Status() == "Applied.";
      }));
  EXPECT_GT(*this->statusChanges, told);
  ASSERT_EQ(1u, Heard(*this->server));
  auto msg = this->server->Received().back();
  EXPECT_EQ(1, msg.params().size()) << msg.DebugString();
  EXPECT_DOUBLE_EQ(0.75, Number(msg, "speed"));
  EXPECT_DOUBLE_EQ(0.75, this->Value("speed")) << "the world's value";

  // Nothing differs: nothing to send, and that is no mistake.
  EXPECT_TRUE(this->Apply({{"speed", " 0.75 "}, {"direction", direction}}));
  EXPECT_EQ("Applied.", this->Status());

  // Both differ: one message with both. It is the second the server got,
  // so the Apply before it sent none.
  const QString turned = Text(TypeParam::Direction(200.0));
  ASSERT_TRUE(this->ApplyAndWait({{"speed", "0.25"}, {"direction", turned}}));
  ASSERT_EQ(2u, Heard(*this->server));
  msg = this->server->Received().back();
  EXPECT_EQ(2, msg.params().size()) << msg.DebugString();
  EXPECT_DOUBLE_EQ(0.25, Number(msg, "speed"));
  EXPECT_DOUBLE_EQ(TypeParam::Direction(200.0), Number(msg, "direction"));
  EXPECT_DOUBLE_EQ(200.0, this->Value("flowHeading"));
}

/////////////////////////////////////////////////
/// A field that is not a number is named on the status line and nothing is
/// sent, until the next Apply or the next steering.
TYPED_TEST(FieldPanel, ApplyNeedsNumbers)
{
  this->Start(0.5, 60.0);
  this->Step();
  const int told = *this->statusChanges;
  EXPECT_FALSE(this->Apply({{"speed", "1"}, {"direction", "north"}}));
  EXPECT_EQ("Not sent: direction is not a number.", this->Status());
  EXPECT_GT(*this->statusChanges, told);
  this->Step();
  EXPECT_EQ("Not sent: direction is not a number.", this->Status());
  EXPECT_FALSE(this->Apply({{"speed", ""}}));
  EXPECT_EQ("Not sent: speed is not a number.", this->Status());
  EXPECT_FALSE(this->Apply({{"speed", "1e999"}}));
  EXPECT_FALSE(this->Apply({{"speed", "1 m/s"}}));

  // The next Apply says what became of itself: its change is the only
  // message the server ever got.
  ASSERT_TRUE(this->ApplyAndWait({{"speed", "1"}}));
  ASSERT_EQ(1u, Heard(*this->server));
  EXPECT_DOUBLE_EQ(1.0, Number(this->server->Received().back(), "speed"));

  // So does steering.
  EXPECT_FALSE(this->Apply({{"speed", "fast"}}));
  this->panel->SteerSpeed(1.0);
  EXPECT_EQ("Steering...", this->Status());
}

/////////////////////////////////////////////////
/// With nobody on the topic yet, as just after the GUI starts, Apply says
/// the change was not sent, and it is not taken for a refusal later.
TYPED_TEST(FieldPanel, NothingListening)
{
  this->Start(0.5, 60.0);
  this->server.reset();
  this->Update();
  EXPECT_TRUE(this->Apply({{"speed", "1"}}));
  EXPECT_TRUE(StartsWith(this->Status(), "Not sent: nothing is listening"))
      << this->Status();
  this->Update();
  EXPECT_TRUE(StartsWith(this->Status(), "Not sent: nothing is listening"))
      << this->Status();
}

/////////////////////////////////////////////////
/// The compass steers the flow to where it points in steps no faster than
/// the field's rates, the first one period's worth from the world's values,
/// the last one the target itself, which is tracked like a change from
/// Apply. The heading is the flow's, in each field's own convention.
TYPED_TEST(FieldPanel, SteersTheFlowInSteps)
{
  this->Start(0.0, 0.0);
  this->Step();
  // Set exactly first: the steering starts from there, and the status
  // line has an older change to tell from the steering's own.
  ASSERT_TRUE(this->ApplyAndWait(
      {{"speed", "1"}, {"direction", Text(TypeParam::Direction(60.0))}}));
  const std::size_t before = Heard(*this->server);

  // Two periods' worth of speed and of turn away.
  const double speedStep = TypeParam::kSpeedRate * kStepPeriod;
  const double turnStep = kTurnRate * kStepPeriod;
  const double speed = 1.0 + 2.0 * speedStep;
  const double heading = 60.0 + 2.0 * turnStep;
  const int told = *this->statusChanges;
  const auto start = std::chrono::steady_clock::now();
  this->panel->SteerFlow(speed, heading);
  EXPECT_EQ("Steering...", this->Status());
  EXPECT_GT(*this->statusChanges, told);
  ASSERT_TRUE(this->StepUntil([&]()
      {
        return this->Status() == "Applied.";
      }));
  EXPECT_GE(std::chrono::steady_clock::now() - start,
            milliseconds(100)) << "faster than the field's rates";

  const auto all = this->server->Received();
  const std::vector<msgs::Param> steps(
      all.begin() + static_cast<std::ptrdiff_t>(before), all.end());
  ASSERT_GE(steps.size(), 2u);
  EXPECT_NEAR(1.0 + speedStep, Number(steps.front(), "speed"), 1e-9);
  EXPECT_NEAR(TypeParam::Direction(60.0 + turnStep),
              Number(steps.front(), "direction"), 1e-9);
  double last = 1.0;
  for (const auto &step : steps)
  {
    EXPECT_EQ(2, step.params().size()) << step.DebugString();
    EXPECT_GE(Number(step, "speed"), last) << "towards the target";
    EXPECT_LE(Number(step, "speed"), speed);
    last = Number(step, "speed");
  }
  EXPECT_DOUBLE_EQ(speed, Number(steps.back(), "speed"));
  EXPECT_DOUBLE_EQ(TypeParam::Direction(heading),
                   Number(steps.back(), "direction"));
  EXPECT_DOUBLE_EQ(speed, this->Value("speed"));
  EXPECT_DOUBLE_EQ(heading, this->Value("flowHeading"));

  // Arrived: nothing more is sent.
  this->StepForAWhile();
  EXPECT_EQ(all.size(), Heard(*this->server));
  EXPECT_EQ("Applied.", this->Status());
}

/////////////////////////////////////////////////
/// The slider steers the speed alone and a drag of the arrow the heading
/// alone: the other stays as the world has it. A value that is not finite
/// steers nothing.
TYPED_TEST(FieldPanel, SteersOneAxisAtATime)
{
  this->Start(0.0, 0.0);
  this->Step();
  ASSERT_TRUE(this->ApplyAndWait(
      {{"speed", "1"}, {"direction", Text(TypeParam::Direction(60.0))}}));

  // One period's worth: one step.
  const double speed = 1.0 - TypeParam::kSpeedRate * kStepPeriod;
  this->panel->SteerSpeed(speed);
  EXPECT_EQ("Steering...", this->Status());
  // The update that sends the last step says so: the status line never
  // shows what became of the change before it.
  this->Update();
  EXPECT_EQ("Sending...", this->Status());
  ASSERT_TRUE(this->StepUntil([&]()
      {
        return this->Status() == "Applied.";
      }));
  ASSERT_EQ(2u, Heard(*this->server));
  auto step = this->server->Received().back();
  EXPECT_NEAR(speed, Number(step, "speed"), 1e-9);
  EXPECT_DOUBLE_EQ(TypeParam::Direction(60.0), Number(step, "direction"));

  // The short way round, through north.
  this->panel->SteerHeading(60.0 - kTurnRate * kStepPeriod);
  EXPECT_EQ("Steering...", this->Status());
  ASSERT_TRUE(this->StepUntil([&]()
      {
        return this->Status() == "Applied.";
      }));
  ASSERT_EQ(3u, Heard(*this->server));
  step = this->server->Received().back();
  EXPECT_NEAR(speed, Number(step, "speed"), 1e-9);
  EXPECT_NEAR(TypeParam::Direction(51.0), Number(step, "direction"), 1e-9);
  EXPECT_NEAR(51.0, this->Value("flowHeading"), 1e-9);

  const int told = *this->statusChanges;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  this->panel->SteerSpeed(nan);
  this->panel->SteerHeading(inf);
  this->panel->SteerFlow(nan, 90.0);
  this->panel->SteerFlow(1.0, -inf);
  EXPECT_EQ("Applied.", this->Status());
  EXPECT_EQ(told, *this->statusChanges);
  this->StepForAWhile();
  EXPECT_EQ(3u, Heard(*this->server));
}

/////////////////////////////////////////////////
/// When the field moves to a value the panel did not send, the panel stops
/// steering and says so, so two controllers never take turns; steering
/// again starts afresh.
TYPED_TEST(FieldPanel, StopsSteeringWhenTheFieldIsChangedElsewhere)
{
  this->Start(0.0, 0.0);
  this->Step();
  ASSERT_TRUE(this->ApplyAndWait({{"speed", "1"}}));
  const std::size_t before = Heard(*this->server);

  // Seconds away. Its first step lands on the world.
  const double speedStep = TypeParam::kSpeedRate * kStepPeriod;
  this->panel->SteerSpeed(1.0 + 40.0 * speedStep);
  ASSERT_TRUE(this->StepUntil([&]()
      {
        return this->server->Count() > before &&
            this->Value("speed") > 1.0;
      }));
  this->Step();
  EXPECT_EQ("Steering...", this->Status());

  // Someone else sets it; the server no longer has its turn, so nothing
  // of the panel's own lands after it.
  auto recipe = this->Recipe();
  recipe.params.speed = 0.125;
  this->ChangeElsewhere(recipe);
  const int told = *this->statusChanges;
  this->Update();
  EXPECT_TRUE(StartsWith(this->Status(), "Stopped steering"))
      << this->Status();
  EXPECT_GT(*this->statusChanges, told);
  const std::size_t sent = Heard(*this->server);
  const auto end = std::chrono::steady_clock::now() + milliseconds(250);
  WaitFor([&]()
      {
        this->Update();
        return std::chrono::steady_clock::now() >= end;
      });
  EXPECT_EQ(sent, Heard(*this->server)) << "it left the field there";
  EXPECT_DOUBLE_EQ(0.125, this->Value("speed"));
  EXPECT_TRUE(StartsWith(this->Status(), "Stopped steering"))
      << this->Status();

  // Steering again goes on from where the world is.
  this->panel->SteerSpeed(0.125 + speedStep);
  EXPECT_EQ("Steering...", this->Status());
  this->server->TakeNew();
  ASSERT_TRUE(this->StepUntil([&]()
      {
        return this->Status() == "Applied.";
      }));
  EXPECT_NEAR(0.125 + speedStep, this->Value("speed"), 1e-9);
}

/////////////////////////////////////////////////
/// Apply while steering ends the steering first: the change is the panel's
/// own, not someone else's, and nothing of the steering follows it.
TYPED_TEST(FieldPanel, ApplyEndsSteering)
{
  this->Start(0.0, 0.0);
  this->Step();
  ASSERT_TRUE(this->ApplyAndWait({{"speed", "1"}}));
  const std::size_t before = Heard(*this->server);

  const double speedStep = TypeParam::kSpeedRate * kStepPeriod;
  this->panel->SteerSpeed(1.0 + 40.0 * speedStep);
  ASSERT_TRUE(this->StepUntil([&]()
      {
        return this->server->Count() > before &&
            this->Value("speed") > 1.0;
      }));
  this->Step();
  ASSERT_EQ("Steering...", this->Status());

  const QString direction = Text(TypeParam::Direction(123.0));
  EXPECT_TRUE(this->Apply({{"direction", direction}}));
  EXPECT_EQ("Sending...", this->Status());
  ASSERT_TRUE(this->StepUntil([&]()
      {
        return this->Status() == "Applied.";
      }));
  const std::size_t sent = Heard(*this->server);
  const auto msg = this->server->Received().back();
  EXPECT_EQ(1, msg.params().size()) << msg.DebugString();
  EXPECT_DOUBLE_EQ(TypeParam::Direction(123.0), Number(msg, "direction"));

  this->StepForAWhile();
  EXPECT_EQ(sent, Heard(*this->server)) << "the steering ended";
  EXPECT_EQ("Applied.", this->Status());
  EXPECT_DOUBLE_EQ(123.0, this->Value("flowHeading"));
}

/////////////////////////////////////////////////
/// When another panel says it steers this field, an edit typed here and
/// never applied is stale; the other field's steering is not this panel's
/// business.
TYPED_TEST(FieldPanel, EditsAreStaleWhenAnotherPanelSteersTheField)
{
  this->Start(0.5, 60.0);
  auto *window = gui::App()->findChild<gui::MainWindow *>();
  ASSERT_NE(nullptr, window);

  events::FieldSteered other(TypeParam::kOtherField);
  QCoreApplication::sendEvent(window, &other);
  EXPECT_EQ(0, *this->staleEdits);

  events::FieldSteered own(TypeParam::kField);
  QCoreApplication::sendEvent(window, &own);
  EXPECT_EQ(1, *this->staleEdits);
}

/////////////////////////////////////////////////
/// Show picks how the field is drawn: a grid of arrows along the flow, as
/// long as the field is fast, over the area and at the spacing the panel
/// has, flat at the field's height above the water level; trails; or
/// nothing. What is no longer shown is taken off the scene.
TYPED_TEST(FieldPanel, DrawsTheField)
{
  // Going east, so an arrow is along +x.
  this->Start(0.5, 90.0,
      "<display>arrows</display><extent>10</extent><spacing>10</spacing>");
  auto recipe = this->Recipe();
  recipe.params.water_level = -0.5;
  this->ChangeElsewhere(recipe);
  const int told = *this->drawingChanges;
  const double length = 0.5 * TypeParam::kScale;
  const double z = -0.5 + TypeParam::kAboveWater;

  // Two arrows a side, 10 m apart: a shaft and two strokes of a head each.
  this->Step();
  auto arrows = this->markers->Drawn(this->Ns("arrows"));
  ASSERT_FALSE(arrows.empty());
  EXPECT_EQ(4 * 6, this->Points("arrows"));
  auto box = Bounds(arrows);
  EXPECT_NEAR(-5.0, box.Min().X(), 1e-6);
  EXPECT_NEAR(5.0 + length, box.Max().X(), 1e-6);
  EXPECT_NEAR(-5.0, box.Min().Y(), 0.25 * length);
  EXPECT_NEAR(5.0, box.Max().Y(), 0.25 * length);
  EXPECT_NEAR(z, box.Min().Z(), 1e-6);
  EXPECT_NEAR(z, box.Max().Z(), 1e-6);

  // A steady field that stays is not sent again.
  const int sent = this->markers->Requests();
  for (int i = 0; i < 5; ++i)
    this->Step(0.5);
  EXPECT_EQ(sent, this->markers->Requests());

  // A wider area and a closer spacing, typed with a point or a comma.
  this->panel->SetExtent("20");
  EXPECT_DOUBLE_EQ(20.0, this->panel->Extent());
  this->panel->SetSpacing("2,5");
  EXPECT_DOUBLE_EQ(2.5, this->panel->Spacing());
  EXPECT_EQ(told + 2, *this->drawingChanges);
  this->Step();
  EXPECT_EQ(9 * 9 * 6, this->Points("arrows"));
  box = Bounds(this->markers->Drawn(this->Ns("arrows")));
  EXPECT_NEAR(-10.0, box.Min().X(), 1e-6);
  EXPECT_NEAR(10.0 + length, box.Max().X(), 1e-6);

  // What is no area or no spacing, or no number, is ignored.
  for (const auto *text : {"-1", "wide", "", "inf"})
    this->panel->SetExtent(text);
  for (const auto *text : {"0", "-2", "close", "nan"})
    this->panel->SetSpacing(text);
  EXPECT_DOUBLE_EQ(20.0, this->panel->Extent());
  EXPECT_DOUBLE_EQ(2.5, this->panel->Spacing());
  EXPECT_EQ(told + 2, *this->drawingChanges);

  // The top speed of the colours.
  this->panel->SetMaxSpeed("2,5");
  EXPECT_DOUBLE_EQ(2.5, this->panel->MaxSpeed());
  for (const auto *text : {"0", "-1", "fast"})
    this->panel->SetMaxSpeed(text);
  EXPECT_DOUBLE_EQ(2.5, this->panel->MaxSpeed());
  EXPECT_EQ(told + 3, *this->drawingChanges);

  // Trails instead: the arrows go, and trails drift in the same area.
  this->panel->SetDisplay("trails");
  EXPECT_EQ("trails", this->panel->CurrentDisplay().toStdString());
  EXPECT_EQ(told + 4, *this->drawingChanges);
  for (int i = 0; i < 10; ++i)
    this->Step(0.1);
  EXPECT_TRUE(this->markers->Drawn(this->Ns("arrows")).empty());
  const auto trails = this->markers->Drawn(this->Ns("trails"));
  ASSERT_FALSE(trails.empty());
  box = Bounds(trails);
  EXPECT_GE(box.Min().X(), -20.0);
  EXPECT_LE(box.Max().X(), 20.0);
  EXPECT_NEAR(z, box.Min().Z(), 1e-6);
  EXPECT_NEAR(z, box.Max().Z(), 1e-6);

  // A display that is none is ignored.
  this->panel->SetDisplay("sideways");
  EXPECT_EQ("trails", this->panel->CurrentDisplay().toStdString());
  EXPECT_EQ(told + 4, *this->drawingChanges);

  // Off: nothing stays on the scene.
  this->panel->SetDisplay("off");
  EXPECT_EQ("off", this->panel->CurrentDisplay().toStdString());
  this->Step(0.1);
  EXPECT_TRUE(this->markers->Drawn(this->Ns("arrows")).empty());
  EXPECT_TRUE(this->markers->Drawn(this->Ns("trails")).empty());

  // And back: the arrows are drawn again, and closing the panel takes them
  // off the scene.
  this->panel->SetDisplay("arrows");
  this->Step(0.1);
  EXPECT_FALSE(this->markers->Drawn(this->Ns("arrows")).empty());
  this->panel.reset();
  EXPECT_TRUE(this->markers->Drawn(this->Ns("arrows")).empty());
}

/////////////////////////////////////////////////
/// The wind's own configuration: the height it is drawn at, the socks, and
/// a sock that is not three numbers is left out.
TEST_F(WindPanelTest, Configuration)
{
  WindPanel plain;
  plain.LoadConfig(nullptr);
  EXPECT_DOUBLE_EQ(3.0, plain.Height());
  EXPECT_TRUE(plain.ShowSocks());
  EXPECT_FALSE(plain.HasSocks());

  WindPanel configured;
  const Config config("<height>6</height><show_socks>false</show_socks>"
      "<sock_height>4</sock_height><wind_sock>9.6 -9.6 1</wind_sock>");
  configured.LoadConfig(config.Element());
  EXPECT_DOUBLE_EQ(6.0, configured.Height());
  EXPECT_FALSE(configured.ShowSocks());
  EXPECT_TRUE(configured.HasSocks());

  WindPanel wrong;
  const Config bad("<wind_sock>on the pad</wind_sock><wind_sock/>"
      "<wind_sock>1 2</wind_sock>");
  wrong.LoadConfig(bad.Element());
  EXPECT_FALSE(wrong.HasSocks());
}

/////////////////////////////////////////////////
/// The wind panel shows the gusts and the reference height too, and Apply
/// sends an edited gust like the speed.
TEST_F(WindPanelTest, ShowsAndSetsTheGusts)
{
  this->Start(10.0, 90.0);
  auto recipe = this->Recipe();
  recipe.params.speed_gust = 1.5;
  recipe.params.speed_gust_time = 3.0;
  recipe.params.direction_gust = 10.0;
  recipe.params.direction_gust_time = 12.0;
  recipe.params.reference_height = 8.0;
  this->ChangeElsewhere(recipe);
  this->Step();
  EXPECT_DOUBLE_EQ(270.0, this->Value("direction")) << "where it comes from";
  EXPECT_DOUBLE_EQ(1.5, this->Value("speedGust"));
  EXPECT_DOUBLE_EQ(3.0, this->Value("speedGustTime"));
  EXPECT_DOUBLE_EQ(10.0, this->Value("directionGust"));
  EXPECT_DOUBLE_EQ(12.0, this->Value("directionGustTime"));
  EXPECT_DOUBLE_EQ(8.0, this->Value("referenceHeight"));

  ASSERT_TRUE(this->ApplyAndWait({{"speed", "10"}, {"speed_gust", "2,5"},
      {"speed_gust_time", "3"}, {"direction_gust", "25"},
      {"direction_gust_time", "12.0"}}));
  ASSERT_EQ(1u, Heard(*this->server));
  const auto msg = this->server->Received().back();
  EXPECT_EQ(2, msg.params().size()) << msg.DebugString();
  EXPECT_DOUBLE_EQ(2.5, Number(msg, "speed_gust"));
  EXPECT_DOUBLE_EQ(25.0, Number(msg, "direction_gust"));
  EXPECT_DOUBLE_EQ(2.5, this->Value("speedGust"));
  EXPECT_DOUBLE_EQ(25.0, this->Value("directionGust"));
}

/////////////////////////////////////////////////
/// A change the server refuses leaves the recipe as it was: after a few
/// seconds without a new one the status line says it was not applied.
TEST_F(WindPanelTest, SaysWhenTheWorldKeptItsValues)
{
  this->Start(10.0, 90.0);
  this->Step();
  // A negative speed: sent as typed, the server's rules are the only ones.
  ASSERT_TRUE(WaitFor([&]()
      {
        return this->Apply({{"speed", "-3"}}) &&
            !StartsWith(this->Status(), "Not sent");
      }));
  EXPECT_EQ("Sending...", this->Status());
  ASSERT_TRUE(WaitFor([&]() { return this->server->Count() == 1u; }));
  EXPECT_DOUBLE_EQ(-3.0, Number(this->server->Received().back(), "speed"));
  this->Step();
  EXPECT_EQ("Sending...", this->Status()) << "it may still come";

  const int told = *this->statusChanges;
  ASSERT_TRUE(this->StepUntil([&]()
      {
        return this->Status() != "Sending...";
      }));
  EXPECT_TRUE(StartsWith(this->Status(), "Not applied")) << this->Status();
  EXPECT_EQ(told + 1, *this->statusChanges);
  EXPECT_DOUBLE_EQ(10.0, this->Value("speed"));
  EXPECT_EQ(1u, this->Recipe().generation);
}

/////////////////////////////////////////////////
/// The wind is drawn at a height above the water and sampled there, so a
/// wind that grows with height shows it; the height is the panel's to
/// change.
TEST_F(WindPanelTest, DrawnAndSampledAtItsHeight)
{
  // One arrow, at the origin, of a wind going east.
  this->Start(10.0, 90.0, "<display>arrows</display><extent>0</extent>");
  auto recipe = this->Recipe();
  recipe.params.reference_height = 10.0;
  recipe.params.roughness_length = 0.01;
  recipe.params.water_level = 0.5;
  this->ChangeElsewhere(recipe);
  wind::WindSampler sampler;
  ASSERT_TRUE(sampler.Sync(this->world->ecm));
  auto speedAt = [&](double _height)
  {
    return sampler.At({0.0, 0.0, 0.5 + _height},
        std::chrono::steady_clock::duration::zero()).Length();
  };
  ASSERT_LT(speedAt(3.0), 9.0) << "slower near the water";
  ASSERT_NEAR(10.0, speedAt(10.0), 1e-6);

  this->Step();
  auto box = Bounds(this->markers->Drawn(this->Ns("arrows")));
  EXPECT_NEAR(3.5, box.Min().Z(), 1e-6);
  EXPECT_NEAR(3.5, box.Max().Z(), 1e-6);
  EXPECT_NEAR(0.0, box.Min().X(), 1e-6);
  EXPECT_NEAR(0.3 * speedAt(3.0), box.Max().X(), 1e-6);

  const int told = *this->drawingChanges;
  this->panel->SetHeight("10,0");
  EXPECT_DOUBLE_EQ(10.0, this->panel->Height());
  EXPECT_EQ(told + 1, *this->drawingChanges);
  this->Step();
  box = Bounds(this->markers->Drawn(this->Ns("arrows")));
  EXPECT_NEAR(10.5, box.Min().Z(), 1e-6);
  EXPECT_NEAR(3.0, box.Max().X(), 1e-6);

  this->panel->SetHeight("high");
  EXPECT_DOUBLE_EQ(10.0, this->panel->Height());
  EXPECT_EQ(told + 1, *this->drawingChanges);
}

/////////////////////////////////////////////////
/// A wind sock flies at each point the configuration places: a pole of the
/// height asked and a cone from its top pointing where the wind goes,
/// straight out in a fresh wind and drooping in still air. The panel turns
/// them off.
TEST_F(WindPanelTest, FliesTheWindSocks)
{
  // From the west, 10 m/s: the socks point east.
  this->Start(10.0, 90.0, "<wind_sock>20 5 1</wind_sock>"
      "<wind_sock>-20 5 0</wind_sock><sock_height>4</sock_height>");
  EXPECT_TRUE(this->panel->HasSocks());
  this->Step();
  auto socks = this->markers->Drawn(this->Ns("socks"));
  ASSERT_EQ(6u, socks.size()) << "a pole and two colours of bands each";

  // The first: its pole from the foot up, its cone 2 m long from the top.
  auto pole = Bounds(socks, 1, 1);
  EXPECT_NEAR(20.0, pole.Center().X(), 1e-6);
  EXPECT_NEAR(5.0, pole.Center().Y(), 1e-6);
  EXPECT_NEAR(1.0, pole.Min().Z(), 1e-6);
  EXPECT_NEAR(5.0, pole.Max().Z(), 1e-6);
  auto cone = Bounds(socks, 2, 3);
  EXPECT_NEAR(20.0, cone.Min().X(), 1e-6);
  EXPECT_NEAR(22.0, cone.Max().X(), 1e-6);
  EXPECT_NEAR(5.0, cone.Center().Y(), 1e-6);
  EXPECT_NEAR(5.0, cone.Center().Z(), 1e-6) << "straight out";
  // The second, on a pole of the same height from its own foot.
  cone = Bounds(socks, 5, 6);
  EXPECT_NEAR(-20.0, cone.Min().X(), 1e-6);
  EXPECT_NEAR(-18.0, cone.Max().X(), 1e-6);
  EXPECT_NEAR(4.0, cone.Center().Z(), 1e-6);

  // They are drawn ten times a second of simulation time, no more.
  int sent = this->markers->Sent(this->Ns("socks"));
  this->Step(0.05);
  EXPECT_EQ(sent, this->markers->Sent(this->Ns("socks")));
  this->Step(0.05);
  EXPECT_EQ(sent + 6, this->markers->Sent(this->Ns("socks")));

  // The wind turns to come from the north: they point south.
  auto recipe = this->Recipe();
  recipe.params.direction = 0.0;
  this->ChangeElsewhere(recipe);
  this->Step(0.1);
  cone = Bounds(this->markers->Drawn(this->Ns("socks")), 2, 3);
  EXPECT_NEAR(3.0, cone.Min().Y(), 1e-6);
  EXPECT_NEAR(5.0, cone.Max().Y(), 1e-6);
  EXPECT_NEAR(20.0, cone.Center().X(), 1e-6);

  // Still air: they hang, 80 degrees down, the way they last pointed.
  recipe.params.speed = 0.0;
  this->ChangeElsewhere(recipe);
  this->Step(0.1);
  cone = Bounds(this->markers->Drawn(this->Ns("socks")), 2, 3);
  EXPECT_NEAR(5.0 - 2.0 * std::sin(GZ_DTOR(80.0)), cone.Min().Z(), 0.1);
  EXPECT_NEAR(5.0 - 2.0 * std::cos(GZ_DTOR(80.0)), cone.Min().Y(), 0.1);
  EXPECT_NEAR(20.0, cone.Center().X(), 1e-6);

  // Simulation time going back, a reset, draws them at once.
  sent = this->markers->Sent(this->Ns("socks"));
  this->Step(-0.25);
  EXPECT_EQ(sent + 6, this->markers->Sent(this->Ns("socks")));

  // Off: they are taken off the scene, and on again.
  const int told = *this->drawingChanges;
  this->panel->SetShowSocks(false);
  EXPECT_FALSE(this->panel->ShowSocks());
  EXPECT_EQ(told + 1, *this->drawingChanges);
  this->Step(0.1);
  EXPECT_TRUE(this->markers->Drawn(this->Ns("socks")).empty());
  this->panel->SetShowSocks(true);
  this->Step(0.1);
  EXPECT_EQ(6u, this->markers->Drawn(this->Ns("socks")).size());

  // No wind in the world: no socks.
  this->world->ecm.RemoveComponent<components::Windfield>(
      this->world->entity);
  this->Step(0.1);
  EXPECT_TRUE(this->markers->Drawn(this->Ns("socks")).empty());
}

/////////////////////////////////////////////////
/// On the vehicles: the apparent wind, a solid arrow 2 m above each, the
/// wind there less the vehicle's velocity over the ground, half a metre per
/// m/s.
TEST_F(WindPanelTest, DrawsTheApparentWindOnTheVehicles)
{
  // From the west, 10 m/s, on a boat at rest: 5 m of arrow to the east.
  this->Start(10.0, 90.0, "<on_vehicles>true</on_vehicles>");
  this->world->AddVehicle("boat", math::Pose3d(10, -3, 0.2, 0, 0, 0));
  this->Step();
  auto arrow = this->markers->Drawn(this->Ns("vessels"));
  ASSERT_FALSE(arrow.empty());
  EXPECT_EQ(2 * 3 * 2 * 3, this->Points("vessels"))
      << "one arrow, flat and upright, three triangles each, both faces";
  auto box = Bounds(arrow);
  EXPECT_NEAR(10.0, box.Min().X(), 1e-6);
  EXPECT_NEAR(15.0, box.Max().X(), 1e-6);
  EXPECT_NEAR(-3.0, box.Center().Y(), 1e-6);
  EXPECT_NEAR(2.2, box.Center().Z(), 1e-6);

  // Under way downwind at 4 m/s it feels 6 m/s: 3 m of arrow.
  this->world->MoveVehicle("boat", math::Pose3d(14, -3, 0.2, 0, 0, 0));
  this->Step(1.0);
  box = Bounds(this->markers->Drawn(this->Ns("vessels")));
  EXPECT_NEAR(14.0, box.Min().X(), 1e-6);
  EXPECT_NEAR(17.0, box.Max().X(), 1e-6);

  // Ten times a second of simulation time, no more.
  const int sent = this->markers->Sent(this->Ns("vessels"));
  this->Step(0.05);
  EXPECT_EQ(sent, this->markers->Sent(this->Ns("vessels")));

  // Off: the arrow goes. On again, the boat is taken as at rest.
  const int told = *this->drawingChanges;
  this->panel->SetOnVehicles(false);
  EXPECT_FALSE(this->panel->OnVehicles());
  EXPECT_EQ(told + 1, *this->drawingChanges);
  this->Step(0.1);
  EXPECT_TRUE(this->markers->Drawn(this->Ns("vessels")).empty());
  this->panel->SetOnVehicles(true);
  EXPECT_TRUE(this->panel->OnVehicles());
  this->Step(0.1);
  box = Bounds(this->markers->Drawn(this->Ns("vessels")));
  EXPECT_NEAR(14.0, box.Min().X(), 1e-6);
  EXPECT_NEAR(19.0, box.Max().X(), 1e-6);
}

/////////////////////////////////////////////////
/// The ocean current panel shows the water level and the parameters the
/// model owns, and Apply sends an edited water level.
TEST_F(OceanCurrentPanelTest, ShowsTheWaterLevelAndTheModelsParameters)
{
  this->Start(0.5, 90.0);
  auto recipe = this->Recipe();
  recipe.params.water_level = -0.25;
  recipe.params.extra["source"] = "grid.nc";
  recipe.params.extra["depth_scale"] = "20";
  this->ChangeElsewhere(recipe);
  this->Step();
  EXPECT_DOUBLE_EQ(90.0, this->Value("direction")) << "where it sets towards";
  EXPECT_DOUBLE_EQ(-0.25, this->Value("waterLevel"));
  EXPECT_EQ("depth_scale = 20\nsource = grid.nc",
      this->panel->Current()["parameters"].toString().toStdString());

  ASSERT_TRUE(this->ApplyAndWait({{"speed", "0.5"}, {"water_level", "1,5"}}));
  ASSERT_EQ(1u, Heard(*this->server));
  const auto msg = this->server->Received().back();
  EXPECT_EQ(1, msg.params().size()) << msg.DebugString();
  EXPECT_DOUBLE_EQ(1.5, Number(msg, "water_level"));
  EXPECT_DOUBLE_EQ(1.5, this->Value("waterLevel"));
}

/////////////////////////////////////////////////
/// On the vehicles: the water past the hull, a solid arrow 1 m above each,
/// the current there less the vehicle's velocity over the ground, so a
/// moored boat shows the whole current and one drifting with it none; and
/// its track over the ground and a line along its heading.
TEST_F(OceanCurrentPanelTest, DrawsTheWaterPastTheHullAndTheTrack)
{
  // Setting east at 0.5 m/s past a moored boat that points north: 2 m of
  // arrow to the east, a metre up.
  this->Start(0.5, 90.0, "<on_vehicles>true</on_vehicles>");
  this->world->AddVehicle("boat",
      math::Pose3d(10, -3, 0, 0, 0, GZ_DTOR(90.0)));
  this->Step();
  auto drawn = this->markers->Drawn(this->Ns("vessels"));
  auto arrow = Bounds(drawn, 1, 100);
  EXPECT_NEAR(10.0, arrow.Min().X(), 1e-6);
  EXPECT_NEAR(12.0, arrow.Max().X(), 1e-6);
  EXPECT_NEAR(-3.0, arrow.Center().Y(), 1e-6);
  EXPECT_NEAR(1.0, arrow.Center().Z(), 1e-6);
  // The heading: 3 m along the boat's x, just above the water.
  auto lines = Bounds(drawn, 101, 200);
  EXPECT_NEAR(10.0, lines.Min().X(), 1e-6);
  EXPECT_NEAR(10.0, lines.Max().X(), 1e-6);
  EXPECT_NEAR(-3.0, lines.Min().Y(), 1e-6);
  EXPECT_NEAR(0.0, lines.Max().Y(), 1e-6);
  EXPECT_NEAR(0.12, lines.Min().Z(), 1e-6);
  EXPECT_NEAR(0.12, lines.Max().Z(), 1e-6);

  // Ten times a second of simulation time, no more.
  const int sent = this->markers->Sent(this->Ns("vessels"));
  this->Step(0.05);
  EXPECT_EQ(sent, this->markers->Sent(this->Ns("vessels")));

  // Let go, it drifts with the water: no arrow, and a track behind it.
  this->world->MoveVehicle("boat",
      math::Pose3d(10.5, -3, 0, 0, 0, GZ_DTOR(90.0)));
  this->Step(0.95);
  drawn = this->markers->Drawn(this->Ns("vessels"));
  EXPECT_FALSE(drawn.empty());
  EXPECT_TRUE(drawn.lower_bound(101) == drawn.begin())
      << "no water past a hull that drifts with it";
  lines = Bounds(drawn, 101, 200);
  EXPECT_NEAR(10.0, lines.Min().X(), 1e-6) << "where it was";
  EXPECT_NEAR(10.5, lines.Max().X(), 1e-6);

  // Off: nothing of the vehicles stays on the scene.
  const int told = *this->drawingChanges;
  this->panel->SetOnVehicles(false);
  EXPECT_FALSE(this->panel->OnVehicles());
  EXPECT_EQ(told + 1, *this->drawingChanges);
  this->Step(0.1);
  EXPECT_TRUE(this->markers->Drawn(this->Ns("vessels")).empty());

  // On again, the boat is taken as at rest: the whole current.
  this->panel->SetOnVehicles(true);
  this->Step(0.1);
  arrow = Bounds(this->markers->Drawn(this->Ns("vessels")), 1, 100);
  EXPECT_NEAR(10.5, arrow.Min().X(), 1e-6);
  EXPECT_NEAR(12.5, arrow.Max().X(), 1e-6);
}

/////////////////////////////////////////////////
int main(int _argc, char **_argv)
{
  return RunPanelTests(_argc, _argv);
}
