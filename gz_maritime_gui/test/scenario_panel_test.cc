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
// The scenario panel itself, without QML or a display: its presets, what a
// click sends on the two fields' `set` topics, what its status line says,
// the demo stepping through the presets in simulation time, and the field
// panels told that a preset steers their field.

#include <gtest/gtest.h>

#include <gz/msgs/param.pb.h>

#include <chrono>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include <QString>
#include <QStringList>

#include <gz/sim/System.hh>
#include <gz/sim/components/OceanCurrentfield.hh>
#include <gz/sim/components/Windfield.hh>

#include "OceanCurrentPanel.hh"
#include "ScenarioPanel.hh"
#include "WindPanel.hh"
#include "panel_test.hh"

using namespace gz;
using namespace sim;
using namespace maritime_gui;
using namespace maritime_gui::test;
using std::chrono::milliseconds;

namespace
{
/// \brief Presets of the test's own, a step or two of steering from the
/// world the tests start in: the first sets both fields and the gusts, the
/// second the current alone, the third the wind alone.
const char kPresets[] =
    "<preset name='Breeze' dwell='5'>"
    "  <current speed='0.3' direction='45'/>"
    "  <wind speed='3' direction='200' speed_gust='0.5' direction_gust='5'/>"
    "</preset>"
    "<preset name='Turn of the tide' dwell='10'>"
    "  <current speed='0.2' direction='54'/>"
    "</preset>"
    "<preset name='Lull' dwell='2'>"
    "  <wind speed='1.5' direction='200'/>"
    "</preset>";

/// \brief A preset whose current is seconds of steering away.
const char kFarPreset[] =
    "<preset name='Spring tide'>"
    "  <current speed='20' direction='45'/>"
    "</preset>";

/// \brief The scenario panel in a world of the test's own: the GUI's ECM
/// with a current of 0.2 m/s setting 045 and a wind of 2 m/s from 200, and
/// whoever listens on each field's `set` topic, which does with a message
/// what the server does.
class ScenarioPanelTest : public PanelFixture
{
  /// \brief Build the world, the servers and the panel.
  /// \param[in] _config The panel's configuration.
  /// \param[in] _current Whether the world has an ocean current.
  /// \param[in] _wind Whether the world has a wind.
  protected: void Start(const std::string &_config, bool _current = true,
                        bool _wind = true)
  {
    const auto *info = testing::UnitTest::GetInstance()->current_test_info();
    this->world = std::make_unique<GuiWorld>(
        std::string("scenario_") + info->name());
    if (_current)
      this->AddCurrent();
    if (_wind)
      this->AddWind();
    const std::string prefix = "/world/" + this->world->name;
    this->currentServer =
        std::make_unique<ParamRecorder>(prefix + "/ocean_current/set");
    this->windServer = std::make_unique<ParamRecorder>(prefix + "/wind/set");

    this->panel = std::make_unique<ScenarioPanel>();
    this->changes = Count(this->panel.get(), &ScenarioPanel::StateChanged);
    const Config config(_config);
    this->panel->LoadConfig(config.Element());
  }

  /// \brief Give the world its ocean current: 0.2 m/s setting 045.
  protected: void AddCurrent()
  {
    ocean_current::OceanCurrentfieldData recipe;
    recipe.generation = 1;
    recipe.params.speed = 0.2;
    recipe.params.direction = 45.0;
    this->world->ecm.CreateComponent(this->world->entity,
        components::OceanCurrentfield(recipe));
  }

  /// \brief Give the world its wind: 2 m/s from 200.
  protected: void AddWind()
  {
    wind::WindfieldData recipe;
    recipe.generation = 1;
    recipe.params.speed = 2.0;
    recipe.params.direction = 200.0;
    this->world->ecm.CreateComponent(this->world->entity,
        components::Windfield(recipe));
  }

  /// \brief The ocean current as the world has it.
  /// \return Its parameters.
  protected: ocean_current::OceanCurrentParameters Current() const
  {
    return this->world->ecm.Component<components::OceanCurrentfield>(
        this->world->entity)->Data().params;
  }

  /// \brief The wind as the world has it.
  /// \return Its parameters.
  protected: wind::WindParameters Wind() const
  {
    return this->world->ecm.Component<components::Windfield>(
        this->world->entity)->Data().params;
  }

  // Documentation inherited.
  protected: void UpdatePanel(const UpdateInfo &_info) override
  {
    this->panel->Update(_info, this->world->ecm);
  }

  // Documentation inherited.
  protected: void Serve() override
  {
    if (this->currentServer)
    {
      test::Serve<components::OceanCurrentfield>(*this->currentServer,
                                                 *this->world);
    }
    if (this->windServer)
      test::Serve<components::Windfield>(*this->windServer, *this->world);
  }

  /// \brief The status line.
  /// \return Its text.
  protected: std::string Status() const
  {
    return this->panel->Status().toStdString();
  }

  /// \brief The presets' names, as the panel's buttons have them.
  /// \return The names, in order.
  protected: std::vector<std::string> Names() const
  {
    std::vector<std::string> names;
    for (const auto &name : this->panel->Presets())
      names.push_back(name.toStdString());
    return names;
  }

  /// \brief The world as the GUI has it.
  protected: std::unique_ptr<GuiWorld> world;

  /// \brief Whoever listens on each field's `set` topic.
  protected: std::unique_ptr<ParamRecorder> currentServer;
  protected: std::unique_ptr<ParamRecorder> windServer;

  /// \brief How often the panel said its state changed.
  protected: std::shared_ptr<int> changes;

  /// \brief The panel.
  protected: std::unique_ptr<ScenarioPanel> panel;
};

/// \brief The names of the presets built in.
const std::vector<std::string> kBuiltIn{
    "Calm", "Tidal ebb", "Fresh breeze", "Squall"};
}  // namespace

/////////////////////////////////////////////////
/// With no configuration the panel has the four presets built in, none
/// applied and no demo; presets of the configuration's own replace them,
/// and `<demo>` starts the demo.
TEST_F(ScenarioPanelTest, Configuration)
{
  ScenarioPanel plain;
  const auto told = Count(&plain, &ScenarioPanel::StateChanged);
  plain.LoadConfig(nullptr);
  EXPECT_EQ(1, *told) << "the QML was built before the configuration";
  EXPECT_EQ("Scenarios", plain.Title());
  EXPECT_EQ(4, plain.Presets().size());
  EXPECT_EQ(-1, plain.Active());
  EXPECT_FALSE(plain.DemoRunning());

  this->Start("");
  EXPECT_EQ(kBuiltIn, this->Names());

  this->Start(std::string(kPresets) + "<demo>true</demo>");
  EXPECT_EQ((std::vector<std::string>{"Breeze", "Turn of the tide", "Lull"}),
            this->Names());
  EXPECT_TRUE(this->panel->DemoRunning());
  EXPECT_EQ(-1, this->panel->Active()) << "until a field is there to steer";

  // A preset needs a name and a field: with none that does, the built in
  // ones stay.
  this->Start("<preset dwell='3'><wind speed='1' direction='0'/></preset>"
      "<preset name='Nothing'/><demo>false</demo>");
  EXPECT_EQ(kBuiltIn, this->Names());
  EXPECT_FALSE(this->panel->DemoRunning());
}

/////////////////////////////////////////////////
/// A click steers both fields to the preset the way the compasses do, in
/// steps on each field's `set` topic that end on the preset's values, and
/// sets the wind's gusts at once; the status line names the preset.
TEST_F(ScenarioPanelTest, AClickSteersBothFields)
{
  this->Start(kPresets);
  this->Step();
  EXPECT_EQ("", this->Status()) << "nothing asked yet";
  EXPECT_EQ(-1, this->panel->Active());

  const int told = *this->changes;
  const auto start = std::chrono::steady_clock::now();
  this->panel->ApplyPreset(0);
  EXPECT_EQ(0, this->panel->Active());
  EXPECT_EQ("Steering to Breeze...", this->Status());
  EXPECT_GT(*this->changes, told);
  ASSERT_TRUE(this->StepUntil([&]()
      {
        return this->Status() == "Breeze." &&
            this->Current().speed == 0.3 && this->Wind().speed == 3.0;
      })) << this->Status();
  EXPECT_GE(std::chrono::steady_clock::now() - start, milliseconds(100))
      << "faster than the fields' rates";

  // The gusts first, in one message of their own; then the wind in steps
  // of 0.5 m/s, from 2 m/s to the preset's 3 m/s.
  const auto wind = this->windServer->Received();
  ASSERT_GE(wind.size(), 3u);
  EXPECT_EQ(2, wind.front().params().size()) << wind.front().DebugString();
  EXPECT_DOUBLE_EQ(0.5, Number(wind.front(), "speed_gust"));
  EXPECT_DOUBLE_EQ(5.0, Number(wind.front(), "direction_gust"));
  EXPECT_NEAR(2.5, Number(wind[1], "speed"), 1e-9);
  EXPECT_DOUBLE_EQ(3.0, Number(wind.back(), "speed"));
  EXPECT_DOUBLE_EQ(200.0, Number(wind.back(), "direction"));
  EXPECT_EQ(2, wind.back().params().size()) << wind.back().DebugString();

  // The current in steps of 0.05 m/s, from 0.2 m/s to the preset's 0.3.
  const auto current = this->currentServer->Received();
  ASSERT_GE(current.size(), 2u);
  EXPECT_NEAR(0.25, Number(current.front(), "speed"), 1e-9);
  EXPECT_DOUBLE_EQ(0.3, Number(current.back(), "speed"));
  EXPECT_DOUBLE_EQ(45.0, Number(current.back(), "direction"));

  // The world took all of it.
  EXPECT_DOUBLE_EQ(0.5, this->Wind().speed_gust);
  EXPECT_DOUBLE_EQ(5.0, this->Wind().direction_gust);
  EXPECT_DOUBLE_EQ(200.0, this->Wind().direction);
  EXPECT_DOUBLE_EQ(45.0, this->Current().direction);

  // Arrived: nothing more is sent, and the status stays.
  this->StepForAWhile();
  EXPECT_EQ(wind.size(), Heard(*this->windServer));
  EXPECT_EQ(current.size(), Heard(*this->currentServer));
  EXPECT_EQ("Breeze.", this->Status());
}

/////////////////////////////////////////////////
/// A preset steers only what it names: one with a current alone leaves the
/// wind and its gusts, and the other way round. A preset that is none is
/// ignored.
TEST_F(ScenarioPanelTest, APresetSteersOnlyWhatItNames)
{
  this->Start(kPresets);
  this->Step();

  // The current alone, turned 9 degrees: one step.
  this->panel->ApplyPreset(1);
  EXPECT_EQ(1, this->panel->Active());
  EXPECT_EQ("Steering to Turn of the tide...", this->Status());
  ASSERT_TRUE(this->StepUntil([&]()
      {
        return this->Status() == "Turn of the tide." &&
            this->Current().direction == 54.0;
      })) << this->Status();
  ASSERT_EQ(1u, Heard(*this->currentServer));

  // The wind alone, without gusts: one step.
  this->panel->ApplyPreset(2);
  EXPECT_EQ(2, this->panel->Active());
  ASSERT_TRUE(this->StepUntil([&]()
      {
        return this->Status() == "Lull." && this->Wind().speed == 1.5;
      })) << this->Status();
  // That step is all the wind's server ever got, so the first preset sent
  // it nothing; and the current's server got nothing more.
  this->StepForAWhile();
  ASSERT_EQ(1u, Heard(*this->windServer));
  EXPECT_EQ(2, this->windServer->Received().back().params().size());
  EXPECT_EQ(1u, Heard(*this->currentServer));

  const int told = *this->changes;
  this->panel->ApplyPreset(-1);
  this->panel->ApplyPreset(3);
  EXPECT_EQ(2, this->panel->Active());
  EXPECT_EQ(told, *this->changes);
  EXPECT_EQ("Lull.", this->Status());
}

/////////////////////////////////////////////////
/// In a world with one field only, a preset steers that one; in a world
/// with neither the panel says so and sends nothing.
TEST_F(ScenarioPanelTest, SteersTheFieldsTheWorldHas)
{
  this->Start(kPresets, true, false);
  this->Step();
  this->panel->ApplyPreset(0);
  EXPECT_EQ("Steering to Breeze...", this->Status());
  ASSERT_TRUE(this->StepUntil([&]()
      {
        return this->Status() == "Breeze." && this->Current().speed == 0.3;
      })) << this->Status();
  this->StepForAWhile();
  EXPECT_EQ(0u, Heard(*this->windServer)) << "no wind to set";

  this->Start(kPresets, false, false);
  EXPECT_EQ("This world has no ocean current or wind system.",
            this->Status());
  this->Step();
  this->panel->ApplyPreset(0);
  this->StepForAWhile();
  EXPECT_EQ("This world has no ocean current or wind system.",
            this->Status());
  EXPECT_EQ(0u, Heard(*this->currentServer));
  EXPECT_EQ(0u, Heard(*this->windServer));
}

/////////////////////////////////////////////////
/// When a field moves to a value the panel did not send, the steering
/// stops and the status line says the preset stopped.
TEST_F(ScenarioPanelTest, StopsWhenAFieldIsChangedElsewhere)
{
  this->Start(kFarPreset);
  this->Step();
  this->panel->ApplyPreset(0);
  // Its first step lands on the world.
  ASSERT_TRUE(this->StepUntil([&]()
      {
        return this->Current().speed > 0.2;
      }));
  this->Step();
  EXPECT_EQ("Steering to Spring tide...", this->Status());

  // Someone else sets the current; the server no longer has its turn, so
  // nothing of the panel's own lands after it.
  auto recipe = this->world->ecm.Component<components::OceanCurrentfield>(
      this->world->entity)->Data();
  recipe.params.speed = 0.125;
  ++recipe.generation;
  this->world->ecm.SetComponentData<components::OceanCurrentfield>(
      this->world->entity, recipe);
  const int told = *this->changes;
  this->Update();
  EXPECT_EQ("Spring tide stopped: a field was changed elsewhere.",
            this->Status());
  EXPECT_GT(*this->changes, told);
  const std::size_t sent = Heard(*this->currentServer);
  const auto end = std::chrono::steady_clock::now() + milliseconds(250);
  WaitFor([&]()
      {
        this->Update();
        return std::chrono::steady_clock::now() >= end;
      });
  EXPECT_EQ(sent, Heard(*this->currentServer)) << "it left the field there";

  // A click again steers again.
  this->panel->ApplyPreset(0);
  EXPECT_EQ("Steering to Spring tide...", this->Status());
}

/////////////////////////////////////////////////
/// With nobody on a field's topic, the status line says the change was not
/// sent: the gusts at the click, the last step of the steering after it.
TEST_F(ScenarioPanelTest, SaysWhenNothingListens)
{
  this->Start(kPresets);
  this->windServer.reset();
  this->Step();
  this->panel->ApplyPreset(0);
  EXPECT_EQ("Steering to Breeze... "
            "Not sent: nothing is listening on the topic yet.",
            this->Status());
  ASSERT_TRUE(this->StepUntil([&]()
      {
        return this->Current().speed == 0.3 &&
            !StartsWith(this->Status(), "Steering");
      })) << this->Status();
  EXPECT_EQ("Breeze. Not sent: nothing is listening on the topic yet.",
            this->Status());
  EXPECT_DOUBLE_EQ(2.0, this->Wind().speed) << "nobody heard";
}

/////////////////////////////////////////////////
/// The demo steps through the presets in order, staying on each for its
/// dwell in simulation time, starts again after the last and from the
/// first when the world is reset; a world that does not move does not move
/// it.
TEST_F(ScenarioPanelTest, TheDemoStepsThroughThePresets)
{
  this->Start(kPresets);
  this->Step();
  EXPECT_FALSE(this->panel->DemoRunning());

  const int told = *this->changes;
  this->panel->SetDemo(true);
  EXPECT_TRUE(this->panel->DemoRunning());
  EXPECT_EQ(told + 1, *this->changes);
  EXPECT_EQ("Demo running.", this->Status());
  EXPECT_EQ(-1, this->panel->Active());

  // The first preset at once, for its 5 s.
  this->Step();
  EXPECT_EQ(0, this->panel->Active());
  EXPECT_EQ("Steering to Breeze... Demo running.", this->Status());
  this->Step(4.5);
  EXPECT_EQ(0, this->panel->Active());
  // Paused: simulation time stays, and so does the demo.
  for (int i = 0; i < 5; ++i)
    this->Step();
  EXPECT_EQ(0, this->panel->Active());
  // The second for its 10 s, the third for its 2 s, and round again.
  this->Step(1.0);
  EXPECT_EQ(1, this->panel->Active());
  this->Step(9.0);
  EXPECT_EQ(1, this->panel->Active());
  this->Step(1.5);
  EXPECT_EQ(2, this->panel->Active());
  this->Step(1.0);
  EXPECT_EQ(2, this->panel->Active());
  this->Step(1.5);
  EXPECT_EQ(0, this->panel->Active());
  this->Step(6.0);
  EXPECT_EQ(1, this->panel->Active());

  // The world is reset: from the first again.
  this->Step(-20.0);
  EXPECT_EQ(0, this->panel->Active());

  // Stopped, it stays on the preset it was on and steers to no other.
  this->panel->SetDemo(false);
  EXPECT_FALSE(this->panel->DemoRunning());
  this->Step(100.0);
  EXPECT_EQ(0, this->panel->Active());
  EXPECT_FALSE(this->Status().find("Demo running.") != std::string::npos)
      << this->Status();

  // Started again, it starts from the first preset, whatever was applied.
  this->panel->ApplyPreset(2);
  this->panel->SetDemo(true);
  this->Step(1.0);
  EXPECT_EQ(0, this->panel->Active());
}

/////////////////////////////////////////////////
/// A demo started with the world waits for a field to steer, so its first
/// preset is not spent on a world that is not there yet.
TEST_F(ScenarioPanelTest, TheDemoWaitsForAField)
{
  this->Start(std::string(kPresets) + "<demo>true</demo>", false, false);
  for (int i = 0; i < 5; ++i)
    this->Step(10.0);
  EXPECT_TRUE(this->panel->DemoRunning());
  EXPECT_EQ(-1, this->panel->Active());
  EXPECT_EQ("This world has no ocean current or wind system.",
            this->Status());

  // The GUI's state arrives: the first preset, for its whole dwell.
  const int told = *this->changes;
  this->AddCurrent();
  this->Step(10.0);
  EXPECT_EQ(0, this->panel->Active());
  EXPECT_GT(*this->changes, told);
  EXPECT_EQ("Steering to Breeze... Demo running.", this->Status());
  this->Step(4.5);
  EXPECT_EQ(0, this->panel->Active());
  this->Step(1.0);
  EXPECT_EQ(1, this->panel->Active());
}

/////////////////////////////////////////////////
/// A preset tells each field's panel that it steers that field, so an edit
/// typed there and never applied is dropped; a panel whose field the preset
/// leaves alone is told nothing.
TEST_F(ScenarioPanelTest, TellsTheFieldPanelsItSteers)
{
  this->Start(kPresets);
  // The field panels, as the GUI loads them beside the scenario panel.
  WindPanel windPanel;
  OceanCurrentPanel currentPanel;
  windPanel.LoadConfig(nullptr);
  currentPanel.LoadConfig(nullptr);
  const auto windStale = Count(&windPanel, &WindPanel::EditsStale);
  const auto currentStale =
      Count(&currentPanel, &OceanCurrentPanel::EditsStale);
  this->Step();

  this->panel->ApplyPreset(0);
  EXPECT_EQ(1, *windStale);
  EXPECT_EQ(1, *currentStale);
  this->panel->ApplyPreset(1);
  EXPECT_EQ(1, *windStale) << "that preset has no wind";
  EXPECT_EQ(2, *currentStale);
  this->panel->ApplyPreset(2);
  EXPECT_EQ(2, *windStale);
  EXPECT_EQ(2, *currentStale) << "that preset has no current";
}

/////////////////////////////////////////////////
int main(int _argc, char **_argv)
{
  return RunPanelTests(_argc, _argv);
}
