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
#ifndef GZ_SIM_MARITIME_GUI_TEST_PANEL_TEST_HH_
#define GZ_SIM_MARITIME_GUI_TEST_PANEL_TEST_HH_

// What the tests of the panels share. A test builds the panel itself, with
// no QML, and calls what the GUI calls: LoadConfig, Update with an ECM of
// its own, and the methods and properties the panel's QML uses. A
// gz-gui application on Qt's offscreen platform stands behind it, so the
// panels find a main window and no window opens on a screen. A subscriber
// in this process stands for the server of a `set` topic, and a service in
// this process for MarkerManager.

#include <gtest/gtest.h>
#include <tinyxml2.h>
#include <unistd.h>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/marker.pb.h>
#include <gz/msgs/marker_v.pb.h>
#include <gz/msgs/param.pb.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <QObject>

#include <gz/gui/Application.hh>
#include <gz/math/AxisAlignedBox.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/World.hh>
#include <gz/transport/Node.hh>

namespace gz::sim::maritime_gui::test
{
/// \brief Run the tests of a panel behind a gz-gui application that shows
/// nothing: Qt's offscreen platform, whatever the environment says, and a
/// transport partition of this process alone.
/// \param[in] _argc Number of arguments.
/// \param[in] _argv The arguments.
/// \return What RUN_ALL_TESTS returns.
inline int RunPanelTests(int _argc, char **_argv)
{
  setenv("QT_QPA_PLATFORM", "offscreen", 1);
  const std::string partition =
      "gz_maritime_gui_panel_test_" + std::to_string(getpid());
  setenv("GZ_PARTITION", partition.c_str(), 1);
  testing::InitGoogleTest(&_argc, _argv);
  gui::Application app(_argc, _argv);
  return RUN_ALL_TESTS();
}

/// \brief Wait for a check to pass, looking again every few milliseconds.
/// \param[in] _check The check.
/// \param[in] _timeout How long to wait at most.
/// \return True if it passed in time.
inline bool WaitFor(const std::function<bool()> &_check,
    std::chrono::milliseconds _timeout = std::chrono::seconds(20))
{
  const auto end = std::chrono::steady_clock::now() + _timeout;
  while (!_check())
  {
    if (std::chrono::steady_clock::now() >= end)
      return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return true;
}

/// \brief Wait until every message published in this process so far has
/// reached its subscribers in this process. gz-transport hands the messages
/// of a process to its own subscribers from one queue, in the order they
/// were published, so once a message published now has come, so have those
/// before it: what a panel sent, and what it did not, is then known.
/// \return True if it came in time.
inline bool Delivered()
{
  const std::string topic = "/panel_test/delivered";
  std::atomic<bool> came{false};
  transport::Node node;
  std::function<void(const msgs::Boolean &)> cb =
      [&came](const msgs::Boolean &)
      {
        came = true;
      };
  if (!node.Subscribe(topic, cb))
    return false;
  auto pub = node.Advertise<msgs::Boolean>(topic);
  return pub.Publish(msgs::Boolean()) && WaitFor([&came]()
      {
        return came.load();
      });
}

/// \brief Whether a text starts with another.
/// \param[in] _text The text.
/// \param[in] _start What it should start with.
/// \return True if it does.
inline bool StartsWith(const std::string &_text, const std::string &_start)
{
  return _text.rfind(_start, 0) == 0u;
}

/// \brief A plugin's configuration, as the GUI hands it to LoadConfig.
class Config
{
  /// \brief Constructor.
  /// \param[in] _children The plugin element's children, as XML.
  public: explicit Config(const std::string &_children)
  {
    const std::string xml = "<plugin>" + _children + "</plugin>";
    EXPECT_EQ(tinyxml2::XML_SUCCESS, this->doc.Parse(xml.c_str())) << xml;
  }

  /// \brief The plugin element.
  /// \return The element.
  public: const tinyxml2::XMLElement *Element() const
  {
    return this->doc.RootElement();
  }

  /// \brief The document that owns the element.
  private: tinyxml2::XMLDocument doc;
};

/// \brief Count how often an object emits a signal.
/// \param[in] _sender The object.
/// \param[in] _signal The signal.
/// \return The count so far, kept up to date.
template<typename SenderT, typename SignalT>
std::shared_ptr<int> Count(SenderT *_sender, SignalT _signal)
{
  auto count = std::make_shared<int>(0);
  QObject::connect(_sender, _signal, _sender, [count]() { ++*count; });
  return count;
}

/// \brief Keeps what comes on a gz.msgs.Param topic: stands for whoever
/// listens to a `set` topic.
class ParamRecorder
{
  /// \brief Constructor.
  /// \param[in] _topic The topic.
  public: explicit ParamRecorder(const std::string &_topic)
  {
    EXPECT_TRUE(this->node.Subscribe(_topic, &ParamRecorder::OnMsg, this));
  }

  /// \brief A message came.
  /// \param[in] _msg The message.
  public: void OnMsg(const msgs::Param &_msg)
  {
    const std::lock_guard<std::mutex> lock(this->mutex);
    this->received.push_back(_msg);
  }

  /// \brief The messages so far, oldest first.
  /// \return A copy.
  public: std::vector<msgs::Param> Received()
  {
    const std::lock_guard<std::mutex> lock(this->mutex);
    return this->received;
  }

  /// \brief How many messages came so far.
  /// \return The count.
  public: std::size_t Count()
  {
    const std::lock_guard<std::mutex> lock(this->mutex);
    return this->received.size();
  }

  /// \brief The messages that came since the last call, oldest first.
  /// \return The messages.
  public: std::vector<msgs::Param> TakeNew()
  {
    const std::lock_guard<std::mutex> lock(this->mutex);
    const std::vector<msgs::Param> out(
        this->received.begin() + static_cast<std::ptrdiff_t>(this->taken),
        this->received.end());
    this->taken = this->received.size();
    return out;
  }

  /// \brief The messages.
  private: std::vector<msgs::Param> received;

  /// \brief How many of them TakeNew has handed out.
  private: std::size_t taken{0};

  /// \brief Guards them.
  private: std::mutex mutex;

  /// \brief Transport node. Last, so it is destroyed first.
  private: transport::Node node;
};

/// \brief How many messages whoever listens on a topic has heard, of all
/// that were published so far.
/// \param[in,out] _topic The topic.
/// \return The count.
inline std::size_t Heard(ParamRecorder &_topic)
{
  EXPECT_TRUE(Delivered());
  return _topic.Count();
}

/// \brief A number of a `set` message.
/// \param[in] _msg The message.
/// \param[in] _key The key.
/// \return Its value; NaN when the message has no such number.
inline double Number(const msgs::Param &_msg, const std::string &_key)
{
  const auto it = _msg.params().find(_key);
  if (it == _msg.params().end() || it->second.type() != msgs::Any::DOUBLE)
    return std::numeric_limits<double>::quiet_NaN();
  return it->second.double_value();
}

/// \brief The markers a drawing has on the scene, by id.
using Drawing = std::map<std::uint64_t, msgs::Marker>;

/// \brief Stands for MarkerManager: serves its array service and keeps the
/// scene, the markers added and not deleted since, by namespace and id. The
/// service is in this process, so gz-transport answers a request to it
/// before Request returns, and what a panel's update drew is known right
/// after it.
class FakeMarkerManager
{
  /// \brief Constructor.
  /// \param[in] _service The marker service; the array service is it with
  /// `_array` after it.
  public: explicit FakeMarkerManager(const std::string &_service)
  {
    EXPECT_TRUE(this->node.Advertise(_service + "_array",
        &FakeMarkerManager::OnArray, this));
  }

  /// \brief A request came.
  /// \param[in] _req The markers.
  /// \param[out] _rep Whether they were taken.
  /// \return True.
  public: bool OnArray(const msgs::Marker_V &_req, msgs::Boolean &_rep)
  {
    const std::lock_guard<std::mutex> lock(this->mutex);
    ++this->requests;
    for (const auto &m : _req.marker())
    {
      ++this->sent[m.ns()];
      if (m.action() == msgs::Marker::DELETE_MARKER)
      {
        this->scene[m.ns()].erase(m.id());
        continue;
      }
      EXPECT_EQ(msgs::Marker::ADD_MODIFY, m.action());
      EXPECT_GT(m.point_size(), 0) << "an empty marker keeps its old points";
      EXPECT_NE(0u, m.id()) << "MarkerManager renumbers id 0";
      this->scene[m.ns()][m.id()] = m;
    }
    _rep.set_data(true);
    return true;
  }

  /// \brief What a drawing has on the scene now.
  /// \param[in] _ns The drawing's namespace.
  /// \return Its markers, by id.
  public: Drawing Drawn(const std::string &_ns)
  {
    const std::lock_guard<std::mutex> lock(this->mutex);
    return this->scene[_ns];
  }

  /// \brief How many markers, added or deleted, a drawing was ever sent.
  /// \param[in] _ns The drawing's namespace.
  /// \return The count.
  public: int Sent(const std::string &_ns)
  {
    const std::lock_guard<std::mutex> lock(this->mutex);
    return this->sent[_ns];
  }

  /// \brief How many requests came.
  /// \return The count.
  public: int Requests()
  {
    const std::lock_guard<std::mutex> lock(this->mutex);
    return this->requests;
  }

  /// \brief The scene.
  private: std::map<std::string, Drawing> scene;

  /// \brief Markers sent, by namespace.
  private: std::map<std::string, int> sent;

  /// \brief Requests so far.
  private: int requests{0};

  /// \brief Guards them.
  private: std::mutex mutex;

  /// \brief Transport node. Last, so it is destroyed first.
  private: transport::Node node;
};

/// \brief The box around every point of a drawing.
/// \param[in] _drawing The markers.
/// \return The box; one with no volume when there are no points.
inline math::AxisAlignedBox Bounds(const Drawing &_drawing)
{
  math::AxisAlignedBox box;
  for (const auto &[id, marker] : _drawing)
  {
    for (const auto &p : marker.point())
    {
      const math::Vector3d point(p.x(), p.y(), p.z());
      box.Merge(math::AxisAlignedBox(point, point));
    }
  }
  return box;
}

/// \brief The box around every point of some of a drawing's markers.
/// \param[in] _drawing The markers.
/// \param[in] _firstId The first id taken.
/// \param[in] _lastId The last id taken.
/// \return The box.
inline math::AxisAlignedBox Bounds(const Drawing &_drawing,
    std::uint64_t _firstId, std::uint64_t _lastId)
{
  Drawing some;
  for (const auto &[id, marker] : _drawing)
  {
    if (id >= _firstId && id <= _lastId)
      some[id] = marker;
  }
  return Bounds(some);
}

/// \brief A world as the GUI has it: an ECM of the test's own with a world
/// entity, and whatever the test adds to it.
class GuiWorld
{
  /// \brief Constructor.
  /// \param[in] _name The world's name; a test uses one of its own, so its
  /// topics are its own too.
  public: explicit GuiWorld(const std::string &_name)
    : name(_name), entity(this->ecm.CreateEntity())
  {
    this->ecm.CreateComponent(this->entity, components::World());
    this->ecm.CreateComponent(this->entity, components::Name(_name));
  }

  /// \brief Add a model with one link, which the panels take for a vehicle.
  /// \param[in] _name The model's name.
  /// \param[in] _pose Its world pose.
  /// \return The link, the model's only child.
  public: Entity AddVehicle(const std::string &_name,
                            const math::Pose3d &_pose)
  {
    const Entity model = this->ecm.CreateEntity();
    this->ecm.CreateComponent(model, components::Model());
    this->ecm.CreateComponent(model, components::Name(_name));
    this->ecm.CreateComponent(model, components::ParentEntity(this->entity));
    this->ecm.CreateComponent(model, components::Pose(_pose));
    const Entity link = this->ecm.CreateEntity();
    this->ecm.CreateComponent(link, components::Link());
    this->ecm.CreateComponent(link, components::Name("link"));
    this->ecm.CreateComponent(link, components::ParentEntity(model));
    this->ecm.CreateComponent(link, components::Pose(math::Pose3d::Zero));
    this->vehicles[_name] = model;
    return link;
  }

  /// \brief Move a vehicle.
  /// \param[in] _name The model's name.
  /// \param[in] _pose Its new world pose.
  public: void MoveVehicle(const std::string &_name,
                           const math::Pose3d &_pose)
  {
    this->ecm.SetComponentData<components::Pose>(
        this->vehicles.at(_name), _pose);
  }

  /// \brief What the GUI tells its systems about an update.
  /// \param[in] _seconds Simulation time, s.
  /// \param[in] _paused Whether the world is paused.
  /// \return The update's info.
  public: static UpdateInfo At(double _seconds, bool _paused = false)
  {
    UpdateInfo info;
    info.simTime = std::chrono::duration_cast<
        std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(_seconds));
    info.paused = _paused;
    return info;
  }

  /// \brief The world's name.
  public: std::string name;

  /// \brief The GUI's ECM.
  public: EntityComponentManager ecm;

  /// \brief The world entity.
  public: Entity entity;

  /// \brief The vehicles' models, by name.
  private: std::map<std::string, Entity> vehicles;
};

/// \brief What the fixtures of the panels' tests share: simulation time,
/// and stepping the GUI until something shows, or for a while.
class PanelFixture : public testing::Test
{
  /// \brief Update the fixture's panel as the GUI does.
  /// \param[in] _info What the GUI tells its systems about the update.
  protected: virtual void UpdatePanel(const UpdateInfo &_info) = 0;

  /// \brief The turn of whoever answers the panel; a fixture with a server
  /// of a `set` topic lets it apply what came.
  protected: virtual void Serve()
  {
  }

  /// \brief One GUI update, without the servers having their turn.
  /// \param[in] _dt Simulation time since the last update, s.
  /// \param[in] _paused Whether the world is paused.
  protected: void Update(double _dt = 0.0, bool _paused = false)
  {
    this->simTime += _dt;
    this->UpdatePanel(GuiWorld::At(this->simTime, _paused));
  }

  /// \brief The servers' turn, then one GUI update.
  /// \param[in] _dt Simulation time since the last update, s.
  /// \param[in] _paused Whether the world is paused.
  protected: void Step(double _dt = 0.0, bool _paused = false)
  {
    this->Serve();
    this->Update(_dt, _paused);
  }

  /// \brief Step until a check passes.
  /// \param[in] _check The check.
  /// \return True if it passed in time.
  protected: bool StepUntil(const std::function<bool()> &_check)
  {
    return WaitFor([&]()
        {
          this->Step();
          return _check();
        });
  }

  /// \brief Step for a while of wall clock, longer than the steering's
  /// period and than the period a panel refreshes its lists at, for what
  /// must not happen in it; what was published in it has come by the end.
  protected: void StepForAWhile()
  {
    const auto end = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(350);
    WaitFor([&]()
        {
          this->Step();
          return std::chrono::steady_clock::now() >= end;
        });
    EXPECT_TRUE(Delivered());
  }

  /// \brief Simulation time, s.
  protected: double simTime{0.0};
};

/// \brief Do with the messages that came since the last call what a field's
/// server does: apply each whole, as a new generation of the recipe, or
/// refuse it and leave the recipe as it is. A world without the field has
/// no server: its messages are lost.
/// \param[in,out] _topic The field's `set` topic.
/// \param[in,out] _world The world that carries the recipe, a ComponentT.
/// \return How many messages were applied.
template<typename ComponentT>
int Serve(ParamRecorder &_topic, GuiWorld &_world)
{
  int applied{0};
  for (const auto &msg : _topic.TakeNew())
  {
    const auto *comp = _world.ecm.Component<ComponentT>(_world.entity);
    if (!comp)
      continue;
    auto recipe = comp->Data();
    bool taken = !msg.params().empty();
    for (const auto &[key, value] : msg.params())
    {
      taken = value.type() == msgs::Any::DOUBLE &&
          SetParameter(recipe.params, key, value.double_value()) && taken;
    }
    if (!taken)
      continue;
    ++recipe.generation;
    _world.ecm.SetComponentData<ComponentT>(_world.entity, recipe);
    ++applied;
  }
  return applied;
}
}  // namespace gz::sim::maritime_gui::test

#endif  // GZ_SIM_MARITIME_GUI_TEST_PANEL_TEST_HH_
