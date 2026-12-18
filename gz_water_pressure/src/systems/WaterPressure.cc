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
#include "WaterPressure.hh"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <locale>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sensors/SensorFactory.hh>
#include <gz/sensors/Util.hh>

#include <gz/sim/Util.hh>
#include <gz/sim/components/CustomSensor.hh>
#include <gz/sim/components/Gravity.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/SystemPluginInfo.hh>

#include "WaterPressureSensor.hh"

using namespace gz;
using namespace sim;
using namespace maritime;

namespace
{
  /// \brief The gz:type of the sensors this system serves.
  const std::string kSensorType{"water_pressure"};

  /// \brief The gravity of a world that does not say, m/s^2.
  constexpr double kDefaultGravity{9.8};

  /// \brief Read a number of the plugin, keeping the default when the
  /// element is missing, or is not a finite number, or, if it must be,
  /// is not above zero. A value refused is an error that names it.
  /// \param[in] _sdf The plugin's SDF.
  /// \param[in] _name The parameter.
  /// \param[in] _positive Whether it must be above zero.
  /// \param[in,out] _value The default in, the number out.
  void ReadParameter(const sdf::Element &_sdf, const std::string &_name,
                     bool _positive, double &_value)
  {
    if (!_sdf.HasElement(_name))
      return;

    // Read as text and parsed here, so a value that is not a number is
    // caught instead of read as 0, and the decimal point is a point
    // whatever the locale.
    const std::string text = _sdf.Get<std::string>(_name);
    std::istringstream in(text);
    in.imbue(std::locale::classic());
    double value{0.0};
    in >> value;
    if (!in || !(in >> std::ws).eof() || !std::isfinite(value))
    {
      gzerr << "WaterPressure: <" << _name << "> [" << text
            << "] is not a finite number; keeping " << _value << "\n";
      return;
    }
    if (_positive && value <= 0.0)
    {
      gzerr << "WaterPressure: <" << _name << "> [" << text
            << "] is not above zero; keeping " << _value << "\n";
      return;
    }
    _value = value;
  }

  /// \brief A plugin library's file name without its directory, `lib`
  /// prefix or extension, so the ways of naming one library compare equal.
  /// \param[in] _filename The `filename` of a `<plugin>`.
  /// \return The bare name.
  std::string LibraryName(const std::string &_filename)
  {
    std::filesystem::path path(_filename);
    const std::string extension = path.extension().string();
    if (extension == ".so" || extension == ".dylib" || extension == ".dll")
      path.replace_extension();
    std::string name = path.filename().string();
    if (name.rfind("lib", 0) == 0)
      name.erase(0, 3);
    return name;
  }
}

/// \brief One sensor and where it sits, resolved once when it is found.
struct WaterPressureMount
{
  /// \brief The link it is on.
  public: Entity link{kNullEntity};

  /// \brief Its pose in the link frame.
  public: math::Pose3d pose;

  /// \brief The sensor, which publishes at its rate.
  public: std::unique_ptr<WaterPressureSensor> sensor;
};

class gz::sim::maritime::WaterPressurePrivate
{
  /// \brief Find the sensors the system has not seen.
  /// \param[in] _ecm The entity component manager.
  /// \param[in] _candidates The custom sensors made in this step.
  /// \param[in] _all Scan every sensor, not only the new ones.
  public: void FindSensors(const EntityComponentManager &_ecm,
                           std::vector<Entity> _candidates, bool _all);

  /// \brief Publish what each sensor reads, at its rate.
  /// \param[in] _info Update info.
  /// \param[in] _ecm The entity component manager.
  public: void ReadSensors(const UpdateInfo &_info,
                           const EntityComponentManager &_ecm);

  /// \brief The world entity.
  public: Entity worldEntity{kNullEntity};

  /// \brief Density of the water, kg/m^3.
  public: double density{1000.0};

  /// \brief World z of the water surface, m.
  public: double surfaceZ{0.0};

  /// \brief Pressure of the air on the surface, Pa.
  public: double surfacePressure{101325.0};

  /// \brief Sensors, by sensor entity.
  public: std::unordered_map<Entity, WaterPressureMount> sensors;

  /// \brief Scan every sensor instead of only the new ones on the next
  /// update.
  public: bool rescan{true};
};

//////////////////////////////////////////////////
void WaterPressurePrivate::FindSensors(const EntityComponentManager &_ecm,
    std::vector<Entity> _candidates, bool _all)
{
  if (_all)
  {
    this->sensors.clear();
    _candidates.clear();
    _ecm.Each<components::CustomSensor>(
        [&](const Entity &_sensor, const components::CustomSensor *) -> bool
        {
          _candidates.push_back(_sensor);
          return true;
        });
  }

  for (const Entity sensor : _candidates)
  {
    const auto *custom = _ecm.Component<components::CustomSensor>(sensor);
    const auto *parent = _ecm.Component<components::ParentEntity>(sensor);
    const auto *pose = _ecm.Component<components::Pose>(sensor);
    if (nullptr == custom || nullptr == parent || nullptr == pose ||
        sensors::customType(custom->Data()) != kSensorType ||
        this->sensors.count(sensor) > 0)
    {
      continue;
    }

    // The sensor base class reads the topic, frame id and update rate; the
    // name, which the frame id defaults to, and the topic default to the
    // sensor's scoped name. The name leaves the world out, as the names of
    // Gazebo's own sensors do.
    sdf::Sensor data = custom->Data();
    data.SetName(
        removeParentScope(scopedName(sensor, _ecm, "::", false), "::"));
    if (data.Topic().empty())
    {
      data.SetTopic("/" + scopedName(sensor, _ecm, "/", true) + "/" +
                    kSensorType);
    }
    sensors::SensorFactory factory;
    auto created = factory.CreateSensor<WaterPressureSensor>(data);
    if (nullptr == created)
    {
      gzerr << "WaterPressure: cannot create sensor [" << data.Name()
            << "]\n";
      continue;
    }

    WaterPressureMount mount;
    mount.link = parent->Data();
    mount.pose = pose->Data();
    mount.sensor = std::move(created);
    this->sensors[sensor] = std::move(mount);
  }
}

//////////////////////////////////////////////////
void WaterPressurePrivate::ReadSensors(const UpdateInfo &_info,
    const EntityComponentManager &_ecm)
{
  double gravity{kDefaultGravity};
  if (const auto *g = _ecm.Component<components::Gravity>(this->worldEntity))
    gravity = g->Data().Length();

  for (auto it = this->sensors.begin(); it != this->sensors.end();)
  {
    if (!_ecm.HasEntity(it->first))
    {
      it = this->sensors.erase(it);
      continue;
    }
    WaterPressureMount &mount = it->second;
    ++it;
    // Work the pressure out only when the sensor is due to publish and
    // somebody listens. A sensor nobody listens to stays due, so a new
    // subscriber gets a reading at the next step, then at the sensor's rate.
    if (_info.simTime < mount.sensor->NextDataUpdateTime() ||
        !mount.sensor->HasConnections())
    {
      continue;
    }

    // Hydrostatic pressure under a flat surface at the still water level:
    // waves are ignored.
    const double z = (worldPose(mount.link, _ecm) * mount.pose).Pos().Z();
    const double depth = std::max(0.0, this->surfaceZ - z);
    mount.sensor->SetPressure(
        this->surfacePressure + this->density * gravity * depth);
    mount.sensor->Update(_info.simTime, false);
  }
}

//////////////////////////////////////////////////
WaterPressure::WaterPressure()
  : dataPtr(std::make_unique<WaterPressurePrivate>())
{
}

//////////////////////////////////////////////////
WaterPressure::~WaterPressure() = default;

//////////////////////////////////////////////////
void WaterPressure::Configure(const Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    EntityComponentManager &_ecm,
    EventManager &/*_eventMgr*/)
{
  auto &d = *this->dataPtr;
  d.worldEntity = _entity;
  ReadParameter(*_sdf, "density", true, d.density);
  ReadParameter(*_sdf, "surface_z", false, d.surfaceZ);
  ReadParameter(*_sdf, "surface_pressure", false, d.surfacePressure);

  // gz-sim lists the plugins of an entity, this one included, before it
  // configures each. A second copy of this system in the world would publish
  // every reading twice on the same topic, each with its own water.
  const auto *plugins =
      _ecm.Component<components::SystemPluginInfo>(_entity);
  if (nullptr == plugins || !_sdf->HasAttribute("filename"))
    return;
  const std::string self =
      LibraryName(_sdf->Get<std::string>("filename"));
  const auto copies = std::count_if(
      plugins->Data().plugins().begin(), plugins->Data().plugins().end(),
      [&self](const msgs::Plugin &_plugin)
      {
        return LibraryName(_plugin.filename()) == self;
      });
  if (copies > 1)
  {
    gzwarn << "WaterPressure: the world loads this system more than once; "
           << "each copy publishes every sensor's reading on the same topic, "
           << "with its own water. Keep one.\n";
  }
}

//////////////////////////////////////////////////
void WaterPressure::PostUpdate(const UpdateInfo &_info,
    const EntityComponentManager &_ecm)
{
  auto &d = *this->dataPtr;

  // EachNew only sees an entity in the step it was made in; noting it in
  // PostUpdate, after every PreUpdate, catches it whatever order the
  // systems run in.
  std::vector<Entity> newSensors;
  _ecm.EachNew<components::CustomSensor>(
      [&](const Entity &_sensor, const components::CustomSensor *) -> bool
      {
        newSensors.push_back(_sensor);
        return true;
      });
  d.FindSensors(_ecm, std::move(newSensors), d.rescan);
  d.rescan = false;

  // Each reading is taken here, after the physics of the step, so it is of
  // the pose its stamp names.
  if (!_info.paused)
    d.ReadSensors(_info, _ecm);
}

//////////////////////////////////////////////////
void WaterPressure::Reset(const UpdateInfo &, EntityComponentManager &)
{
  auto &d = *this->dataPtr;
  d.sensors.clear();
  d.rescan = true;
}

GZ_ADD_PLUGIN(WaterPressure,
              System,
              WaterPressure::ISystemConfigure,
              WaterPressure::ISystemPostUpdate,
              WaterPressure::ISystemReset)

GZ_ADD_PLUGIN_ALIAS(WaterPressure, "gz::sim::maritime::WaterPressure")
