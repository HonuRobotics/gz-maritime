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
#include "Atmosphere.hh"

#include <gz/msgs/param.pb.h>

#include <chrono>
#include <iomanip>
#include <limits>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/World.hh>
#include <gz/transport/Node.hh>

#include "gz/sim/atmosphere/Atmosphere.hh"
#include "gz/sim/components/AtmosphereOptics.hh"

using namespace gz;
using namespace sim;
using namespace maritime;

namespace
{
/// \brief A number from a numeric or text Any.
std::optional<double> ReadNumber(const msgs::Any &_v)
{
  switch (_v.type())
  {
    case msgs::Any::DOUBLE: return _v.double_value();
    case msgs::Any::INT32: return _v.int_value();
    case msgs::Any::STRING:
    {
      std::istringstream is(_v.string_value());
      double d{0};
      std::string rest;
      if (is >> d && !(is >> rest))
        return d;
      return std::nullopt;
    }
    default: return std::nullopt;
  }
}

/// \brief Three numbers from text, and nothing else.
std::optional<math::Vector3d> ReadColour(const msgs::Any &_v)
{
  if (_v.type() != msgs::Any::STRING)
    return std::nullopt;
  std::istringstream is(_v.string_value());
  double r{0}, g{0}, b{0};
  std::string rest;
  if (!(is >> r >> g >> b) || (is >> rest))
    return std::nullopt;
  return math::Vector3d(r, g, b);
}

/// \brief Messages of the set topic, waiting for the next step. The
/// topic's callback holds it by a shared pointer, so a message that comes
/// while the system goes away has somewhere to land.
struct Mailbox
{
  /// \brief Guards the messages.
  std::mutex mutex;

  /// \brief In the order they came; at most 64 wait.
  std::vector<msgs::Param> messages;
};
}  // namespace

class gz::sim::maritime::AtmospherePrivate
{
  /// \brief Apply one message to the spec, all of it or nothing.
  /// \param[in] _msg The message.
  /// \return True if it changed the air.
  public: bool Apply(const msgs::Param &_msg);

  /// \brief What the world asks for, and as the world file had it.
  public: atmosphere::AtmosphereSpec spec;
  public: atmosphere::AtmosphereSpec initialSpec;

  /// \brief The resolved air.
  public: atmosphere::AtmosphereData air;

  /// \brief Whether the component must be written.
  public: bool dirty{true};

  /// \brief Whether the ground truth must be published, and when it last
  /// was.
  public: bool announce{true};
  public: std::chrono::steady_clock::time_point announced;

  /// \brief The world.
  public: Entity world{kNullEntity};

  /// \brief What the topic asked for.
  public: std::shared_ptr<Mailbox> mailbox{std::make_shared<Mailbox>()};

  /// \brief Transport.
  public: transport::Node node;
  public: transport::Node::Publisher pub;
};

//////////////////////////////////////////////////
bool AtmospherePrivate::Apply(const msgs::Param &_msg)
{
  atmosphere::AtmosphereSpec next = this->spec;
  for (const auto &[key, value] : _msg.params())
  {
    if (key == "visibility" || key == "rain_rate")
    {
      const auto number = ReadNumber(value);
      if (!number)
      {
        gzwarn << "[Atmosphere] " << key << " must be a number; message "
               << "ignored\n";
        return false;
      }
      (key == "visibility" ? next.visibility : next.rainRate) = *number;
    }
    else if (key == "fog_colour")
    {
      const auto colour = ReadColour(value);
      if (!colour)
      {
        gzwarn << "[Atmosphere] fog_colour must be a string of three "
               << "numbers; message ignored\n";
        return false;
      }
      next.fogColour = *colour;
    }
    else
    {
      gzwarn << "[Atmosphere] unknown key [" << key << "]; message "
             << "ignored\n";
      return false;
    }
  }
  atmosphere::AtmosphereData resolved = this->air;
  std::string error, warning;
  if (!atmosphere::Resolve(next, resolved, error, warning))
  {
    gzwarn << "[Atmosphere] " << error << "; message ignored\n";
    return false;
  }
  if (!warning.empty())
    gzwarn << "[Atmosphere] " << warning << "\n";
  this->spec = next;
  if (atmosphere::SameAir(resolved, this->air))
    return false;
  resolved.generation = this->air.generation + 1;
  this->air = resolved;
  return true;
}

//////////////////////////////////////////////////
Atmosphere::Atmosphere() : dataPtr(std::make_unique<AtmospherePrivate>())
{
}

//////////////////////////////////////////////////
Atmosphere::~Atmosphere() = default;

//////////////////////////////////////////////////
void Atmosphere::Configure(const Entity &_entity,
                           const std::shared_ptr<const sdf::Element> &_sdf,
                           EntityComponentManager &_ecm, EventManager &)
{
  auto &d = *this->dataPtr;
  if (!_ecm.Component<components::World>(_entity))
  {
    gzerr << "[Atmosphere] must be a world plugin\n";
    return;
  }
  d.world = _entity;
  atmosphere::AtmosphereSpec spec;
  if (_sdf)
  {
    spec.visibility = _sdf->Get<double>("visibility", spec.visibility).first;
    spec.rainRate = _sdf->Get<double>("rain_rate", spec.rainRate).first;
    spec.fogColour =
        _sdf->Get<math::Vector3d>("fog_colour", spec.fogColour).first;
  }
  std::string error, warning;
  if (!atmosphere::Resolve(spec, d.air, error, warning))
  {
    gzerr << "[Atmosphere] " << error << "; the world has clear air until "
          << "a good message comes on the set topic\n";
    spec = atmosphere::AtmosphereSpec();
    atmosphere::Resolve(spec, d.air, error, warning);
  }
  else if (!warning.empty())
  {
    gzwarn << "[Atmosphere] " << warning << "\n";
  }
  d.spec = spec;
  d.initialSpec = spec;
  d.air.generation = 1;

  const auto *name = _ecm.Component<components::Name>(_entity);
  const std::string base = "/world/" + (name ? name->Data() : "default");
  std::shared_ptr<Mailbox> box = d.mailbox;
  std::function<void(const msgs::Param &)> onSet =
      [box](const msgs::Param &_msg)
      {
        const std::lock_guard<std::mutex> lock(box->mutex);
        if (box->messages.size() < 64)
          box->messages.push_back(_msg);
      };
  d.node.Subscribe(base + "/atmosphere/set", onSet);
  d.pub = d.node.Advertise<msgs::Param>(base + "/atmosphere_info");
}

//////////////////////////////////////////////////
void Atmosphere::PreUpdate(const UpdateInfo &, EntityComponentManager &_ecm)
{
  auto &d = *this->dataPtr;
  if (d.world == kNullEntity)
    return;
  std::vector<msgs::Param> messages;
  {
    const std::lock_guard<std::mutex> lock(d.mailbox->mutex);
    messages.swap(d.mailbox->messages);
  }
  for (const auto &m : messages)
  {
    if (d.Apply(m))
    {
      d.dirty = true;
      d.announce = true;
    }
  }
  // A component change only: nothing is written while nothing changes
  if (!d.dirty && _ecm.Component<components::AtmosphereOptics>(d.world))
    return;
  if (!_ecm.Component<components::AtmosphereOptics>(d.world))
    _ecm.CreateComponent(d.world, components::AtmosphereOptics(d.air));
  else
    _ecm.SetComponentData<components::AtmosphereOptics>(d.world, d.air);
  _ecm.SetChanged(d.world, components::AtmosphereOptics::typeId,
                  ComponentState::OneTimeChange);
  d.dirty = false;
}

//////////////////////////////////////////////////
void Atmosphere::PostUpdate(const UpdateInfo &,
                            const EntityComponentManager &)
{
  auto &d = *this->dataPtr;
  if (d.world == kNullEntity)
    return;
  const auto now = std::chrono::steady_clock::now();
  if (!d.announce && now - d.announced < std::chrono::seconds(1))
    return;
  msgs::Param msg;
  auto &params = *msg.mutable_params();
  const auto number = [&params](const char *_key, double _value)
  {
    params[_key].set_type(msgs::Any::DOUBLE);
    params[_key].set_double_value(_value);
  };
  number("visibility", d.air.visibility);
  number("rain_rate", d.air.rainRate);
  number("extinction", d.air.extinction);
  std::ostringstream colour;
  colour << std::setprecision(std::numeric_limits<double>::max_digits10)
         << d.air.fogColour.X() << ' ' << d.air.fogColour.Y() << ' '
         << d.air.fogColour.Z();
  params["fog_colour"].set_type(msgs::Any::STRING);
  params["fog_colour"].set_string_value(colour.str());
  params["generation"].set_type(msgs::Any::INT32);
  params["generation"].set_int_value(static_cast<int>(d.air.generation));
  d.pub.Publish(msg);
  d.announce = false;
  d.announced = now;
}

//////////////////////////////////////////////////
void Atmosphere::Reset(const UpdateInfo &, EntityComponentManager &)
{
  auto &d = *this->dataPtr;
  {
    const std::lock_guard<std::mutex> lock(d.mailbox->mutex);
    d.mailbox->messages.clear();
  }
  d.spec = d.initialSpec;
  atmosphere::AtmosphereData air = d.air;
  std::string error, warning;
  atmosphere::Resolve(d.spec, air, error, warning);
  if (!atmosphere::SameAir(air, d.air))
  {
    air.generation = d.air.generation + 1;
    d.air = air;
    d.dirty = true;
    d.announce = true;
  }
}

GZ_ADD_PLUGIN(gz::sim::maritime::Atmosphere,
              gz::sim::System,
              gz::sim::maritime::Atmosphere::ISystemConfigure,
              gz::sim::maritime::Atmosphere::ISystemPreUpdate,
              gz::sim::maritime::Atmosphere::ISystemPostUpdate,
              gz::sim::maritime::Atmosphere::ISystemReset)
GZ_ADD_PLUGIN_ALIAS(gz::sim::maritime::Atmosphere,
                    "gz::sim::maritime::Atmosphere")
