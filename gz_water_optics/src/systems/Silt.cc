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
#include "Silt.hh"

#include <gz/msgs/param.pb.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/World.hh>
#include <gz/transport/Node.hh>

#include "gz/sim/components/Silt.hh"
#include "gz/sim/water_optics/Silt.hh"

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

/// \brief What the emit topic asked for, waiting for the next step. The
/// topic's callback holds it by a shared pointer, so a message that comes
/// while the system goes away has somewhere to land.
struct Mailbox
{
  /// \brief Guards the rest.
  std::mutex mutex;

  /// \brief Sediment to stir up: where and how much.
  std::vector<std::pair<math::Vector3d, double>> emits;

  /// \brief Whether to take every cloud away first.
  bool clear{false};
};

/// \brief Seconds of simulation time between writes of the component: the
/// cameras that draw it run no faster.
constexpr double kWritePeriod = 1.0 / 30.0;
}  // namespace

class gz::sim::maritime::SiltPrivate
{
  /// \brief The clouds.
  public: water_optics::SiltClouds clouds;

  /// \brief The sediment's colour.
  public: math::Vector3d colour{0.55, 0.48, 0.36};

  /// \brief What the component holds.
  public: water_optics::SiltData written;

  /// \brief Simulation time of the last write, s; negative for never.
  public: double writtenAt{-1.0};

  /// \brief Simulation time of the last state message, s.
  public: double statedAt{-1.0};

  /// \brief The count and amount last published.
  public: std::size_t statedCount{0};
  public: double statedAmount{0.0};

  /// \brief The world.
  public: Entity world{kNullEntity};

  /// \brief What the topic asked for.
  public: std::shared_ptr<Mailbox> mailbox{std::make_shared<Mailbox>()};

  /// \brief Transport.
  public: transport::Node node;
  public: transport::Node::Publisher pub;
};

//////////////////////////////////////////////////
Silt::Silt() : dataPtr(std::make_unique<SiltPrivate>())
{
}

//////////////////////////////////////////////////
Silt::~Silt() = default;

//////////////////////////////////////////////////
void Silt::Configure(const Entity &_entity,
                     const std::shared_ptr<const sdf::Element> &_sdf,
                     EntityComponentManager &_ecm, EventManager &)
{
  auto &d = *this->dataPtr;
  d.world = _entity;
  if (!_ecm.Component<components::World>(_entity))
  {
    gzerr << "[Silt] must be a world plugin\n";
    d.world = kNullEntity;
    return;
  }
  water_optics::SiltBehaviour b;
  const auto number = [&_sdf](const char *_name, double &_into)
  {
    if (_sdf && _sdf->HasElement(_name))
      _into = _sdf->Get<double>(_name, _into).first;
  };
  number("settle_time", b.settleTime);
  number("spread", b.spread);
  number("rise", b.rise);
  number("start_radius", b.startRadius);
  d.clouds.SetBehaviour(b);
  if (_sdf && _sdf->HasElement("colour"))
  {
    const auto c = _sdf->Get<math::Vector3d>("colour", d.colour).first;
    if (c.Min() >= 0.0 && c.Max() <= 1.0 && c.IsFinite())
      d.colour = c;
    else
      gzwarn << "[Silt] <colour> must be three numbers, 0 to 1; kept sand\n";
  }
  const auto *name = _ecm.Component<components::Name>(_entity);
  const std::string base = "/world/" + (name ? name->Data() : "default");
  std::shared_ptr<Mailbox> box = d.mailbox;
  std::function<void(const msgs::Param &)> onEmit =
      [box](const msgs::Param &_msg)
      {
        const auto &p = _msg.params();
        const bool clear = p.count("clear") > 0;
        std::optional<std::pair<math::Vector3d, double>> emit;
        if (p.count("x") || p.count("y") || p.count("z") || p.count("amount"))
        {
          std::optional<double> v[4];
          const char *keys[4] = {"x", "y", "z", "amount"};
          for (int i = 0; i < 4; ++i)
          {
            const auto it = p.find(keys[i]);
            if (it != p.end())
              v[i] = ReadNumber(it->second);
          }
          if (!v[0] || !v[1] || !v[2] || !v[3] || !(*v[3] > 0.0) ||
              !std::isfinite(*v[0] + *v[1] + *v[2] + *v[3]))
          {
            gzwarn << "[Silt] emit needs x, y, z and a positive amount, "
                   << "all numbers; ignored\n";
            return;
          }
          emit = std::make_pair(math::Vector3d(*v[0], *v[1], *v[2]), *v[3]);
        }
        const std::lock_guard<std::mutex> lock(box->mutex);
        if (clear)
        {
          box->clear = true;
          box->emits.clear();
        }
        // At most 64 waiting: a flood between two steps is one cloud's
        // worth anyway
        if (emit && box->emits.size() < 64)
          box->emits.push_back(*emit);
      };
  d.node.Subscribe(base + "/silt/emit", onEmit);
  d.pub = d.node.Advertise<msgs::Param>(base + "/silt/state");
}

//////////////////////////////////////////////////
void Silt::PreUpdate(const UpdateInfo &_info, EntityComponentManager &_ecm)
{
  auto &d = *this->dataPtr;
  if (d.world == kNullEntity)
    return;
  {
    const std::lock_guard<std::mutex> lock(d.mailbox->mutex);
    if (d.mailbox->clear)
      d.clouds.Clear();
    for (const auto &[where, amount] : d.mailbox->emits)
      d.clouds.Emit(where, amount);
    d.mailbox->clear = false;
    d.mailbox->emits.clear();
  }
  const double dt = std::chrono::duration<double>(_info.dt).count();
  if (!_info.paused && dt > 0.0)
  {
    _ecm.Each<components::SiltEmission>(
        [&](const Entity &, const components::SiltEmission *_e) -> bool
        {
          d.clouds.Emit(_e->Data().where, _e->Data().rate * dt);
          return true;
        });
    d.clouds.Step(dt);
  }
  const double t = std::chrono::duration<double>(_info.simTime).count();
  water_optics::SiltData now;
  now.colour = d.colour;
  now.puffs = d.clouds.Puffs();
  const auto *comp = _ecm.Component<components::Silt>(d.world);
  // A change is written at the cameras' rate at most; a cloud that came
  // or went is written at once
  const bool due = d.writtenAt < 0.0 || t < d.writtenAt ||
      t - d.writtenAt >= kWritePeriod ||
      now.puffs.size() != d.written.puffs.size();
  if (!comp || (now != d.written && due))
  {
    if (!comp)
      _ecm.CreateComponent(d.world, components::Silt(now));
    else
      _ecm.SetComponentData<components::Silt>(d.world, now);
    _ecm.SetChanged(d.world, components::Silt::typeId,
                    ComponentState::OneTimeChange);
    d.written = now;
    d.writtenAt = t;
  }
  double amount = 0.0;
  for (const auto &p : now.puffs)
    amount += p.amount;
  if ((now.puffs.size() != d.statedCount || amount != d.statedAmount) &&
      (d.statedAt < 0.0 || t < d.statedAt || t - d.statedAt >= 0.5 ||
       now.puffs.empty()))
  {
    msgs::Param msg;
    auto &params = *msg.mutable_params();
    params["count"].set_type(msgs::Any::INT32);
    params["count"].set_int_value(static_cast<int>(now.puffs.size()));
    params["amount"].set_type(msgs::Any::DOUBLE);
    params["amount"].set_double_value(amount);
    d.pub.Publish(msg);
    d.statedAt = t;
    d.statedCount = now.puffs.size();
    d.statedAmount = amount;
  }
}

//////////////////////////////////////////////////
void Silt::Reset(const UpdateInfo &, EntityComponentManager &)
{
  auto &d = *this->dataPtr;
  d.clouds.Clear();
  d.writtenAt = -1.0;
  d.statedAt = -1.0;
  const std::lock_guard<std::mutex> lock(d.mailbox->mutex);
  d.mailbox->clear = false;
  d.mailbox->emits.clear();
}

class gz::sim::maritime::SiltWashPrivate
{
  /// \brief One thruster.
  public: struct Nozzle
  {
    /// \brief Names, as the plugin gave them.
    std::string linkName;
    std::string jointName;

    /// \brief The link and the joint, once found.
    Entity link{kNullEntity};
    Entity joint{kNullEntity};

    /// \brief The wash's direction in the link's frame, for a positive
    /// joint speed.
    math::Vector3d axis{0, 0, -1};

    /// \brief The joint speed of full thrust, rad/s.
    double fullSpeed{100.0};

    /// \brief Whether a link or joint not in the model was reported.
    bool reported{false};
  };

  /// \brief The model.
  public: Model model{kNullEntity};

  /// \brief The thrusters.
  public: std::vector<Nozzle> nozzles;

  /// \brief The seabed's world z, m.
  public: double seabedZ{0.0};

  /// \brief How far a wash moves sediment, m, and how much at most, m^2/s.
  public: double reach{1.5};
  public: double rate{2.0};

  /// \brief Whether the plugin was set up right.
  public: bool valid{false};
};

//////////////////////////////////////////////////
SiltWash::SiltWash() : dataPtr(std::make_unique<SiltWashPrivate>())
{
}

//////////////////////////////////////////////////
SiltWash::~SiltWash() = default;

//////////////////////////////////////////////////
void SiltWash::Configure(const Entity &_entity,
                         const std::shared_ptr<const sdf::Element> &_sdf,
                         EntityComponentManager &_ecm, EventManager &)
{
  auto &d = *this->dataPtr;
  d.model = Model(_entity);
  if (!d.model.Valid(_ecm))
  {
    gzerr << "[SiltWash] must be a model plugin\n";
    return;
  }
  if (!_sdf || !_sdf->HasElement("seabed_z"))
  {
    gzerr << "[SiltWash] needs <seabed_z>, the seabed's world z\n";
    return;
  }
  d.seabedZ = _sdf->Get<double>("seabed_z");
  const double reach = _sdf->Get<double>("reach", d.reach).first;
  const double rate = _sdf->Get<double>("rate", d.rate).first;
  if (std::isfinite(reach) && reach > 0.0)
    d.reach = reach;
  else
    gzwarn << "[SiltWash] <reach> must be positive; kept " << d.reach << "\n";
  if (std::isfinite(rate) && rate > 0.0)
    d.rate = rate;
  else
    gzwarn << "[SiltWash] <rate> must be positive; kept " << d.rate << "\n";
  for (auto e = _sdf->FindElement("nozzle"); e;
       e = e->GetNextElement("nozzle"))
  {
    SiltWashPrivate::Nozzle n;
    if (!e->HasElement("link") || !e->HasElement("joint"))
    {
      gzerr << "[SiltWash] a <nozzle> needs a <link> and a <joint>; "
            << "skipped\n";
      continue;
    }
    n.linkName = e->Get<std::string>("link");
    n.jointName = e->Get<std::string>("joint");
    const auto axis = e->Get<math::Vector3d>("axis", n.axis).first;
    if (axis.IsFinite() && axis.Length() > 1e-6)
      n.axis = axis.Normalized();
    else
      gzwarn << "[SiltWash] a nozzle's <axis> is not a direction; kept "
             << "0 0 -1\n";
    const double full = e->Get<double>("full_speed", n.fullSpeed).first;
    if (std::isfinite(full) && full > 0.0)
      n.fullSpeed = full;
    d.nozzles.push_back(n);
  }
  if (d.nozzles.empty())
  {
    gzerr << "[SiltWash] no <nozzle>: nothing to do\n";
    return;
  }
  d.valid = true;
}

//////////////////////////////////////////////////
void SiltWash::PreUpdate(const UpdateInfo &_info,
                         EntityComponentManager &_ecm)
{
  auto &d = *this->dataPtr;
  if (!d.valid || _info.paused)
    return;
  for (auto &n : d.nozzles)
  {
    if (n.link == kNullEntity)
      n.link = d.model.LinkByName(_ecm, n.linkName);
    if (n.joint == kNullEntity)
    {
      n.joint = d.model.JointByName(_ecm, n.jointName);
      // Ask the physics for the joint's speed
      if (n.joint != kNullEntity &&
          !_ecm.Component<components::JointVelocity>(n.joint))
      {
        _ecm.CreateComponent(n.joint, components::JointVelocity());
      }
    }
    if (n.link == kNullEntity || n.joint == kNullEntity)
    {
      if (!n.reported)
      {
        gzerr << "[SiltWash] model [" << d.model.Name(_ecm) << "] has no "
              << (n.link == kNullEntity ? "link [" + n.linkName :
                                          "joint [" + n.jointName)
              << "]; that nozzle stirs nothing\n";
        n.reported = true;
      }
      continue;
    }
    const auto *vel = _ecm.Component<components::JointVelocity>(n.joint);
    const double speed =
        vel && !vel->Data().empty() ? vel->Data()[0] : 0.0;
    water_optics::SiltEmissionData e;
    if (std::abs(speed) > 1e-3)
    {
      const math::Pose3d pose = worldPose(n.link, _ecm);
      const math::Vector3d wash =
          pose.Rot().RotateVector(n.axis) * (speed > 0.0 ? 1.0 : -1.0);
      e = water_optics::WashOnSeabed(pose.Pos(), wash, speed / n.fullSpeed,
                                     d.seabedZ, d.reach, d.rate);
    }
    auto *comp = _ecm.Component<components::SiltEmission>(n.link);
    if (!comp)
    {
      // Nothing to say yet: no component until the wash stirs something
      if (e.rate > 0.0)
        _ecm.CreateComponent(n.link, components::SiltEmission(e));
    }
    else if (comp->Data() != e)
    {
      comp->Data() = e;
      // Not replicated: only the silt system, in this process, reads it
      _ecm.SetChanged(n.link, components::SiltEmission::typeId,
                      ComponentState::NoChange);
    }
  }
}

GZ_ADD_PLUGIN(gz::sim::maritime::Silt,
              gz::sim::System,
              gz::sim::maritime::Silt::ISystemConfigure,
              gz::sim::maritime::Silt::ISystemPreUpdate,
              gz::sim::maritime::Silt::ISystemReset)
GZ_ADD_PLUGIN_ALIAS(gz::sim::maritime::Silt, "gz::sim::maritime::Silt")

GZ_ADD_PLUGIN(gz::sim::maritime::SiltWash,
              gz::sim::System,
              gz::sim::maritime::SiltWash::ISystemConfigure,
              gz::sim::maritime::SiltWash::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(gz::sim::maritime::SiltWash,
                    "gz::sim::maritime::SiltWash")
