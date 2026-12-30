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
#include "Wake.hh"

#include <cmath>
#include <string>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/components/Inertial.hh>
#include <sdf/Element.hh>

#include "gz/sim/components/WakeSource.hh"

namespace gz::sim::maritime
{
class WakePrivate
{
  /// \brief The model, and its hulls.
  public: Entity model{kNullEntity};
  public: wake::WakeSourceData data;

  /// \brief Put the hulls on the model. A reset keeps them: the world is
  /// reset to its state after every system was configured.
  public: void Write(EntityComponentManager &_ecm) const
  {
    _ecm.SetComponentData<components::WakeSource>(this->model, this->data);
    _ecm.SetChanged(this->model, components::WakeSource::typeId,
                    ComponentState::OneTimeChange);
  }
};

namespace
{
/// \brief A positive size from a hull, or 0 with a message.
double Size(const sdf::ElementConstPtr &_hull, const std::string &_name,
            std::size_t _index, const std::string &_model)
{
  if (!_hull->HasElement(_name))
  {
    gzerr << "[Wake] model [" << _model << "], hull " << _index << ": no <"
          << _name << ">; that hull leaves no wake\n";
    return 0.0;
  }
  const double v = _hull->Get<double>(_name);
  if (!(v > 0.0) || !std::isfinite(v))
  {
    gzerr << "[Wake] model [" << _model << "], hull " << _index << ": <"
          << _name << "> must be positive, not " << v
          << "; that hull leaves no wake\n";
    return 0.0;
  }
  return v;
}
}  // namespace

//////////////////////////////////////////////////
Wake::Wake() : dataPtr(std::make_unique<WakePrivate>())
{
}

//////////////////////////////////////////////////
Wake::~Wake() = default;

//////////////////////////////////////////////////
void Wake::Configure(const Entity &_entity,
                     const std::shared_ptr<const sdf::Element> &_sdf,
                     EntityComponentManager &_ecm, EventManager &)
{
  auto &d = *this->dataPtr;
  const Model model(_entity);
  if (!model.Valid(_ecm))
  {
    gzerr << "[Wake] goes in a <model>; nothing leaves a wake\n";
    return;
  }
  const std::string name = model.Name(_ecm);
  double density = _sdf->Get<double>("water_density", 1025.0).first;
  if (!(density > 0.0) || !std::isfinite(density))
  {
    gzerr << "[Wake] model [" << name << "]: <water_density> must be "
          << "positive, not " << density << "; using 1025\n";
    density = 1025.0;
  }
  std::size_t index = 0;
  std::size_t drafts = 0;
  for (auto e = _sdf->FindElement("hull"); e; e = e->GetNextElement("hull"))
  {
    if (d.data.hulls.size() == wake::WakeSourceData::kMaxHulls)
    {
      gzerr << "[Wake] model [" << name << "]: at most "
            << wake::WakeSourceData::kMaxHulls
            << " hulls; the rest are left out\n";
      break;
    }
    wake::Hull h;
    if (e->HasElement("pose"))
    {
      const auto p = e->Get<math::Pose3d>("pose");
      h.pose = math::Pose3d(p.Pos(), math::Quaterniond(0, 0, p.Rot().Yaw()));
    }
    h.length = Size(e, "length", index, name);
    h.beam = Size(e, "beam", index, name);
    // No draft: the weight decides it, below
    const bool given = e->HasElement("draft");
    h.draft = given ? Size(e, "draft", index, name) : 0.0;
    ++index;
    if (h.length > 0.0 && h.beam > 0.0 && (h.draft > 0.0 || !given))
    {
      d.data.hulls.push_back(h);
      drafts += given;
    }
  }
  if (d.data.hulls.empty())
  {
    gzerr << "[Wake] model [" << name << "] has no hull; it leaves no wake\n";
    return;
  }
  if (drafts != 0 && drafts != d.data.hulls.size())
  {
    gzerr << "[Wake] model [" << name << "]: give every hull a <draft> or "
          << "none; the hulls without one leave no wake\n";
    std::vector<wake::Hull> kept;
    for (const auto &h : d.data.hulls)
    {
      if (h.draft > 0.0)
        kept.push_back(h);
    }
    d.data.hulls = kept;
  }
  else if (drafts == 0)
  {
    // The hollows hold the vehicle's weight
    double mass = 0.0;
    for (const Entity link : _ecm.Descendants(_entity))
    {
      if (const auto *in = _ecm.Component<components::Inertial>(link))
        mass += in->Data().MassMatrix().Mass();
    }
    if (!d.data.Carry(mass, density))
    {
      gzerr << "[Wake] model [" << name << "] has no mass to hold its "
            << "hulls' hollows and no <draft>; it leaves no wake\n";
      return;
    }
    gzmsg << "[Wake] model [" << name << "]: hollows "
          << d.data.hulls[0].draft * 100.0 << " cm deep hold its " << mass
          << " kg\n";
  }
  d.model = _entity;
  d.Write(_ecm);
}

}  // namespace gz::sim::maritime

GZ_ADD_PLUGIN(gz::sim::maritime::Wake, gz::sim::System,
              gz::sim::ISystemConfigure)
