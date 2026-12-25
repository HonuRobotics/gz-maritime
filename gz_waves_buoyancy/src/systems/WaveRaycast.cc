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
#include "WaveRaycast.hh"

#include <chrono>
#include <cmath>
#include <unordered_set>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>

#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/RaycastData.hh>
#include <gz/sim/components/World.hh>

#include "gz/sim/components/Wavefield.hh"
#include "gz/sim/waves/Eval.hh"

#include "../WaveRay.hh"

using namespace gz;
using namespace sim;
using namespace maritime;

class gz::sim::maritime::WaveRaycastPrivate
{
  /// \brief The world entity.
  public: Entity world{kNullEntity};

  /// \brief World z of the still water.
  public: double waterLevel{0.0};

  /// \brief Band around the still water the surface stays in [m].
  public: double maxWaveHeight{5.0};

  /// \brief Entities whose rays the physics casts this step.
  public: std::unordered_set<Entity> pending;
};

//////////////////////////////////////////////////
WaveRaycast::WaveRaycast()
  : dataPtr(std::make_unique<WaveRaycastPrivate>())
{
}

//////////////////////////////////////////////////
WaveRaycast::~WaveRaycast() = default;

//////////////////////////////////////////////////
void WaveRaycast::Configure(const Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    EntityComponentManager &_ecm,
    EventManager &/*_eventMgr*/)
{
  auto &d = *this->dataPtr;
  d.world = _entity;
  if (!_ecm.EntityHasComponentType(_entity, components::World::typeId))
  {
    d.world = _ecm.EntityByComponents(components::World());
    gzwarn << "WaveRaycast is a world system; using the world.\n";
  }
  d.waterLevel = _sdf->Get<double>("water_level", 0.0).first;
  const double h = _sdf->Get<double>("max_wave_height", 5.0).first;
  if (h > 0.0)
    d.maxWaveHeight = h;
  else
    gzerr << "WaveRaycast: <max_wave_height> must be positive, using 5\n";
}

//////////////////////////////////////////////////
System::PriorityType WaveRaycast::ConfigurePriority()
{
  // After the systems that ask for rays in PreUpdate (priority 0), so it
  // sees their requests; still after the physics (-64) in Update.
  return 1;
}

//////////////////////////////////////////////////
void WaveRaycast::PreUpdate(const UpdateInfo &_info,
    EntityComponentManager &_ecm)
{
  auto &d = *this->dataPtr;
  d.pending.clear();
  if (_info.paused)
    return;
  _ecm.Each<components::NeedsRaycast>(
      [&](const Entity &_entity, const components::NeedsRaycast *_needs)
      {
        if (_needs->Data())
          d.pending.insert(_entity);
        return true;
      });
}

//////////////////////////////////////////////////
void WaveRaycast::Update(const UpdateInfo &_info,
    EntityComponentManager &_ecm)
{
  auto &d = *this->dataPtr;
  if (_info.paused || d.pending.empty())
    return;

  const double t = std::chrono::duration<double>(_info.simTime).count();
  const auto *field = _ecm.Component<components::Wavefield>(d.world);
  const auto heightAt = [&](double _x, double _y)
  {
    return d.waterLevel +
           (field ? waves::SurfaceHeight(field->Data(), _x, _y, t) : 0.0);
  };
  const double minZ = d.waterLevel - d.maxWaveHeight;
  const double maxZ = d.waterLevel + d.maxWaveHeight;

  for (const Entity entity : d.pending)
  {
    auto *data = _ecm.Component<components::RaycastData>(entity);
    const auto *pose = _ecm.Component<components::WorldPose>(entity);
    if (nullptr == data || nullptr == pose)
      continue;
    const auto &rays = data->Data().rays;
    auto &results = data->Data().results;
    if (results.size() != rays.size())
      continue;

    const math::Pose3d &p = pose->Data();
    for (std::size_t i = 0; i < rays.size(); ++i)
    {
      const math::Vector3d start = p.Pos() + p.Rot().RotateVector(
          rays[i].start);
      const math::Vector3d end = p.Pos() + p.Rot().RotateVector(rays[i].end);
      const double f = waves_buoyancy::WaveRayFraction(
          start, end, heightAt, minZ, maxZ);
      const double physics = results[i].fraction;
      const bool water = std::isfinite(f) &&
          !(std::isfinite(physics) && physics <= f);
      if (!water)
        continue;

      const math::Vector3d hit = start + (end - start) * f;
      // Normal of the surface z = h(x, y), from its slope.
      const double e = 0.05;
      const math::Vector3d n = math::Vector3d(
          -(heightAt(hit.X() + e, hit.Y()) - heightAt(hit.X() - e, hit.Y())) /
              (2 * e),
          -(heightAt(hit.X(), hit.Y() + e) - heightAt(hit.X(), hit.Y() - e)) /
              (2 * e),
          1.0).Normalize();
      results[i].fraction = f;
      results[i].point = p.Rot().RotateVectorReverse(hit - p.Pos());
      results[i].normal = p.Rot().RotateVectorReverse(n);
    }
  }
}

GZ_ADD_PLUGIN(WaveRaycast,
              System,
              WaveRaycast::ISystemConfigure,
              WaveRaycast::ISystemConfigurePriority,
              WaveRaycast::ISystemPreUpdate,
              WaveRaycast::ISystemUpdate)

GZ_ADD_PLUGIN_ALIAS(WaveRaycast, "gz::sim::maritime::WaveRaycast")
