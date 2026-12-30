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
#include "WakeWaves.hh"

#include <chrono>
#include <cmath>
#include <condition_variable>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

#include <gz/common/Console.hh>
#include <gz/plugin/RegisterMore.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Name.hh>
#include <sdf/Element.hh>

#include "gz/sim/components/WakeSource.hh"
#include "gz/sim/wake/Wake.hh"
#include "gz/sim/wake/WakeHeights.hh"

namespace gz::sim::maritime
{
class WakeWavesPrivate
{
  public: ~WakeWavesPrivate()
  {
    {
      const std::lock_guard<std::mutex> lock(this->mutex);
      this->stop = true;
    }
    this->cv.notify_all();
    if (this->thread.joinable())
      this->thread.join();
    if (!this->world.empty())
      wake::PublishWakeHeights(this->world, nullptr);
  }

  /// \brief Step the wakes to a time in the thread.
  public: void Start(double _time,
                     std::map<std::uint64_t, wake::Wakes::Source> _sources)
  {
    {
      const std::lock_guard<std::mutex> lock(this->mutex);
      this->time = _time;
      this->sources = std::move(_sources);
      this->busy = true;
    }
    this->cv.notify_all();
  }

  /// \brief Wait for the step started last; its heights, or null if none
  /// was started.
  public: std::shared_ptr<const wake::WakeHeights> Finish()
  {
    std::unique_lock<std::mutex> lock(this->mutex);
    this->cv.wait(lock, [this] { return !this->busy; });
    return std::move(this->done);
  }

  public: void Run()
  {
    while (true)
    {
      double t;
      std::map<std::uint64_t, wake::Wakes::Source> s;
      {
        std::unique_lock<std::mutex> lock(this->mutex);
        this->cv.wait(lock, [this] { return this->stop || this->busy; });
        if (this->stop)
          return;
        t = this->time;
        s = std::move(this->sources);
      }
      // Fields go to the vehicles nearest the middle of the fleet
      math::Vector3d middle;
      for (const auto &[key, source] : s)
      {
        (void)key;
        middle += source.pose.Pos() / static_cast<double>(s.size());
      }
      const double level = this->level;
      this->wakes->Update(t, s, middle,
          [level](double, double) { return level; });
      auto heights = std::make_shared<const wake::WakeHeights>(*this->wakes);
      {
        const std::lock_guard<std::mutex> lock(this->mutex);
        this->done = std::move(heights);
        this->busy = false;
      }
      this->cv.notify_all();
    }
  }

  public: std::string world;
  public: double level{0.0};
  public: std::unique_ptr<wake::Wakes> wakes;

  /// \brief The step of the wakes last started, counted in steps.
  public: long last{-1};

  public: std::mutex mutex;
  public: std::condition_variable cv;
  public: bool stop{false};
  public: bool busy{false};
  public: double time{0.0};
  public: std::map<std::uint64_t, wake::Wakes::Source> sources;
  public: std::shared_ptr<const wake::WakeHeights> done;
  public: std::thread thread;
};

//////////////////////////////////////////////////
WakeWaves::WakeWaves() : dataPtr(std::make_unique<WakeWavesPrivate>())
{
}

//////////////////////////////////////////////////
WakeWaves::~WakeWaves() = default;

//////////////////////////////////////////////////
void WakeWaves::Configure(const Entity &_entity,
                          const std::shared_ptr<const sdf::Element> &_sdf,
                          EntityComponentManager &_ecm, EventManager &)
{
  auto &d = *this->dataPtr;
  const auto *name = _ecm.Component<components::Name>(_entity);
  if (_entity != worldEntity(_ecm) || !name)
  {
    gzerr << "[WakeWaves] goes in a <world>; no wakes are felt\n";
    return;
  }
  wake::WakeSettings settings;
  settings.cell = 0.3;
  settings.cells = _sdf->Get<int>("cells", settings.cells).first;
  settings.cell = _sdf->Get<double>("cell", settings.cell).first;
  std::string why;
  if (!settings.Validate(&why))
    gzerr << "[WakeWaves] " << why;
  int vehicles = _sdf->Get<int>("vehicles", 4).first;
  if (vehicles < 1 || vehicles > 8)
  {
    gzerr << "[WakeWaves] <vehicles> is from 1 to 8, not " << vehicles
          << "; using 4\n";
    vehicles = 4;
  }
  d.level = _sdf->Get<double>("water_level", 0.0).first;
  d.wakes = std::make_unique<wake::Wakes>(settings,
                                          static_cast<std::size_t>(vehicles));
  d.world = name->Data();
  d.thread = std::thread(&WakeWavesPrivate::Run, &d);
}

//////////////////////////////////////////////////
void WakeWaves::PreUpdate(const UpdateInfo &_info,
                          EntityComponentManager &_ecm)
{
  auto &d = *this->dataPtr;
  if (!d.wakes || _info.paused)
    return;
  const double t = std::chrono::duration<double>(_info.simTime).count();
  const double step = d.wakes->Settings().step;
  const long k = static_cast<long>(std::floor(t / step + 1e-9));
  if (k == d.last)
    return;
  // The step started last is done, or done soon: what the physics feels
  // until the next. Then start the next.
  if (auto heights = d.Finish())
    wake::PublishWakeHeights(d.world, std::move(heights));
  std::map<std::uint64_t, wake::Wakes::Source> sources;
  _ecm.Each<components::WakeSource>(
      [&](const Entity &_e, const components::WakeSource *_w) -> bool
      {
        sources[_e] = {worldPose(_e, _ecm), _w->Data()};
        return true;
      });
  d.Start(t, std::move(sources));
  d.last = k;
}

//////////////////////////////////////////////////
void WakeWaves::Reset(const UpdateInfo &, EntityComponentManager &)
{
  auto &d = *this->dataPtr;
  if (!d.wakes)
    return;
  d.Finish();
  d.wakes->Clear();
  d.last = -1;
  wake::PublishWakeHeights(d.world,
                           std::make_shared<const wake::WakeHeights>());
}
}  // namespace gz::sim::maritime

GZ_ADD_PLUGIN(gz::sim::maritime::WakeWaves, gz::sim::System,
              gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate,
              gz::sim::ISystemReset)
