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
#include "WakeWorker.hh"

#include <chrono>
#include <memory>
#include <utility>

namespace gz::sim::wake
{
//////////////////////////////////////////////////
WakeWorker::WakeWorker(const WakeSettings &_settings,
                       std::size_t _fields)
  : wakes(_settings, _fields)
{
  this->thread = std::thread(&WakeWorker::Run, this);
}

//////////////////////////////////////////////////
WakeWorker::~WakeWorker()
{
  {
    const std::lock_guard<std::mutex> lock(this->mutex);
    this->stop = true;
  }
  this->wake.notify_all();
  if (this->thread.joinable())
    this->thread.join();
}

//////////////////////////////////////////////////
void WakeWorker::Feed(double _time,
                      std::map<std::uint64_t, Wakes::Source> _sources)
{
  {
    const std::lock_guard<std::mutex> lock(this->mutex);
    this->time = _time;
    this->sources = std::move(_sources);
    this->pending = true;
  }
  this->wake.notify_all();
}

//////////////////////////////////////////////////
void WakeWorker::Focus(const math::Vector3d &_point)
{
  const std::lock_guard<std::mutex> lock(this->mutex);
  this->focus = _point;
}

//////////////////////////////////////////////////
std::shared_ptr<const WakeWorker::Frame> WakeWorker::Latest(
    std::uint64_t _since)
{
  const std::lock_guard<std::mutex> lock(this->mutex);
  if (!this->frame || this->frame->generation <= _since)
    return nullptr;
  return this->frame;
}

//////////////////////////////////////////////////
bool WakeWorker::Drain(double _seconds)
{
  std::unique_lock<std::mutex> lock(this->mutex);
  return this->wake.wait_for(lock, std::chrono::duration<double>(_seconds),
      [this] { return !this->pending && !this->busy; });
}

//////////////////////////////////////////////////
void WakeWorker::Run()
{
  std::vector<Field> fields;
  std::uint64_t generation = 0;
  while (true)
  {
    double t;
    std::map<std::uint64_t, Wakes::Source> s;
    math::Vector3d f;
    {
      std::unique_lock<std::mutex> lock(this->mutex);
      this->wake.wait(lock, [this] { return this->stop || this->pending; });
      if (this->stop)
        return;
      t = this->time;
      s = std::move(this->sources);
      f = this->focus;
      this->pending = false;
      this->busy = true;
    }

    this->wakes.Update(t, s, f);

    // Pack the fields that changed, nearest the focus first; nothing new
    // to draw when none did and they are the same fields
    const auto ids = this->wakes.WithFields();
    bool changed = ids.size() != fields.size();
    fields.resize(ids.size());
    std::map<std::uint64_t, std::pair<long, math::Vector2d>> now;
    for (std::size_t k = 0; k < ids.size(); ++k)
    {
      const auto *field = this->wakes.Field(ids[k]);
      const auto mark = std::make_pair(field->Steps(), field->Origin());
      now[ids[k]] = mark;
      const auto was = this->packed.find(ids[k]);
      // The slot's field changed, or the slot holds another vehicle now
      const bool same = was != this->packed.end() && was->second == mark &&
          fields[k].cells == field->Settings().cells &&
          fields[k].origin == mark.second;
      if (same)
        continue;
      changed = true;
      const int n = field->Settings().cells;
      fields[k].origin = field->Origin();
      fields[k].side = field->Side();
      fields[k].cells = n;
      fields[k].rgba.resize(4 * static_cast<std::size_t>(n) * n);
      field->Pack(fields[k].rgba.data());
    }
    this->packed = std::move(now);

    // Copied before the lock, so the renderer never waits for it. The frame
    // it replaces is freed after the lock, if the renderer let go of it.
    std::shared_ptr<const Frame> next;
    if (changed)
      next = std::make_shared<const Frame>(Frame{++generation, fields});
    {
      const std::lock_guard<std::mutex> lock(this->mutex);
      if (next)
        this->frame.swap(next);
      this->busy = false;
    }
    this->wake.notify_all();
  }
}
}  // namespace gz::sim::wake
