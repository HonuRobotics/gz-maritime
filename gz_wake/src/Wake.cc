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
#include "gz/sim/wake/Wake.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <utility>

#include <gz/math/Quaternion.hh>

namespace gz::sim::wake
{
namespace
{
/// \brief A hull farther than this above or below the surface, plus its
/// draft, presses on nothing, m.
constexpr double kReach = 0.5;

/// \brief Seconds for a hull to come to the water or leave it.
constexpr double kRamp = 1.0;

/// \brief At most this many steps an update; beyond, time is skipped.
constexpr int kMaxSteps = 30;

/// \brief An update this long after the last, s, or a vehicle this fast,
/// m/s, is a jump: no wake is drawn along it.
constexpr double kJumpTime = 1.0;
constexpr double kJumpSpeed = 50.0;

/// \brief How far ahead of its vehicle a field is centred, s of travel, and
/// at most a quarter of the field's side.
constexpr double kLookAhead = 3.0;

/// \brief A vehicle's velocity is its motion from step to step, smoothed
/// over this long, s: fed a pose that holds for several updates and then
/// jumps, as a simulation stepped a frame at a time does, the motion between
/// two updates is either nothing or a burst.
constexpr double kVelocityTime = 0.3;

bool Positive(double _v)
{
  return _v > 0.0 && std::isfinite(_v);
}
}  // namespace

//////////////////////////////////////////////////
bool Hull::operator==(const Hull &_other) const
{
  return this->pose == _other.pose && this->length == _other.length &&
         this->beam == _other.beam && this->draft == _other.draft;
}

//////////////////////////////////////////////////
bool WakeSourceData::Carry(double _mass, double _density)
{
  if (!Positive(_mass) || !Positive(_density) || this->hulls.empty())
    return false;
  double area = 0.0;
  for (const auto &h : this->hulls)
    area += h.length * h.beam;
  if (!Positive(area))
    return false;
  const double depth = _mass / (_density * kHollowVolume * area);
  for (auto &h : this->hulls)
    h.draft = depth;
  return true;
}

//////////////////////////////////////////////////
bool WakeSourceData::operator==(const WakeSourceData &_other) const
{
  return this->hulls == _other.hulls;
}

//////////////////////////////////////////////////
std::ostream &operator<<(std::ostream &_out, const WakeSourceData &_data)
{
  const auto precision = _out.precision(17);
  _out << _data.hulls.size();
  for (const auto &h : _data.hulls)
  {
    _out << " " << h.pose.Pos().X() << " " << h.pose.Pos().Y() << " "
         << h.pose.Pos().Z() << " " << h.pose.Rot().Yaw() << " " << h.length
         << " " << h.beam << " " << h.draft;
  }
  _out.precision(precision);
  return _out;
}

//////////////////////////////////////////////////
std::istream &operator>>(std::istream &_in, WakeSourceData &_data)
{
  std::size_t count = 0;
  if (!(_in >> count) || count > WakeSourceData::kMaxHulls)
  {
    _in.setstate(std::ios::failbit);
    return _in;
  }
  WakeSourceData read;
  for (std::size_t i = 0; i < count; ++i)
  {
    double x, y, z, yaw;
    Hull h;
    if (!(_in >> x >> y >> z >> yaw >> h.length >> h.beam >> h.draft) ||
        !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
        !std::isfinite(yaw) || !Positive(h.length) || !Positive(h.beam) ||
        !Positive(h.draft))
    {
      _in.setstate(std::ios::failbit);
      return _in;
    }
    h.pose = math::Pose3d(x, y, z, 0, 0, yaw);
    read.hulls.push_back(h);
  }
  _data = read;
  return _in;
}

//////////////////////////////////////////////////
class Wakes::Implementation
{
  /// \brief One vehicle.
  public: struct Track
  {
    /// \brief Its hulls.
    WakeSourceData data;

    /// \brief Its pose at the last two updates, and when.
    math::Pose3d before;
    double beforeTime{0.0};
    math::Pose3d now;
    double nowTime{0.0};

    /// \brief Its velocity, m/s, and how hard it presses, as last stepped.
    math::Vector2d velocity;
    double strength{0.0};

    /// \brief Where it was at the last step, once it has been stepped.
    std::optional<math::Vector2d> steppedAt;

    /// \brief Its field, if it has one, and the hulls it last stepped.
    std::unique_ptr<WakeField> field;
    std::vector<HullAt> stepped;

    /// \brief Where it went, and when it was last written down.
    std::deque<TrailPoint> trail;
    double trailTime{-std::numeric_limits<double>::infinity()};

    /// \brief Its distance from the focus.
    double distance{0.0};
  };

  public: explicit Implementation(const WakeSettings &_s, std::size_t _fields)
    : settings(_s), fields(_fields)
  {
    this->settings.Validate();
  }

  /// \brief Step every vehicle to a time.
  public: void StepTo(double _t, const Wakes::Surface &_surface)
  {
    const double dt = this->settings.step;
    for (auto &[key, track] : this->tracks)
    {
      (void)key;
      const double span = track.nowTime - track.beforeTime;
      const double a = span > 0.0 ?
          std::clamp((_t - track.beforeTime) / span, 0.0, 1.0) : 1.0;
      math::Pose3d pose(
          track.before.Pos() + (track.now.Pos() - track.before.Pos()) * a,
          math::Quaterniond::Slerp(a, track.before.Rot(), track.now.Rot(),
                                   true));
      const math::Vector2d at(pose.Pos().X(), pose.Pos().Y());
      if (track.steppedAt)
      {
        const math::Vector2d moved = (at - *track.steppedAt) / dt;
        track.velocity += (moved - track.velocity) *
            (1.0 - std::exp(-dt / kVelocityTime));
      }
      else
      {
        // The first step: as it moved between the last two updates
        track.velocity = span > 0.0 ?
            math::Vector2d(track.now.Pos().X() - track.before.Pos().X(),
                           track.now.Pos().Y() - track.before.Pos().Y()) / span :
            math::Vector2d::Zero;
      }
      track.steppedAt = at;

      std::vector<HullAt> hulls;
      bool wet = false;
      double across = 0.0;
      for (const auto &h : track.data.hulls)
      {
        const math::Pose3d w = pose * h.pose;
        const double surface = _surface ?
            _surface(w.Pos().X(), w.Pos().Y()) : 0.0;
        wet = wet || std::abs(w.Pos().Z() - surface) <= kReach + h.draft;
        HullAt at;
        at.centre.Set(w.Pos().X(), w.Pos().Y());
        at.yaw = w.Rot().Yaw();
        at.length = h.length;
        at.beam = h.beam;
        at.draft = h.draft;
        at.velocity = track.velocity;
        hulls.push_back(at);
        across = std::max(across, 2.0 * std::abs(h.pose.Pos().Y()) + h.beam);
      }
      const double target = wet ? 1.0 : 0.0;
      if (track.strength < target)
        track.strength = std::min(target, track.strength + dt / kRamp);
      else if (track.strength > target)
        track.strength = std::max(target, track.strength - dt / kRamp);
      for (auto &h : hulls)
        h.strength = track.strength;

      const double speed = track.velocity.Length();
      if (track.strength > 0.0 && speed > this->settings.foamSpeed &&
          _t - track.trailTime >= kTrailPeriod - 1e-9)
      {
        track.trail.push_back({math::Vector2d(pose.Pos().X(), pose.Pos().Y()),
                               _t, speed, across});
        while (track.trail.size() > kTrailPoints)
          track.trail.pop_front();
        track.trailTime = _t;
      }

      if (!track.field)
        continue;
      math::Vector2d ahead = track.velocity * kLookAhead;
      const double most = 0.25 * track.field->Side();
      if (ahead.Length() > most)
        ahead = ahead.Normalized() * most;
      track.field->Centre(
          math::Vector2d(pose.Pos().X(), pose.Pos().Y()) + ahead);
      if (track.field->Quiet() && Same(hulls, track.stepped))
        continue;
      track.field->Step(hulls);
      track.stepped = hulls;
    }
  }

  /// \brief The same hulls, where they were, as hard.
  private: static bool Same(const std::vector<HullAt> &_a,
                            const std::vector<HullAt> &_b)
  {
    if (_a.size() != _b.size())
      return false;
    for (std::size_t i = 0; i < _a.size(); ++i)
    {
      if (_a[i].centre != _b[i].centre || _a[i].yaw != _b[i].yaw ||
          _a[i].strength != _b[i].strength ||
          _a[i].velocity != _b[i].velocity)
      {
        return false;
      }
    }
    return true;
  }

  /// \brief Give fields to the vehicles nearest the focus.
  public: void Allot(const math::Vector3d &_focus)
  {
    std::vector<std::pair<double, std::uint64_t>> order;
    for (auto &[key, track] : this->tracks)
    {
      track.distance = track.now.Pos().Distance(_focus);
      order.emplace_back(track.distance, key);
    }
    std::sort(order.begin(), order.end());
    this->nearest.clear();
    for (std::size_t i = 0; i < order.size(); ++i)
    {
      auto &track = this->tracks.at(order[i].second);
      if (i < this->fields)
      {
        if (!track.field)
        {
          track.field = std::make_unique<WakeField>(this->settings);
          track.stepped.clear();
        }
        this->nearest.push_back(order[i].second);
      }
      else
      {
        track.field.reset();
      }
    }
  }

  public: WakeSettings settings;
  public: std::size_t fields;
  public: std::map<std::uint64_t, Track> tracks;
  public: std::vector<std::uint64_t> nearest;

  /// \brief The last update's time, and the last step's; negative before
  /// the first update.
  public: double updated{-1.0};
  public: double stepped{-1.0};
};

//////////////////////////////////////////////////
Wakes::Wakes(const WakeSettings &_settings, std::size_t _fields)
  : impl(std::make_unique<Implementation>(_settings, _fields))
{
}

//////////////////////////////////////////////////
Wakes::~Wakes() = default;
Wakes::Wakes(Wakes &&) noexcept = default;
Wakes &Wakes::operator=(Wakes &&) noexcept = default;

//////////////////////////////////////////////////
const WakeSettings &Wakes::Settings() const
{
  return this->impl->settings;
}

//////////////////////////////////////////////////
void Wakes::Update(double _time,
                   const std::map<std::uint64_t, Source> &_sources,
                   const math::Vector3d &_focus, const Surface &_surface)
{
  auto &d = *this->impl;
  if (!std::isfinite(_time))
    return;
  // Back in time: a reset
  if (d.updated >= 0.0 && _time < d.updated)
    this->Clear();
  const bool first = d.updated < 0.0;

  // Gone, new and moved
  for (auto it = d.tracks.begin(); it != d.tracks.end();)
  {
    if (_sources.count(it->first) == 0u)
      it = d.tracks.erase(it);
    else
      ++it;
  }
  for (const auto &[key, source] : _sources)
  {
    auto found = d.tracks.find(key);
    if (found == d.tracks.end())
    {
      Implementation::Track track;
      track.before = track.now = source.pose;
      track.beforeTime = track.nowTime = _time;
      track.data = source.data;
      d.tracks.emplace(key, std::move(track));
      continue;
    }
    auto &track = found->second;
    track.data = source.data;
    track.before = track.now;
    track.beforeTime = track.nowTime;
    track.now = source.pose;
    track.nowTime = _time;
    const double span = track.nowTime - track.beforeTime;
    const double moved = track.now.Pos().Distance(track.before.Pos());
    if (span > kJumpTime || (span > 0.0 && moved / span > kJumpSpeed))
    {
      // A jump: start again from here
      track.before = track.now;
      track.beforeTime = track.nowTime;
      if (track.field)
        track.field->Clear();
      track.stepped.clear();
      track.trail.clear();
      track.steppedAt.reset();
      track.velocity = math::Vector2d::Zero;
    }
  }
  d.Allot(_focus);
  d.updated = _time;
  if (first)
  {
    d.stepped = _time;
    return;
  }

  const double dt = d.settings.step;
  int steps = static_cast<int>(std::floor((_time - d.stepped) / dt + 1e-9));
  if (steps > kMaxSteps)
  {
    d.stepped += (steps - kMaxSteps) * dt;
    steps = kMaxSteps;
  }
  for (int i = 0; i < steps; ++i)
  {
    d.stepped += dt;
    d.StepTo(d.stepped, _surface);
  }
}

//////////////////////////////////////////////////
void Wakes::Clear()
{
  this->impl->tracks.clear();
  this->impl->nearest.clear();
  this->impl->updated = -1.0;
  this->impl->stepped = -1.0;
}

//////////////////////////////////////////////////
std::vector<std::uint64_t> Wakes::WithFields() const
{
  return this->impl->nearest;
}

//////////////////////////////////////////////////
const WakeField *Wakes::Field(std::uint64_t _key) const
{
  const auto it = this->impl->tracks.find(_key);
  return it == this->impl->tracks.end() ? nullptr : it->second.field.get();
}

//////////////////////////////////////////////////
const std::deque<TrailPoint> *Wakes::Trail(std::uint64_t _key) const
{
  const auto it = this->impl->tracks.find(_key);
  return it == this->impl->tracks.end() ? nullptr : &it->second.trail;
}

//////////////////////////////////////////////////
math::Vector2d Wakes::Velocity(std::uint64_t _key) const
{
  const auto it = this->impl->tracks.find(_key);
  return it == this->impl->tracks.end() ? math::Vector2d::Zero :
                                          it->second.velocity;
}

//////////////////////////////////////////////////
double Wakes::Height(const math::Vector2d &_point, std::uint64_t _except) const
{
  double h = 0.0;
  for (const auto &[key, track] : this->impl->tracks)
  {
    if (key != _except && track.field)
      h += track.field->Height(_point);
  }
  return h;
}

//////////////////////////////////////////////////
double Wakes::Time() const
{
  return this->impl->stepped;
}
}  // namespace gz::sim::wake
