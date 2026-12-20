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
#ifndef GZ_SIM_SYSTEMS_WAKEWORKER_HH_
#define GZ_SIM_SYSTEMS_WAKEWORKER_HH_

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include <gz/math/Vector2.hh>
#include <gz/math/Vector3.hh>

#include "gz/sim/wake/Wake.hh"

namespace gz::sim::wake
{
/// \brief The wakes of a world, stepped in a thread of their own, so
/// neither the simulation nor the renderer waits for them.
///
/// The simulation hands it where the vehicles are (Feed), as often as it
/// likes: only the latest is kept. The thread steps the wakes to it and
/// packs each field the renderer draws, as a texture reads it. The renderer
/// takes the latest packed frame when there is a newer one (Latest), and
/// says where it looks from (Focus), so the fields go to the vehicles it
/// sees.
class WakeWorker
{
  /// \brief One field, as the water's shaders read it.
  public: struct Field
  {
    /// \brief The window's south west corner and side, m.
    math::Vector2d origin;
    double side{0.0};

    /// \brief Cells per side.
    int cells{0};

    /// \brief Four floats a cell: height, slope east, slope north, foam;
    /// cell (I mod N, J mod N) of the world grid at 4 (i + j N).
    std::vector<float> rgba;
  };

  /// \brief What the renderer draws: every field, nearest the focus first.
  public: struct Frame
  {
    /// \brief Goes up with every frame packed.
    std::uint64_t generation{0};
    std::vector<Field> fields;
  };

  /// \param[in] _settings How each field is computed.
  /// \param[in] _fields At most this many fields.
  public: WakeWorker(const WakeSettings &_settings, std::size_t _fields);

  /// \brief Stops the thread.
  public: ~WakeWorker();

  public: WakeWorker(const WakeWorker &) = delete;
  public: WakeWorker &operator=(const WakeWorker &) = delete;

  /// \brief Where the vehicles are at a simulation time. Replaces what was
  /// handed before and not yet stepped to.
  public: void Feed(double _time,
                    std::map<std::uint64_t, Wakes::Source> _sources);

  /// \brief Where the renderer looks from.
  public: void Focus(const math::Vector3d &_point);

  /// \brief The latest frame, if newer than a generation. Shared, not
  /// copied: the thread packs the next one apart from it.
  /// \param[in] _since The generation the caller has.
  /// \return The frame, or null if there is no newer one.
  public: std::shared_ptr<const Frame> Latest(std::uint64_t _since);

  /// \brief Wait until everything fed has been stepped to and packed, for
  /// tests. \return False if that took longer than a timeout.
  public: bool Drain(double _seconds);

  private: void Run();

  private: Wakes wakes;
  private: std::mutex mutex;
  private: std::condition_variable wake;
  private: bool stop{false};
  private: bool pending{false};
  private: bool busy{false};
  private: double time{0.0};
  private: std::map<std::uint64_t, Wakes::Source> sources;
  private: math::Vector3d focus;
  private: std::shared_ptr<const Frame> frame;

  /// \brief What each field was when last packed, to pack only a change.
  private: std::map<std::uint64_t, std::pair<long, math::Vector2d>> packed;

  private: std::thread thread;
};
}  // namespace gz::sim::wake

#endif  // GZ_SIM_SYSTEMS_WAKEWORKER_HH_
