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
#ifndef GZ_WAVES_RENDERING_TEST_SERVERLOG_HH_
#define GZ_WAVES_RENDERING_TEST_SERVERLOG_HH_

#include <spdlog/sinks/base_sink.h>

#include <cstddef>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <gz/common/Console.hh>

namespace gz::sim::waves_rendering_test
{
/// \brief What the server logs, kept for the tests to read: what the water
/// visual reports shows nowhere else from outside.
class ServerLog : public spdlog::sinks::base_sink<std::mutex>
{
  /// \brief How many messages so far contain a text.
  /// \param[in] _part The text to look for.
  /// \return The count.
  public: std::size_t Count(const std::string &_part)
  {
    const std::lock_guard<std::mutex> lock(this->mutex_);
    std::size_t n{0};
    for (const auto &line : this->lines)
      n += line.find(_part) != std::string::npos;
    return n;
  }

  /// \brief Keep what the process logs from now on, messages included.
  /// \return The sink that keeps it.
  public: static std::shared_ptr<ServerLog> Keep()
  {
    common::Console::SetVerbosity(3);
    auto log = std::make_shared<ServerLog>();
    common::Console::Root().RawLogger().sinks().push_back(log);
    return log;
  }

  // Documentation inherited
  protected: void sink_it_(const spdlog::details::log_msg &_msg) override
  {
    this->lines.emplace_back(_msg.payload.data(), _msg.payload.size());
  }

  // Documentation inherited
  protected: void flush_() override {}

  /// \brief The messages.
  private: std::vector<std::string> lines;
};
}  // namespace gz::sim::waves_rendering_test

#endif  // GZ_WAVES_RENDERING_TEST_SERVERLOG_HH_
