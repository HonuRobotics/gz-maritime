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
#ifndef GZ_SIM_SYSTEMS_CAMERA_EFFECTS_SETTOPIC_HH_
#define GZ_SIM_SYSTEMS_CAMERA_EFFECTS_SETTOPIC_HH_

// What the effects' systems share for their set topics; private to the
// library.

#include <gz/msgs/param.pb.h>

#include <cmath>
#include <mutex>
#include <vector>

namespace gz::sim::maritime::set_topic
{
/// \brief A message value as a number.
/// \param[in] _value The value.
/// \param[out] _out The number.
/// \return False for a type that is not a number or a value not finite.
inline bool Number(const msgs::Any &_value, double &_out)
{
  switch (_value.type())
  {
    case msgs::Any::DOUBLE: _out = _value.double_value(); break;
    case msgs::Any::INT32: _out = _value.int_value(); break;
    case msgs::Any::BOOLEAN: _out = _value.bool_value() ? 1.0 : 0.0; break;
    default: return false;
  }
  return std::isfinite(_out);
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
}  // namespace gz::sim::maritime::set_topic

#endif
