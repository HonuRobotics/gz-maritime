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
#include "CameraPipeline.hh"

#include <gz/msgs/param.pb.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
// One file of a library registers with Register.hh (CameraGlare.cc); the
// others with RegisterMore.hh
#include <gz/plugin/RegisterMore.hh>
#include <gz/sim/Conversions.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/transport/Node.hh>

#include "gz/sim/camera_effects/CameraPassClient.hh"
#include "gz/sim/camera_effects/Pipeline.hh"

using namespace gz;
using namespace sim;
using namespace maritime;

namespace
{
/// \brief A message value as a number.
/// \param[in] _value The value.
/// \param[out] _out The number.
/// \return False for a type that is not a number or a value not finite.
bool Number(const msgs::Any &_value, double &_out)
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
}  // namespace

class gz::sim::maritime::CameraPipelinePrivate
{
  /// \brief Apply the messages that came.
  public: void TakeMessages();

  /// \brief Guards what the render thread reads: the parameters, the
  /// skew and enabled.
  public: std::mutex mutex;
  public: camera_effects::PipelineParams params;
  public: camera_effects::ShutterSkew skew;
  public: bool enabled{true};

  /// \brief Rates added to the link's own, from the set topic, rad/s.
  public: camera_effects::CameraRates added;

  /// \brief The sensor's link, and the noise's seed.
  public: Entity link{kNullEntity};
  public: unsigned int seed{1u};

  /// \brief Whether the plugin is on a camera, and its topics are up.
  public: bool configured{false};
  public: bool advertised{false};

  /// \brief When the state was last published.
  public: std::chrono::steady_clock::duration lastState{0};
  public: bool published{false};

  /// \brief What the set topic asked for.
  public: std::shared_ptr<Mailbox> mailbox{std::make_shared<Mailbox>()};

  /// \brief Transport.
  public: transport::Node node;
  public: transport::Node::Publisher statePub;

  /// \brief The pass on the camera. Last, so it is destroyed first: it
  /// cuts the scene update and the pass's link, waiting for a call in
  /// progress, while the mutex and what the render thread reads are still
  /// here.
  public: CameraPassClient client;
};

//////////////////////////////////////////////////
void CameraPipelinePrivate::TakeMessages()
{
  std::vector<msgs::Param> messages;
  {
    const std::lock_guard<std::mutex> lock(this->mailbox->mutex);
    messages.swap(this->mailbox->messages);
  }
  if (messages.empty())
    return;
  const std::lock_guard<std::mutex> lock(this->mutex);
  camera_effects::PipelineParams next = this->params;
  for (const auto &msg : messages)
  {
    for (const auto &[key, value] : msg.params())
    {
      double number{0.0};
      double *into = nullptr;
      if (key == "exposure") into = &next.exposure;
      else if (key == "vignette") into = &next.vignette;
      else if (key == "noise") into = &next.noise;
      else if (key == "readout_time") into = &next.readoutTime;
      else if (key == "compression") into = &next.compression;
      else if (key == "white_balance_r") into = &next.whiteBalance.X();
      else if (key == "white_balance_g") into = &next.whiteBalance.Y();
      else if (key == "white_balance_b") into = &next.whiteBalance.Z();
      else if (key == "yaw_rate") into = &this->added.yaw;
      else if (key == "pitch_rate") into = &this->added.pitch;
      else if (key == "roll_rate") into = &this->added.roll;
      if (!into && key != "enabled")
      {
        gzwarn << "[pipeline] unknown key [" << key << "] on "
               << this->client.Base() << "/set\n";
        continue;
      }
      if (!Number(value, number))
      {
        gzwarn << "[pipeline] [" << key << "] is not a finite number\n";
        continue;
      }
      if (into)
        *into = number;
      else
        this->enabled = number != 0.0;
    }
  }
  this->params = camera_effects::Sanitize(next);
  // A camera does not turn faster than this, whatever it is told
  this->added.yaw = std::clamp(this->added.yaw, -50.0, 50.0);
  this->added.pitch = std::clamp(this->added.pitch, -50.0, 50.0);
  this->added.roll = std::clamp(this->added.roll, -50.0, 50.0);
}

//////////////////////////////////////////////////
CameraPipeline::CameraPipeline()
  : dataPtr(std::make_unique<CameraPipelinePrivate>())
{
}

//////////////////////////////////////////////////
CameraPipeline::~CameraPipeline() = default;

//////////////////////////////////////////////////
void CameraPipeline::Configure(const Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    EntityComponentManager &_ecm, EventManager &_eventMgr)
{
  auto &d = *this->dataPtr;
  camera_effects::PipelineParams params;
  params.whiteBalance =
      _sdf->Get<math::Vector3d>("white_balance", params.whiteBalance).first;
  params.exposure = _sdf->Get<double>("exposure", params.exposure).first;
  params.vignette = _sdf->Get<double>("vignette", params.vignette).first;
  params.noise = _sdf->Get<double>("noise", params.noise).first;
  params.readoutTime =
      _sdf->Get<double>("readout_time", params.readoutTime).first;
  params.compression =
      _sdf->Get<double>("compression", params.compression).first;
  d.params = camera_effects::Sanitize(params);
  d.enabled = _sdf->Get<bool>("enabled", true).first;
  d.seed = _sdf->Get<unsigned int>("seed", 1u).first;

  CameraPassClient::Setup setup;
  setup.label = "pipeline";
  setup.fragmentShader = "pipeline_fs_330.glsl";
  // The electronics come last: after what is on the glass, the lens, and
  // the camera's own distortion and noise
  setup.order = CameraPassClient::kElectronics;
  CameraPipelinePrivate *self = this->dataPtr.get();
  setup.pull = [self](double _stamp, float *_fx)
  {
    const std::lock_guard<std::mutex> lock(self->mutex);
    const double gain = std::pow(2.0, self->params.exposure);
    _fx[0] = static_cast<float>(self->params.whiteBalance.X() * gain);
    _fx[1] = static_cast<float>(self->params.whiteBalance.Y() * gain);
    _fx[2] = static_cast<float>(self->params.whiteBalance.Z() * gain);
    _fx[3] = 0.0f;
    _fx[4] = static_cast<float>(self->params.vignette);
    _fx[5] = static_cast<float>(self->params.noise);
    _fx[6] = static_cast<float>(self->params.compression);
    // A number per frame for the noise, from its stamp and the seed: the
    // same run draws the same noise
    _fx[7] = static_cast<float>(
        std::fmod(_stamp * 1000.0 + 7.0 * (self->seed % 1000u), 4096.0));
    _fx[8] = static_cast<float>(self->skew.across);
    _fx[9] = static_cast<float>(self->skew.down);
    _fx[10] = static_cast<float>(self->skew.turn);
    _fx[11] = 0.0f;
  };
  setup.wanted = [self]()
  {
    const std::lock_guard<std::mutex> lock(self->mutex);
    return self->enabled &&
        camera_effects::PipelineDraws(self->params, self->skew);
  };
  d.configured = d.client.Configure(_entity, _ecm, _eventMgr, setup);
  if (!d.configured)
    return;
  if (const auto *parent = _ecm.Component<components::ParentEntity>(_entity))
  {
    d.link = parent->Data();
    // The link's velocity, worked out by gz-sim
    Link(d.link).EnableVelocityChecks(_ecm, true);
  }
}

//////////////////////////////////////////////////
void CameraPipeline::PostUpdate(const UpdateInfo &_info,
    const EntityComponentManager &_ecm)
{
  auto &d = *this->dataPtr;
  if (!d.configured || !d.client.Name(_ecm))
    return;
  if (!d.advertised)
  {
    std::shared_ptr<Mailbox> box = d.mailbox;
    std::function<void(const msgs::Param &)> onSet =
        [box](const msgs::Param &_msg)
        {
          const std::lock_guard<std::mutex> lock(box->mutex);
          if (box->messages.size() < 64)
            box->messages.push_back(_msg);
        };
    d.node.Subscribe(d.client.Base() + "/set", onSet);
    d.statePub = d.node.Advertise<msgs::Param>(d.client.Base() + "/state");
    d.advertised = true;
  }
  d.TakeMessages();

  // How fast the camera turns: its link's angular velocity, from gz-sim,
  // only with a rolling shutter to skew; and what the topic adds
  camera_effects::PipelineParams params;
  camera_effects::CameraRates rates;
  bool enabled{true};
  {
    const std::lock_guard<std::mutex> lock(d.mutex);
    params = d.params;
    rates = d.added;
    enabled = d.enabled;
  }
  if (params.readoutTime > 0.0 && d.link != kNullEntity)
  {
    const auto turning = Link(d.link).WorldAngularVelocity(_ecm);
    if (turning)
    {
      const camera_effects::CameraRates own = camera_effects::RatesInCamera(
          *turning, worldPose(d.client.Sensor(), _ecm).Rot());
      rates.yaw += own.yaw;
      rates.pitch += own.pitch;
      rates.roll += own.roll;
    }
  }
  const camera_effects::ShutterSkew skew = camera_effects::RollingShutter(
      rates, params.readoutTime, d.client.Hfov(), d.client.Aspect());
  {
    const std::lock_guard<std::mutex> lock(d.mutex);
    d.skew = skew;
  }

  if (_info.simTime < d.lastState)
    d.lastState = std::chrono::steady_clock::duration::zero();
  const bool due = !d.published ||
      _info.simTime - d.lastState >= std::chrono::milliseconds(200);
  if (!due || _info.paused)
    return;
  msgs::Param msg;
  *msg.mutable_header()->mutable_stamp() = convert<msgs::Time>(_info.simTime);
  auto &p = *msg.mutable_params();
  const auto number = [&p](const char *_key, double _value)
  {
    p[_key].set_type(msgs::Any::DOUBLE);
    p[_key].set_double_value(_value);
  };
  const auto flag = [&p](const char *_key, bool _value)
  {
    p[_key].set_type(msgs::Any::BOOLEAN);
    p[_key].set_bool_value(_value);
  };
  number("white_balance_r", params.whiteBalance.X());
  number("white_balance_g", params.whiteBalance.Y());
  number("white_balance_b", params.whiteBalance.Z());
  number("exposure", params.exposure);
  number("vignette", params.vignette);
  number("noise", params.noise);
  number("readout_time", params.readoutTime);
  number("compression", params.compression);
  number("yaw_rate", rates.yaw);
  number("pitch_rate", rates.pitch);
  number("roll_rate", rates.roll);
  flag("enabled", enabled);
  flag("attached", d.client.Attached());
  flag("drawing", d.client.Drawing());
  d.statePub.Publish(msg);
  d.lastState = _info.simTime;
  d.published = true;
}

GZ_ADD_PLUGIN(gz::sim::maritime::CameraPipeline,
              gz::sim::System,
              gz::sim::maritime::CameraPipeline::ISystemConfigure,
              gz::sim::maritime::CameraPipeline::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(gz::sim::maritime::CameraPipeline,
                    "gz::sim::maritime::CameraPipeline")
