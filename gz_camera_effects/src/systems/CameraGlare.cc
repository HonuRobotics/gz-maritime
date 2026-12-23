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
#include "CameraGlare.hh"

#include <gz/msgs/param.pb.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Conversions.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Light.hh>
#include <gz/sim/components/Name.hh>
#include <gz/transport/Node.hh>
#include <sdf/Light.hh>

#include "gz/sim/camera_effects/CameraPassClient.hh"
#include "gz/sim/camera_effects/Glare.hh"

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

class gz::sim::maritime::CameraGlarePrivate
{
  /// \brief Apply the messages that came.
  public: void TakeMessages();

  /// \brief Find the sun: the light named, or the first directional light
  /// that is on.
  /// \param[in] _ecm The entity component manager.
  public: void FindSun(const EntityComponentManager &_ecm);

  /// \brief Guards what the render thread reads: the parameters, the sun
  /// in the image, its brightness and colour, and enabled.
  public: std::mutex mutex;
  public: camera_effects::GlareParams params;
  public: camera_effects::SunInImage sun;
  public: double sunBrightness{0.0};
  public: math::Vector3d sunColour{1.0, 1.0, 1.0};
  public: bool enabled{true};

  /// \brief The sun's light and name, the name asked for, and the step
  /// it was last looked for.
  public: Entity sunEntity{kNullEntity};
  public: std::string sunName;
  public: std::chrono::steady_clock::duration lookedAt{-1};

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
void CameraGlarePrivate::TakeMessages()
{
  std::vector<msgs::Param> messages;
  {
    const std::lock_guard<std::mutex> lock(this->mailbox->mutex);
    messages.swap(this->mailbox->messages);
  }
  if (messages.empty())
    return;
  const std::lock_guard<std::mutex> lock(this->mutex);
  camera_effects::GlareParams next = this->params;
  for (const auto &msg : messages)
  {
    for (const auto &[key, value] : msg.params())
    {
      double number{0.0};
      const bool known = key == "veil" || key == "bloom" || key == "flare" ||
          key == "threshold" || key == "enabled";
      if (!known)
      {
        gzwarn << "[glare] unknown key [" << key << "] on "
               << this->client.Base() << "/set\n";
        continue;
      }
      if (!Number(value, number))
      {
        gzwarn << "[glare] [" << key << "] is not a finite number\n";
        continue;
      }
      if (key == "enabled")
        this->enabled = number != 0.0;
      else
      {
        (key == "veil" ? next.veil : key == "bloom" ? next.bloom :
         key == "flare" ? next.flare : next.threshold) = number;
      }
    }
  }
  this->params = camera_effects::Sanitize(next);
}

//////////////////////////////////////////////////
void CameraGlarePrivate::FindSun(const EntityComponentManager &_ecm)
{
  this->sunEntity = kNullEntity;
  _ecm.Each<components::Light, components::Name>(
      [&](const Entity &_entity, const components::Light *_light,
          const components::Name *_name) -> bool
      {
        if (_light->Data().Type() != sdf::LightType::DIRECTIONAL)
          return true;
        if (this->sunName.empty() ? !_light->Data().LightOn() :
            _name->Data() != this->sunName)
        {
          return true;
        }
        this->sunEntity = _entity;
        return false;
      });
}

//////////////////////////////////////////////////
CameraGlare::CameraGlare() : dataPtr(std::make_unique<CameraGlarePrivate>())
{
}

//////////////////////////////////////////////////
CameraGlare::~CameraGlare() = default;

//////////////////////////////////////////////////
void CameraGlare::Configure(const Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    EntityComponentManager &_ecm, EventManager &_eventMgr)
{
  auto &d = *this->dataPtr;
  camera_effects::GlareParams params;
  params.veil = _sdf->Get<double>("veil", params.veil).first;
  params.bloom = _sdf->Get<double>("bloom", params.bloom).first;
  params.flare = _sdf->Get<double>("flare", params.flare).first;
  params.threshold = _sdf->Get<double>("threshold", params.threshold).first;
  d.params = camera_effects::Sanitize(params);
  d.enabled = _sdf->Get<bool>("enabled", true).first;
  d.sunName = _sdf->Get<std::string>("sun", "").first;

  CameraPassClient::Setup setup;
  setup.label = "glare";
  setup.fragmentShader = "glare_fs_330.glsl";
  // The lens comes before the sensor, and after what is on its glass
  setup.order = CameraPassClient::kInTheLens;
  CameraGlarePrivate *self = this->dataPtr.get();
  setup.pull = [self](double, float *_fx)
  {
    const std::lock_guard<std::mutex> lock(self->mutex);
    _fx[0] = static_cast<float>(self->sun.u);
    _fx[1] = static_cast<float>(self->sun.v);
    _fx[2] = static_cast<float>(self->sun.facing);
    _fx[3] = static_cast<float>(self->sunBrightness);
    _fx[4] = static_cast<float>(self->params.veil);
    _fx[5] = static_cast<float>(self->params.bloom);
    _fx[6] = static_cast<float>(self->params.flare);
    _fx[7] = static_cast<float>(self->params.threshold);
    _fx[8] = static_cast<float>(self->sunColour.X());
    _fx[9] = static_cast<float>(self->sunColour.Y());
    _fx[10] = static_cast<float>(self->sunColour.Z());
    _fx[11] = self->sun.inFrame ? 1.0f : 0.0f;
  };
  setup.wanted = [self]()
  {
    const std::lock_guard<std::mutex> lock(self->mutex);
    return self->enabled &&
        camera_effects::GlareDraws(self->params, self->sun,
                                   self->sunBrightness);
  };
  d.configured = d.client.Configure(_entity, _ecm, _eventMgr, setup);
}

//////////////////////////////////////////////////
void CameraGlare::PostUpdate(const UpdateInfo &_info,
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

  // The sun: looked for again five times a second, in case a light came,
  // went or was renamed; where it is, every step, as the camera turns
  if (_info.simTime < d.lastState)
  {
    d.lastState = std::chrono::steady_clock::duration::zero();
    d.lookedAt = std::chrono::steady_clock::duration(-1);
  }
  if (d.lookedAt.count() < 0 ||
      _info.simTime - d.lookedAt >= std::chrono::milliseconds(200) ||
      (d.sunEntity != kNullEntity && !_ecm.HasEntity(d.sunEntity)))
  {
    d.FindSun(_ecm);
    d.lookedAt = _info.simTime;
  }
  camera_effects::SunInImage sun;
  double brightness = 0.0;
  math::Vector3d colour(1.0, 1.0, 1.0);
  const auto *light = d.sunEntity != kNullEntity ?
      _ecm.Component<components::Light>(d.sunEntity) : nullptr;
  if (light && light->Data().LightOn())
  {
    const sdf::Light &l = light->Data();
    const math::Vector3d towards =
        -(worldPose(d.sunEntity, _ecm).Rot() * l.Direction());
    // A light that points up is a sun under the horizon: no glare, even
    // for a camera that looks down at where it would be
    if (towards.Z() > 0.0)
    {
      sun = camera_effects::ProjectSun(
          worldPose(d.client.Sensor(), _ecm).Rot(), towards,
          d.client.Hfov(), d.client.Aspect());
      const math::Color &c = l.Diffuse();
      const double peak = std::max({c.R(), c.G(), c.B(), 1e-6f});
      colour.Set(c.R() / peak, c.G() / peak, c.B() / peak);
      brightness = std::clamp(l.Intensity() * peak, 0.0, 4.0);
    }
  }
  camera_effects::GlareParams params;
  bool enabled{true};
  {
    const std::lock_guard<std::mutex> lock(d.mutex);
    d.sun = sun;
    d.sunBrightness = brightness;
    d.sunColour = colour;
    params = d.params;
    enabled = d.enabled;
  }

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
  number("veil", params.veil);
  number("bloom", params.bloom);
  number("flare", params.flare);
  number("threshold", params.threshold);
  number("sun_u", sun.u);
  number("sun_v", sun.v);
  number("sun_angle", brightness > 0.0 ?
      std::acos(std::clamp(sun.facing, -1.0, 1.0)) : -1.0);
  number("sun_brightness", brightness);
  flag("sun_in_frame", sun.inFrame);
  flag("enabled", enabled);
  flag("attached", d.client.Attached());
  flag("drawing", d.client.Drawing());
  p["plugin_cameras"].set_type(msgs::Any::INT32);
  p["plugin_cameras"].set_int_value(d.client.PluginCameras());
  d.statePub.Publish(msg);
  d.lastState = _info.simTime;
  d.published = true;
}

GZ_ADD_PLUGIN(gz::sim::maritime::CameraGlare,
              gz::sim::System,
              gz::sim::maritime::CameraGlare::ISystemConfigure,
              gz::sim::maritime::CameraGlare::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(gz::sim::maritime::CameraGlare,
                    "gz::sim::maritime::CameraGlare")
