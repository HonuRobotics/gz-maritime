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
#include "LensDrops.hh"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include <gz/msgs/image.pb.h>
#include <gz/msgs/param.pb.h>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Camera.hh>
#include <gz/sim/components/Gravity.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/transport/Node.hh>
#include <sdf/Camera.hh>
#include <sdf/Sensor.hh>

#include "gz/sim/camera_effects/CameraPassClient.hh"
#include "gz/sim/lens_drops/DropMap.hh"
#include "gz/sim/atmosphere/Atmosphere.hh"
#include "gz/sim/components/AtmosphereOptics.hh"
#include "gz/sim/components/Wavefield.hh"
#include "gz/sim/lens_drops/Drops.hh"
#include "gz/sim/lens_drops/Film.hh"
#include "gz/sim/lens_drops/Sea.hh"
#include "gz/sim/waves/Eval.hh"
#include "gz/sim/wind/WindSampler.hh"

namespace
{
/// \brief Standard gravity, m/s^2: the drops' gravity is in g.
constexpr double kStandardGravity = 9.80665;

//////////////////////////////////////////////////
/// \brief Where the shaders are: where this package installs them, or
/// GZ_LENS_DROPS_SHADER_PATH, if set and not empty, for development.
/// \return The directory.
std::string ShaderDir()
{
  const char *env = std::getenv("GZ_LENS_DROPS_SHADER_PATH");
  if (env && *env)
    return env;
  return LENS_DROPS_SHADER_DIR;
}

//////////////////////////////////////////////////
/// \brief A message value as a number.
/// \param[in] _value The value.
/// \param[out] _out The number.
/// \return False for a type that is not a number or a value not finite.
bool Number(const gz::msgs::Any &_value, double &_out)
{
  double d{0.0};
  switch (_value.type())
  {
    case gz::msgs::Any::DOUBLE: d = _value.double_value(); break;
    case gz::msgs::Any::INT32: d = _value.int_value(); break;
    case gz::msgs::Any::BOOLEAN: d = _value.bool_value() ? 1.0 : 0.0; break;
    default: return false;
  }
  if (!std::isfinite(d))
    return false;
  _out = d;
  return true;
}

//////////////////////////////////////////////////
/// \brief Add a number to a Param message.
/// \param[in,out] _msg The message.
/// \param[in] _key The key.
/// \param[in] _value The value.
void SetDouble(gz::msgs::Param &_msg, const std::string &_key, double _value)
{
  gz::msgs::Any &any = (*_msg.mutable_params())[_key];
  any.set_type(gz::msgs::Any::DOUBLE);
  any.set_double_value(_value);
}

//////////////////////////////////////////////////
/// \brief Add an integer to a Param message.
/// \param[in,out] _msg The message.
/// \param[in] _key The key.
/// \param[in] _value The value.
void SetInt(gz::msgs::Param &_msg, const std::string &_key, int _value)
{
  gz::msgs::Any &any = (*_msg.mutable_params())[_key];
  any.set_type(gz::msgs::Any::INT32);
  any.set_int_value(_value);
}

//////////////////////////////////////////////////
/// \brief Add a flag to a Param message.
/// \param[in,out] _msg The message.
/// \param[in] _key The key.
/// \param[in] _value The value.
void SetBool(gz::msgs::Param &_msg, const std::string &_key, bool _value)
{
  gz::msgs::Any &any = (*_msg.mutable_params())[_key];
  any.set_type(gz::msgs::Any::BOOLEAN);
  any.set_bool_value(_value);
}
}  // namespace

namespace gz::sim::maritime
{
/// \brief Private data of LensDrops.
class LensDropsPrivate
{
  /// \brief A message on the set topic. Transport thread.
  /// \param[in] _msg The message.
  public: void OnSet(const msgs::Param &_msg);

  /// \brief Draw the map for a frame, if the drops changed since the last
  /// one, and publish its mask. The pass asks right before the camera
  /// draws. Render thread.
  /// \param[in] _stamp The frame's simulation time, s.
  /// \return The map if it was drawn again, else null.
  public: const float *DrawMap(double _stamp);

  /// \brief The growth on the port as the world file had it, for a reset.
  public: double initialFouling{0.0};

  /// \brief The version of the map's salt last handed to the pass. Render
  /// thread.
  public: std::uint64_t saltGiven{0};

  /// \brief What the world does to the lens this step, from the sensor's
  /// pose, its link's motion, the world's gravity and its wind. Sim thread.
  /// \param[in] _info The step.
  /// \param[in] _ecm The entity component manager.
  /// \return The environment.
  public: lens_drops::Environment Environment(const UpdateInfo &_info,
                                             const EntityComponentManager &_ecm);

  /// \brief Guards drops, enabled, seed, covered and draws.
  public: std::mutex mutex;

  /// \brief The drops on the lens.
  public: lens_drops::Drops drops;

  /// \brief Whether to draw the drops: <enabled>, then the set topic.
  public: bool enabled{true};

  /// \brief The seed, before the camera's name is mixed in.
  public: std::uint32_t seed{1};

  /// \brief Share of the last map with water on it.
  public: double covered{0.0};

  /// \brief Maps drawn so far.
  public: std::uint64_t draws{0};

  /// \brief The drop map's width, texels. Set in Configure.
  public: int mapWidth{1};

  /// \brief The drop map's height, texels. Set in Configure.
  public: int mapHeight{1};

  /// \brief True to publish the mask. Set in Configure.
  public: bool publishMask{false};

  /// \brief The drop map. Render thread only; made for the first frame.
  public: std::unique_ptr<lens_drops::DropMap> map;

  /// \brief Generation of the drops last drawn. Render thread only.
  public: std::uint64_t drawn{0};

  /// \brief True once a map was drawn. Render thread only.
  public: bool drewOnce{false};

  /// \brief The mask, reused. Render thread only.
  public: std::vector<std::uint8_t> mask;

  /// \brief Publisher of the mask.
  public: transport::Node::Publisher maskPub;

  /// \brief The link the sensor is on. Set in Configure.
  public: Entity link{kNullEntity};

  /// \brief True to take the world's wind. Set in Configure.
  public: bool useWind{true};

  /// \brief The films on the port: condensation and growth. Guarded by
  /// mutex.
  public: lens_drops::LensFilm film;

  /// \brief Watches the lens's height over the water, for spray and a wave
  /// over the lens. Simulation thread only.
  public: lens_drops::SeaWatch sea;

  /// \brief World z of the still water, m.
  public: double waterLevel{0.0};

  /// \brief True while the rain is the world's (gz_atmosphere): the
  /// sensor gave no <rain_rate> and none was set on the topic. Guarded by
  /// mutex.
  public: bool followRain{false};

  /// \brief The world's wind. Sim thread only.
  public: wind::WindSampler sampler;

  /// \brief Bring the topics up and start the drops, once the camera is
  /// named: a model spawned at run time is not yet under the world in
  /// Configure, and its names would then lack the world's.
  /// \param[in] _ecm The entity component manager.
  /// \return True once started.
  public: bool Start(const EntityComponentManager &_ecm);

  /// \brief The parameters and seed from the SDF, until Start starts the
  /// drops with them.
  public: lens_drops::Params params;

  /// \brief Drops refused on the set topic so far. Under the mutex.
  public: std::uint64_t refused{0};

  /// \brief The refusal count at which to warn next. Under the mutex.
  public: std::uint64_t nextRefusalWarning{1};

  /// \brief True once Configure found a camera. Sim thread only.
  public: bool configured{false};

  /// \brief True once Start brought the topics up and started the drops.
  /// Sim thread only.
  public: bool started{false};

  /// \brief The base of the topics. Set by Start, before it subscribes.
  public: std::string base;

  /// \brief When the state was last published. Sim thread only.
  public: std::chrono::steady_clock::duration lastState{0};

  /// \brief True once the state was published. Sim thread only.
  public: bool published{false};

  /// \brief Publisher of the state.
  public: transport::Node::Publisher statePub;

  /// \brief Transport node. After everything its callback uses, so it is
  /// destroyed before it.
  public: transport::Node node;

  /// \brief The camera, its topics and the render pass. Last, so it is
  /// destroyed first: from then on nothing on the render thread calls
  /// back, while what its callbacks use is still here.
  public: CameraPassClient client;
};

//////////////////////////////////////////////////
LensDrops::LensDrops()
  : dataPtr(std::make_unique<LensDropsPrivate>())
{
}

//////////////////////////////////////////////////
LensDrops::~LensDrops() = default;

//////////////////////////////////////////////////
void LensDrops::Configure(const Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    EntityComponentManager &_ecm, EventManager &_eventMgr)
{
  const auto *camera = _ecm.Component<components::Camera>(_entity);
  if (!camera || !camera->Data().CameraSensor())
  {
    gzerr << "[LensDrops] must be inside a <sensor type=\"camera\">; it does "
          << "nothing here\n";
    return;
  }

  if (auto *parent = _ecm.Component<components::ParentEntity>(_entity))
  {
    this->dataPtr->link = parent->Data();
    // The link's velocity, worked out by gz-sim
    Link(this->dataPtr->link).EnableVelocityChecks(_ecm, true);
  }
  this->dataPtr->useWind = _sdf->Get<bool>("wind", true).first;

  // The films on the port: condensation inside, growth outside
  lens_drops::FilmParams film;
  film.fog = _sdf->Get<double>("fog", film.fog).first;
  film.fogTime = _sdf->Get<double>("fog_time", film.fogTime).first;
  film.foulingRate =
      _sdf->Get<double>("fouling_rate", film.foulingRate).first;
  this->dataPtr->film = lens_drops::LensFilm(film);
  this->dataPtr->initialFouling = _sdf->Get<double>("fouling", 0.0).first;
  this->dataPtr->film.SetFouling(this->dataPtr->initialFouling);

  // The sea: spray near the water and a wave over the lens. Not watched
  // without a <spray_height>.
  lens_drops::SeaParams sea;
  sea.sprayHeight = _sdf->Get<double>("spray_height", sea.sprayHeight).first;
  sea.spraySpeed = _sdf->Get<double>("spray_speed", sea.spraySpeed).first;
  sea.salinity = _sdf->Get<double>("salinity", sea.salinity).first;
  this->dataPtr->sea = lens_drops::SeaWatch(sea);
  this->dataPtr->waterLevel = _sdf->Get<double>("water_level", 0.0).first;
  if (!std::isfinite(this->dataPtr->waterLevel))
    this->dataPtr->waterLevel = 0.0;
  // With no rain rate of its own, the lens is rained on as the world is
  this->dataPtr->followRain = !_sdf->HasElement("rain_rate");

  lens_drops::Params params;
  params.rainRate = _sdf->Get<double>("rain_rate", params.rainRate).first;
  params.exposure = _sdf->Get<double>("exposure", params.exposure).first;
  params.focus = _sdf->Get<double>("focus", params.focus).first;
  params.dryTime = _sdf->Get<double>("dry_time", params.dryTime).first;
  params.contactAngle =
      _sdf->Get<double>("contact_angle", params.contactAngle).first;
  if (params.contactAngle > lens_drops::kMaxContactAngle)
  {
    gzwarn << "[LensDrops] <contact_angle> " << params.contactAngle
           << " is past pi/2, which a drop map cannot hold; using pi/2\n";
  }
  params.slideRadius =
      _sdf->Get<double>("slide_radius", params.slideRadius).first;

  // The image's shape, and the map's, from the sensor: known before
  // anything renders, so a headless run and a rendered one agree
  const sdf::Camera &image = *camera->Data().CameraSensor();
  const double width = std::max(1u, image.ImageWidth());
  const double height = std::max(1u, image.ImageHeight());
  params.aspect = width / height;
  double mapScale = _sdf->Get<double>("map_scale", 0.5).first;
  mapScale = std::isfinite(mapScale) ? std::clamp(mapScale, 0.125, 1.0) : 0.5;
  const auto side = [mapScale](double _pixels)
  {
    return std::clamp(static_cast<int>(std::lround(_pixels * mapScale)), 1,
                      lens_drops::kMaxMapSize);
  };
  this->dataPtr->mapWidth = side(width);
  this->dataPtr->mapHeight = side(height);
  // Drops under a texel across cannot be seen: not kept
  params.minRadius = 0.5 / this->dataPtr->mapHeight;

  this->dataPtr->enabled = _sdf->Get<bool>("enabled", true).first;
  this->dataPtr->publishMask = _sdf->Get<bool>("mask", false).first;
  std::uint32_t seed = _sdf->Get<unsigned int>("seed", 1u).first;
  if (seed == 0u)
  {
    seed = std::random_device{}();
    gzmsg << "[LensDrops] <seed> 0: drew " << seed << "\n";
  }

  this->dataPtr->seed = seed;
  this->dataPtr->params = params;

  CameraPassClient::Setup setup;
  setup.label = "LensDrops";
  setup.topic = "lens_drops";
  setup.shaderDir = ShaderDir();
  setup.vertexShader = "lens_drops_vs_330.glsl";
  setup.fragmentShader = "lens_drops_fs_330.glsl";
  // The drops are on the glass: the image goes through them, then through
  // the lens, its distortion and the sensor's noise, which belongs on top
  setup.order = CameraPassClient::kOnTheGlass;
  setup.mapWidth = this->dataPtr->mapWidth;
  setup.mapHeight = this->dataPtr->mapHeight;
  LensDropsPrivate *self = this->dataPtr.get();
  setup.pull = [self](double, float *_fx)
  {
    const std::lock_guard<std::mutex> lock(self->mutex);
    _fx[0] = static_cast<float>(self->drops.Parameters().focus);
    // The films, fx[1]: fog, growth, and where their patches are, from the
    // seed and the camera's name, so two cameras differ and a run repeats
    _fx[4] = static_cast<float>(self->film.Fog());
    _fx[5] = static_cast<float>(self->film.Fouling());
    _fx[6] = static_cast<float>(
        (self->seed ^ lens_drops::Hash(self->client.CameraName())) % 4096u) /
        4096.0f;
  };
  setup.map = [self](double _stamp)
  {
    return self->DrawMap(_stamp);
  };
  // The salt, drawn with the map, goes up only when its stains changed
  setup.byteMap = [self](double) -> const std::uint8_t *
  {
    if (!self->map || self->map->SaltVersion() == self->saltGiven)
      return nullptr;
    self->saltGiven = self->map->SaltVersion();
    return self->map->Salt().data();
  };
  // The lens wet, salty, fogged or fouled, and the drops enabled: asked
  // before the frame's passes are chained, so the first wet frame has its
  // drops
  setup.wanted = [self]()
  {
    const std::lock_guard<std::mutex> lock(self->mutex);
    return self->enabled && (!self->drops.Clean() || !self->film.Clear());
  };
  this->dataPtr->configured =
      this->dataPtr->client.Configure(_entity, _ecm, _eventMgr, setup);

  // A camera in the world file is under the world now; a spawned one is
  // named on the first step that finds it there
  this->dataPtr->Start(_ecm);
}

//////////////////////////////////////////////////
bool LensDropsPrivate::Start(const EntityComponentManager &_ecm)
{
  if (this->started)
    return true;
  if (!this->configured || !this->client.Name(_ecm))
    return false;
  this->base = this->client.Base();
  {
    const std::lock_guard<std::mutex> lock(this->mutex);
    this->drops = lens_drops::Drops(
        this->seed ^ lens_drops::Hash(this->client.CameraName()),
        this->params);
  }
  this->node.Subscribe(this->base + "/set", &LensDropsPrivate::OnSet, this);
  this->statePub = this->node.Advertise<msgs::Param>(this->base + "/state");
  if (this->publishMask)
    this->maskPub = this->node.Advertise<msgs::Image>(this->base + "/mask");

  this->started = true;
  gzmsg << "[LensDrops] on [" << this->client.CameraName() << "], seed "
        << this->seed << ", set on [" << this->base << "/set]\n";
  return true;
}

//////////////////////////////////////////////////
void LensDrops::PostUpdate(const UpdateInfo &_info,
    const EntityComponentManager &_ecm)
{
  if (!this->dataPtr->configured || _info.paused)
    return;
  if (!this->dataPtr->Start(_ecm))
    return;

  if (_info.simTime < this->dataPtr->lastState)
    this->dataPtr->lastState = std::chrono::steady_clock::duration::zero();

  // With no rain and a dry lens nothing happens: the world is asked only
  // for the state, five times a second
  const bool due = !this->dataPtr->published ||
      _info.simTime - this->dataPtr->lastState >= std::chrono::milliseconds(200);
  bool idle{false};
  {
    const std::lock_guard<std::mutex> lock(this->dataPtr->mutex);
    idle = this->dataPtr->drops.Parameters().rainRate <= 0.0 &&
        this->dataPtr->drops.List().empty() &&
        this->dataPtr->drops.Trails().empty() &&
        this->dataPtr->drops.Sheet() <= 0.0;
  }
  const double dt = std::chrono::duration<double>(_info.dt).count();
  // The sea, every step while it is watched: how high the lens is over
  // the water there, waves and all
  lens_drops::SeaEvent sea;
  if (this->dataPtr->sea.Watching())
  {
    const math::Vector3d at =
        worldPose(this->dataPtr->client.Sensor(), _ecm).Pos();
    double surface = this->dataPtr->waterLevel;
    if (const auto *field =
            _ecm.Component<components::Wavefield>(worldEntity(_ecm)))
    {
      surface += waves::SurfaceHeight(field->Data(), at.X(), at.Y(),
          std::chrono::duration<double>(_info.simTime).count());
    }
    sea = this->dataPtr->sea.Step(dt, at.Z() - surface);
  }
  // The world's rain, for a lens with none of its own: asked with the
  // state, five times a second
  std::optional<double> worldRain;
  if (due)
  {
    if (const auto *air =
            _ecm.Component<components::AtmosphereOptics>(worldEntity(_ecm)))
    {
      worldRain = air->Data().rainRate;
    }
  }
  std::optional<lens_drops::Environment> env;
  if (!idle || due)
    env = this->dataPtr->Environment(_info, _ecm);
  {
    const std::lock_guard<std::mutex> lock(this->dataPtr->mutex);
    if (worldRain && this->dataPtr->followRain &&
        this->dataPtr->drops.Parameters().rainRate != *worldRain)
    {
      lens_drops::Params params = this->dataPtr->drops.Parameters();
      params.rainRate = *worldRain;
      this->dataPtr->drops.SetParams(params);
    }
    if (env)
      this->dataPtr->drops.SetEnvironment(*env);
    const double salinity = this->dataPtr->sea.Parameters().salinity;
    if (sea.flood)
      this->dataPtr->drops.Flood(salinity);
    else if (sea.splash > 0.0)
      this->dataPtr->drops.Splash(sea.splash, salinity);
    this->dataPtr->drops.Step(dt);
    this->dataPtr->film.Step(dt);
  }

  if (!due)
    return;

  msgs::Param msg;
  *msg.mutable_header()->mutable_stamp() = convert<msgs::Time>(_info.simTime);
  {
    const std::lock_guard<std::mutex> lock(this->dataPtr->mutex);
    const lens_drops::Params &params = this->dataPtr->drops.Parameters();
    const lens_drops::Environment &used = this->dataPtr->drops.Env();
    SetDouble(msg, "rain_rate", params.rainRate);
    SetDouble(msg, "exposure", params.exposure);
    SetDouble(msg, "focus", params.focus);
    SetDouble(msg, "dry_time", params.dryTime);
    SetDouble(msg, "contact_angle", params.contactAngle);
    SetDouble(msg, "slide_radius", params.slideRadius);
    SetDouble(msg, "covered", this->dataPtr->covered);
    SetDouble(msg, "flux", used.flux);
    SetDouble(msg, "gravity_x", used.gravityX);
    SetDouble(msg, "gravity_y", used.gravityY);
    SetInt(msg, "sliding", static_cast<int>(this->dataPtr->drops.Sliding()));
    SetInt(msg, "count",
           static_cast<int>(this->dataPtr->drops.List().size()));
    SetDouble(msg, "fog", this->dataPtr->film.Fog());
    SetDouble(msg, "fouling", this->dataPtr->film.Fouling());
    SetInt(msg, "stains",
           static_cast<int>(this->dataPtr->drops.Stains().size()));
    SetDouble(msg, "sheet", this->dataPtr->drops.Sheet());
    SetBool(msg, "under", this->dataPtr->sea.Under());
    SetBool(msg, "rain_from_world", this->dataPtr->followRain);
    SetInt(msg, "draws", static_cast<int>(this->dataPtr->draws));
    SetBool(msg, "enabled", this->dataPtr->enabled);
  }
  SetBool(msg, "attached", this->dataPtr->client.Attached());
  SetBool(msg, "drawing", this->dataPtr->client.Drawing());
  SetInt(msg, "plugin_cameras", this->dataPtr->client.PluginCameras());
  this->dataPtr->statePub.Publish(msg);

  this->dataPtr->lastState = _info.simTime;
  this->dataPtr->published = true;
}

//////////////////////////////////////////////////
void LensDrops::Reset(const UpdateInfo &, EntityComponentManager &)
{
  if (!this->dataPtr->started)
    return;
  {
    const std::lock_guard<std::mutex> lock(this->dataPtr->mutex);
    this->dataPtr->drops.Reset(this->dataPtr->seed ^
        lens_drops::Hash(this->dataPtr->client.CameraName()));
  }
  this->dataPtr->sea.Forget();
  {
    const std::lock_guard<std::mutex> lock(this->dataPtr->mutex);
    this->dataPtr->film.Reset();
    this->dataPtr->film.SetFouling(this->dataPtr->initialFouling);
  }
  this->dataPtr->lastState = std::chrono::steady_clock::duration::zero();
  this->dataPtr->published = false;
}

//////////////////////////////////////////////////
lens_drops::Environment LensDropsPrivate::Environment(
    const UpdateInfo &_info, const EntityComponentManager &_ecm)
{
  lens_drops::Environment env;
  if (this->link == kNullEntity)
    return env;

  // The sensor's world pose. A Gazebo camera looks along +X; the image's
  // right is -Y and its down is -Z.
  const math::Pose3d pose = worldPose(this->client.Sensor(), _ecm);
  const math::Quaterniond &q = pose.Rot();
  const math::Vector3d right = q.RotateVector(-math::Vector3d::UnitY);
  const math::Vector3d down = q.RotateVector(-math::Vector3d::UnitZ);
  const math::Vector3d forward = q.RotateVector(math::Vector3d::UnitX);

  // Its link's velocity, from gz-sim: no differencing, so no first step and
  // no teleport to special-case
  const math::Vector3d velocity =
      Link(this->link).WorldLinearVelocity(_ecm).value_or(math::Vector3d::Zero);

  math::Vector3d wind = math::Vector3d::Zero;
  if (this->useWind && this->sampler.Sync(_ecm))
    wind = this->sampler.At(pose.Pos(), _info.simTime);

  // The world's gravity, in g: none pins the drops
  math::Vector3d gravity(0.0, 0.0, -kStandardGravity);
  if (const auto *g = _ecm.Component<components::Gravity>(worldEntity(_ecm)))
    gravity = g->Data();
  gravity /= kStandardGravity;
  env.gravityX = gravity.Dot(right);
  env.gravityY = gravity.Dot(down);
  const math::Vector3d air = wind - velocity;
  env.airX = air.Dot(right);
  env.airY = air.Dot(down);
  // Rain falls at its terminal speed and drifts with the wind; what hits
  // the lens is what moves into it.
  const math::Vector3d rain =
      wind + math::Vector3d(0.0, 0.0, -lens_drops::kRainTerminalSpeed);
  const math::Vector3d relative = rain - velocity;
  env.flux = std::max(0.0, -relative.Dot(forward)) /
      lens_drops::kRainTerminalSpeed;
  return env;
}

//////////////////////////////////////////////////
void LensDropsPrivate::OnSet(const msgs::Param &_msg)
{
  const std::lock_guard<std::mutex> lock(this->mutex);
  lens_drops::Params params = this->drops.Parameters();
  bool changed = false;
  bool clear = false;
  bool flood = false;
  double splash = 0.0;
  lens_drops::FilmParams film = this->film.Parameters();
  bool filmChanged = false;
  std::map<std::string, double> add;
  for (const auto &[key, value] : _msg.params())
  {
    double number{0.0};
    const bool known = key == "enabled" || key == "rain_rate" ||
        key == "exposure" || key == "focus" || key == "dry_time" ||
        key == "clear" || key == "contact_angle" || key == "slide_radius" ||
        key == "add_x" || key == "add_y" || key == "add_radius" ||
        key == "splash" || key == "flood" || key == "fog" ||
        key == "fog_time" || key == "fouling" || key == "fouling_rate";
    if (!known)
    {
      gzwarn << "[LensDrops] unknown key [" << key << "] on " << this->base
             << "/set\n";
      continue;
    }
    if (!Number(value, number))
    {
      gzwarn << "[LensDrops] [" << key << "] is not a finite number\n";
      continue;
    }
    if (key == "enabled")
      this->enabled = number != 0.0;
    else if (key == "clear")
      clear = number != 0.0;
    else if (key == "flood")
      flood = number != 0.0;
    else if (key == "splash")
      splash = number;
    else if (key == "fouling")
      this->film.SetFouling(number);
    else if (key == "fog" || key == "fog_time" || key == "fouling_rate")
    {
      filmChanged = true;
      (key == "fog" ? film.fog :
       key == "fog_time" ? film.fogTime : film.foulingRate) = number;
    }
    else if (key == "add_x" || key == "add_y" || key == "add_radius")
      add[key] = number;
    else
    {
      changed = true;
      if (key == "rain_rate")
      {
        params.rainRate = number;
        // A rain of its own now: the world's is no longer followed
        this->followRain = false;
      }
      else if (key == "exposure")
        params.exposure = number;
      else if (key == "focus")
        params.focus = number;
      else if (key == "dry_time")
        params.dryTime = number;
      else if (key == "slide_radius")
        params.slideRadius = number;
      else
      {
        params.contactAngle = number;
        if (number > lens_drops::kMaxContactAngle)
        {
          gzwarn << "[LensDrops] contact_angle " << number << " is past "
                 << "pi/2, which a drop map cannot hold; using pi/2\n";
        }
      }
    }
  }
  if (changed)
    this->drops.SetParams(params);
  if (filmChanged)
    this->film.SetParams(film);
  if (clear)
    this->drops.Clear();
  // Sea water by hand, as salty as the sea's
  if (flood)
    this->drops.Flood(this->sea.Parameters().salinity);
  if (splash > 0.0)
    this->drops.Splash(splash, this->sea.Parameters().salinity);
  if (!add.empty())
  {
    const bool partial = add.size() != 3;
    if (partial ||
        !this->drops.Add(add["add_x"], add["add_y"], add["add_radius"]))
    {
      // The 1st, 10th, 100th... refusal warns, with the count so far: a
      // stream of bad drops does not flood the log
      ++this->refused;
      if (this->refused >= this->nextRefusalWarning)
      {
        this->nextRefusalWarning *= 10;
        if (partial)
        {
          gzwarn << "[LensDrops] no drop added: add_x, add_y and add_radius "
                 << "go together; " << this->refused << " refused so far\n";
        }
        else
        {
          gzwarn << "[LensDrops] no drop added: add_x and add_y go in "
                 << "[0, 1], add_radius in (0, "
                 << lens_drops::kMaxMergedRadius << "] image heights, and "
                 << "the lens holds " << lens_drops::kMaxDrops
                 << " drops at most; " << this->refused
                 << " refused so far\n";
        }
      }
    }
  }
}

//////////////////////////////////////////////////
const float *LensDropsPrivate::DrawMap(double _stamp)
{
  if (!this->map)
  {
    this->map = std::make_unique<lens_drops::DropMap>(this->mapWidth,
                                                      this->mapHeight);
  }
  // The drops are copied under the lock; the map is drawn outside it
  std::optional<lens_drops::Drops> copy;
  bool shown{false};
  {
    const std::lock_guard<std::mutex> lock(this->mutex);
    shown = this->enabled && (!this->drops.Clean() || !this->film.Clear());
    if (!this->drewOnce || this->drops.Generation() != this->drawn)
    {
      copy.emplace(this->drops);
      this->drawn = this->drops.Generation();
    }
  }
  const float *drawnMap{nullptr};
  if (copy)
  {
    this->drewOnce = true;
    this->map->Render(*copy);
    drawnMap = this->map->Data().data();
    const double texels =
        static_cast<double>(this->map->Width()) * this->map->Height();
    const std::lock_guard<std::mutex> lock(this->mutex);
    this->covered = static_cast<double>(this->map->Covered()) / texels;
    ++this->draws;
  }

  // The mask of this frame, stamped as it, while someone listens and the
  // drops are drawn
  if (this->publishMask && shown && this->maskPub.HasConnections())
  {
    this->map->Mask(this->mask);
    msgs::Image image;
    *image.mutable_header()->mutable_stamp() =
        convert<msgs::Time>(std::chrono::duration_cast<
            std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(_stamp)));
    image.set_width(static_cast<unsigned int>(this->map->Width()));
    image.set_height(static_cast<unsigned int>(this->map->Height()));
    image.set_step(static_cast<unsigned int>(this->map->Width()));
    image.set_pixel_format_type(msgs::PixelFormatType::L_INT8);
    image.set_data(this->mask.data(), this->mask.size());
    this->maskPub.Publish(image);
  }
  return drawnMap;
}
}  // namespace gz::sim::maritime

GZ_ADD_PLUGIN(gz::sim::maritime::LensDrops,
              gz::sim::System,
              gz::sim::maritime::LensDrops::ISystemConfigure,
              gz::sim::maritime::LensDrops::ISystemPostUpdate,
              gz::sim::maritime::LensDrops::ISystemReset)

GZ_ADD_PLUGIN_ALIAS(gz::sim::maritime::LensDrops,
                    "gz::sim::maritime::LensDrops")
