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
#include "gz/sim/camera_effects/CameraPassClient.hh"

#include <dlfcn.h>

#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>

#include <gz/common/Console.hh>
#include <gz/rendering/Camera.hh>
#include <gz/rendering/RenderEngine.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Camera.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/World.hh>
#include <gz/sim/rendering/Events.hh>
#include <gz/transport/TopicUtils.hh>
#include <sdf/Camera.hh>
#include <sdf/Sensor.hh>

#include "Ogre2CameraPassBridge.hh"

using namespace gz;
using namespace sim;
using namespace maritime;

namespace
{
/// \brief The bridge, loaded once.
struct BridgeApi
{
  /// \brief dlopen handle of libcamera-pass-ogre2-bridge.so.
  void *handle{nullptr};

  /// \brief The bridge's functions.
  decltype(&camera_pass_ogre2_abi_version) abiVersion{nullptr};
  decltype(&camera_pass_ogre2_create) create{nullptr};
  decltype(&camera_pass_ogre2_attach) attach{nullptr};
  decltype(&camera_pass_ogre2_destroy) destroy{nullptr};

  /// \brief True once the library, every function and the right ABI
  /// version were found.
  bool loaded{false};
};

//////////////////////////////////////////////////
/// \brief Load the bridge once, on the render thread, after the render
/// engine. The only point where Ogre symbols enter the process from here.
/// \return The bridge; `loaded` false if it could not be loaded.
const BridgeApi &LoadBridge()
{
  static BridgeApi api;
  static std::once_flag flag;
  std::call_once(flag, [&]()
  {
    const char *lib = "libcamera-pass-ogre2-bridge.so";
    api.handle = dlopen(lib, RTLD_NOW | RTLD_LOCAL);
    if (!api.handle)
    {
      const char *error = dlerror();
      gzerr << "[CameraPass] failed to dlopen " << lib << ": "
            << (error ? error : "unknown") << "\n";
      return;
    }
    api.abiVersion = reinterpret_cast<decltype(api.abiVersion)>(
        dlsym(api.handle, "camera_pass_ogre2_abi_version"));
    api.create = reinterpret_cast<decltype(api.create)>(
        dlsym(api.handle, "camera_pass_ogre2_create"));
    api.attach = reinterpret_cast<decltype(api.attach)>(
        dlsym(api.handle, "camera_pass_ogre2_attach"));
    api.destroy = reinterpret_cast<decltype(api.destroy)>(
        dlsym(api.handle, "camera_pass_ogre2_destroy"));
    if (!api.abiVersion || !api.create || !api.attach || !api.destroy)
    {
      gzerr << "[CameraPass] " << lib << " is missing one or more "
            << "functions\n";
      return;
    }
    if (api.abiVersion() != CAMERA_PASS_OGRE2_ABI)
    {
      gzerr << "[CameraPass] " << lib << " has ABI " << api.abiVersion()
            << ", this plugin was built for " << CAMERA_PASS_OGRE2_ABI
            << "\n";
      return;
    }
    api.loaded = true;
  });
  return api;
}

//////////////////////////////////////////////////
/// \brief A file's text.
/// \param[in] _path The file.
/// \return Its text; empty if it cannot be read.
std::string ReadFile(const std::string &_path)
{
  std::ifstream in(_path);
  if (!in)
    return std::string();
  std::stringstream text;
  text << in.rdbuf();
  return text.str();
}

//////////////////////////////////////////////////
/// \brief Where the shaders are: where this package installs them, or
/// GZ_CAMERA_EFFECTS_SHADER_PATH, if set and not empty, for development.
/// \return The directory.
std::string ShaderDir()
{
  const char *env = std::getenv("GZ_CAMERA_EFFECTS_SHADER_PATH");
  if (env && *env)
    return env;
  return CAMERA_EFFECTS_SHADER_DIR;
}
}  // namespace

//////////////////////////////////////////////////
CameraPassClient::~CameraPassClient()
{
  // A scene update that starts from here, one already past its connection
  // when it is cut, does nothing.
  {
    const std::lock_guard<std::mutex> lock(this->sceneMutex);
    this->closing = true;
  }
  // No more scene updates, then wait for one in progress, which
  // Event::Disconnect does not; then the pass lets go, waiting for a call
  // in progress: from here nothing on the render thread calls back. The
  // pass stays with its camera, which goes with the sensor.
  this->sceneUpdateConn.reset();
  this->teardownConn.reset();
  const std::lock_guard<std::mutex> lock(this->sceneMutex);
  this->Release();
}

//////////////////////////////////////////////////
bool CameraPassClient::Configure(Entity _sensor,
    const EntityComponentManager &_ecm, EventManager &_eventMgr,
    const Setup &_setup)
{
  this->setup = _setup;
  if (this->setup.topic.empty())
    this->setup.topic = this->setup.label;
  const auto *camera = _ecm.Component<components::Camera>(_sensor);
  if (!camera || !camera->Data().CameraSensor())
  {
    gzerr << "[" << _setup.label << "] must be inside a <sensor "
          << "type=\"camera\">; it does nothing here\n";
    return false;
  }
  const sdf::Camera &image = *camera->Data().CameraSensor();
  const double width = std::max(1u, image.ImageWidth());
  const double height = std::max(1u, image.ImageHeight());
  this->aspect = width / height;
  this->hfov = image.HorizontalFov().Radian();
  this->sensor = _sensor;
  this->sceneUpdateConn = _eventMgr.Connect<events::SceneUpdate>(
      std::bind(&CameraPassClient::OnSceneUpdate, this));
  this->teardownConn = _eventMgr.Connect<events::RenderTeardown>(
      std::bind(&CameraPassClient::OnTeardown, this));
  this->Name(_ecm);
  return true;
}

//////////////////////////////////////////////////
bool CameraPassClient::Name(const EntityComponentManager &_ecm)
{
  if (this->named)
    return true;
  if (this->sensor == kNullEntity)
    return false;
  // Up the parents to the world
  Entity top = this->sensor;
  while (const auto *parent = _ecm.Component<components::ParentEntity>(top))
    top = parent->Data();
  if (!_ecm.Component<components::World>(top))
    return false;
  const std::string scoped = scopedName(this->sensor, _ecm);
  const std::string topic = transport::TopicUtils::AsValidTopic(
      "/" + scoped + "/" + this->setup.topic);
  if (topic.empty())
  {
    gzerr << "[" << this->setup.label << "] no valid topic for [" << scoped
          << "]\n";
    this->sensor = kNullEntity;
    return false;
  }
  this->cameraName =
      removeParentScope(scopedName(this->sensor, _ecm, "::", false), "::");
  this->base = topic;
  this->named = true;
  return true;
}

//////////////////////////////////////////////////
Entity CameraPassClient::Sensor() const
{
  return this->sensor;
}

//////////////////////////////////////////////////
const std::string &CameraPassClient::CameraName() const
{
  return this->cameraName;
}

//////////////////////////////////////////////////
const std::string &CameraPassClient::Base() const
{
  return this->base;
}

//////////////////////////////////////////////////
double CameraPassClient::Aspect() const
{
  return this->aspect;
}

//////////////////////////////////////////////////
double CameraPassClient::Hfov() const
{
  return this->hfov;
}

//////////////////////////////////////////////////
bool CameraPassClient::Attached() const
{
  return this->attached;
}

//////////////////////////////////////////////////
bool CameraPassClient::Drawing() const
{
  return this->drawing;
}

//////////////////////////////////////////////////
int CameraPassClient::PluginCameras() const
{
  return this->pluginCameras;
}

//////////////////////////////////////////////////
void CameraPassClient::OnSceneUpdate()
{
  // Held for the whole update: the destructor waits for it
  const std::lock_guard<std::mutex> sceneLock(this->sceneMutex);
  if (this->closing || !this->named || this->failed)
    return;
  rendering::ScenePtr scene = rendering::sceneFromFirstRenderEngine();
  if (!scene || !scene->IsInitialized())
    return;
  const std::string &label = this->setup.label;

  // Gazebo's camera of the sensor
  if (!this->attached)
  {
    auto camera = std::dynamic_pointer_cast<rendering::Camera>(
        scene->SensorByName(this->cameraName));
    if (camera)
    {
      if (this->AttachTo(camera.get(), this->cameraName))
        this->attached = true;
      if (this->failed)
        return;
    }
    else if (++this->tries == 300)
    {
      // The sensors system makes the camera a few frames in; keep looking.
      gzwarn << "[" << label << "] camera [" << this->cameraName
             << "] not found in the scene yet\n";
    }
  }

  // The plugin's cameras that went (a model removed or respawned) take
  // their pass with them: let go of its handle
  {
    const std::lock_guard<std::mutex> lock(this->passMutex);
    for (auto it = this->targets.begin(); it != this->targets.end();)
    {
      if (!(*it)->plugin || scene->SensorByName((*it)->camera))
      {
        ++it;
        continue;
      }
      const BridgeApi &api = LoadBridge();
      if (api.loaded && (*it)->pass)
        api.destroy((*it)->pass);
      gzmsg << "[" << label << "] [" << (*it)->camera << "] went\n";
      it = this->targets.erase(it);
      --this->pluginCameras;
    }
  }

  // The cameras gz_sensors_rosidl_buffer renders the sensor with, which it
  // names rosidl_buffer#<n>_<the camera's name>; a model spawned or
  // respawned later brings new ones. Looked for on every update: a scene
  // updates at the sensors' rates, and has few sensors to look through.
  const std::string prefix = "rosidl_buffer#";
  const std::string suffix = "_" + this->cameraName;
  for (unsigned int i = 0; i < scene->SensorCount(); ++i)
  {
    auto sensorPtr = scene->SensorByIndex(i);
    if (!sensorPtr)
      continue;
    const std::string name = sensorPtr->Name();
    if (name.size() <= prefix.size() + suffix.size() ||
        name.compare(0, prefix.size(), prefix) != 0 ||
        name.compare(name.size() - suffix.size(), suffix.size(), suffix) != 0)
    {
      continue;
    }
    // The number between them, and nothing else
    const std::string number = name.substr(prefix.size(),
        name.size() - prefix.size() - suffix.size());
    if (number.find_first_not_of("0123456789") != std::string::npos)
      continue;
    if (std::find(this->refused.begin(), this->refused.end(), name) !=
        this->refused.end())
    {
      continue;
    }
    {
      const std::lock_guard<std::mutex> lock(this->passMutex);
      const bool has = std::any_of(this->targets.begin(),
          this->targets.end(), [&name](const std::unique_ptr<Target> &_t)
          {
            return _t->camera == name;
          });
      if (has)
        continue;
    }
    auto camera = std::dynamic_pointer_cast<rendering::Camera>(sensorPtr);
    if (!camera || !this->AttachTo(camera.get(), name))
    {
      this->refused.push_back(name);
      if (this->failed)
        return;
      continue;
    }
    ++this->pluginCameras;
  }
}

//////////////////////////////////////////////////
bool CameraPassClient::AttachTo(void *_camera, const std::string &_name)
{
  const std::string &label = this->setup.label;
  rendering::ScenePtr scene = rendering::sceneFromFirstRenderEngine();
  if (scene->Engine()->Name() != "ogre2" ||
      scene->Engine()->GraphicsAPI() != rendering::GraphicsAPI::OPENGL)
  {
    gzerr << "[" << label << "] needs the ogre2 render engine on OpenGL "
          << "(its shaders are GLSL); nothing is drawn\n";
    this->failed = true;
    return false;
  }
  const BridgeApi &api = LoadBridge();
  if (!api.loaded)
  {
    this->failed = true;
    return false;
  }
  if (this->vsText.empty() || this->fsText.empty())
  {
    const std::string dir =
        this->setup.shaderDir.empty() ? ShaderDir() : this->setup.shaderDir;
    const std::string vsPath = dir + "/" + this->setup.vertexShader;
    const std::string fsPath = dir + "/" + this->setup.fragmentShader;
    this->vsText = ReadFile(vsPath);
    this->fsText = ReadFile(fsPath);
    if (this->vsText.empty() || this->fsText.empty())
    {
      gzerr << "[" << label << "] shader missing or empty: ["
            << (this->vsText.empty() ? vsPath : fsPath) << "]\n";
      this->failed = true;
      return false;
    }
  }
  auto target = std::make_unique<Target>();
  target->client = this;
  target->camera = _name;
  target->plugin = _name != this->cameraName;
  camera_pass_t made = api.create(this->vsText.c_str(), this->fsText.c_str(),
      label.c_str(), this->setup.mapWidth, this->setup.mapHeight,
      &CameraPassClient::PullThunk, &CameraPassClient::WantedThunk,
      target.get());
  if (!made || !api.attach(made, static_cast<rendering::Camera *>(_camera),
                           this->setup.order))
  {
    api.destroy(made);
    gzerr << "[" << label << "] could not add the render pass to ["
          << _name << "]\n";
    // Gazebo's camera is not tried again; the plugin's go to refused
    if (_name == this->cameraName)
      this->failed = true;
    return false;
  }
  target->pass = made;
  {
    const std::lock_guard<std::mutex> lock(this->passMutex);
    this->targets.push_back(std::move(target));
  }
  std::string map;
  if (this->setup.mapWidth > 0)
  {
    map = ", map " + std::to_string(this->setup.mapWidth) + "x" +
        std::to_string(this->setup.mapHeight);
  }
  gzmsg << "[" << label << "] render pass on [" << _name << "]" << map
        << "\n";
  return true;
}

//////////////////////////////////////////////////
void CameraPassClient::OnTeardown()
{
  this->Release();
  this->failed = true;
  this->attached = false;
  this->drawing = false;
}

//////////////////////////////////////////////////
void CameraPassClient::Release()
{
  const std::lock_guard<std::mutex> lock(this->passMutex);
  if (!this->targets.empty())
  {
    const BridgeApi &api = LoadBridge();
    for (auto &target : this->targets)
    {
      // The bridge cuts its callbacks; the camera, if it still lives, keeps
      // the pass object, which then draws nothing
      if (api.loaded && target->pass)
        api.destroy(target->pass);
    }
  }
  this->targets.clear();
  this->pluginCameras = 0;
}

//////////////////////////////////////////////////
const float *CameraPassClient::PullThunk(void *_context, double _stamp,
    float *_fx)
{
  auto *target = static_cast<Target *>(_context);
  CameraPassClient *self = target->client;
  if (self->setup.pull)
    self->setup.pull(_stamp, _fx);
  if (!self->setup.map)
    return nullptr;
  // Drawn once per frame stamp, whatever the cameras; each camera's pass is
  // given the map it has not had yet
  if (_stamp != self->mapStamp)
  {
    self->mapStamp = _stamp;
    const float *drawn = self->setup.map(_stamp);
    if (drawn)
    {
      self->lastMap = drawn;
      ++self->mapGeneration;
    }
  }
  if (!self->lastMap || target->mapSeen == self->mapGeneration)
    return nullptr;
  target->mapSeen = self->mapGeneration;
  return self->lastMap;
}

//////////////////////////////////////////////////
int CameraPassClient::WantedThunk(void *_context)
{
  CameraPassClient *self = static_cast<Target *>(_context)->client;
  const bool wanted = self->setup.wanted && self->setup.wanted();
  self->drawing = wanted;
  return wanted ? 1 : 0;
}
