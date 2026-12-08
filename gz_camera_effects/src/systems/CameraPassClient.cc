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
  // A scene update in progress, which may be attaching the pass, finishes
  // first: gz-common's events do not wait for a callback when it is
  // disconnected. One that comes after it does nothing.
  {
    const std::lock_guard<std::mutex> lock(this->updateMutex);
    this->closing = true;
  }
  // No more scene updates, then the pass lets go, waiting for a call in
  // progress: from here nothing on the render thread calls back. The pass
  // stays with its camera, which goes with the sensor.
  this->sceneUpdateConn.reset();
  this->teardownConn.reset();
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
void CameraPassClient::OnSceneUpdate()
{
  const std::lock_guard<std::mutex> update(this->updateMutex);
  if (this->closing || !this->named || this->failed)
    return;
  {
    const std::lock_guard<std::mutex> lock(this->passMutex);
    if (this->pass)
      return;
  }
  const std::string &label = this->setup.label;
  rendering::ScenePtr scene = rendering::sceneFromFirstRenderEngine();
  if (!scene || !scene->IsInitialized())
    return;
  auto camera = std::dynamic_pointer_cast<rendering::Camera>(
      scene->SensorByName(this->cameraName));
  if (!camera)
  {
    // The sensors system makes the camera a few frames in; keep looking.
    if (++this->tries == 300)
    {
      gzwarn << "[" << label << "] camera [" << this->cameraName
             << "] not found in the scene yet\n";
    }
    return;
  }
  if (scene->Engine()->Name() != "ogre2" ||
      scene->Engine()->GraphicsAPI() != rendering::GraphicsAPI::OPENGL)
  {
    gzerr << "[" << label << "] needs the ogre2 render engine on OpenGL "
          << "(its shaders are GLSL); nothing is drawn\n";
    this->failed = true;
    return;
  }
  const BridgeApi &api = LoadBridge();
  if (!api.loaded)
  {
    this->failed = true;
    return;
  }
  const std::string dir =
      this->setup.shaderDir.empty() ? ShaderDir() : this->setup.shaderDir;
  const std::string vsPath = dir + "/" + this->setup.vertexShader;
  const std::string fsPath = dir + "/" + this->setup.fragmentShader;
  const std::string vs = ReadFile(vsPath);
  const std::string fs = ReadFile(fsPath);
  if (vs.empty() || fs.empty())
  {
    gzerr << "[" << label << "] shader missing or empty: ["
          << (vs.empty() ? vsPath : fsPath) << "]\n";
    this->failed = true;
    return;
  }
  camera_pass_t made = api.create(vs.c_str(), fs.c_str(), label.c_str(),
      this->setup.mapWidth, this->setup.mapHeight,
      &CameraPassClient::PullThunk, &CameraPassClient::WantedThunk, this);
  if (!made || !api.attach(made, camera.get(), this->setup.order))
  {
    api.destroy(made);
    gzerr << "[" << label << "] could not add the render pass to ["
          << this->cameraName << "]\n";
    this->failed = true;
    return;
  }
  {
    const std::lock_guard<std::mutex> lock(this->passMutex);
    this->pass = made;
  }
  this->attached = true;
  std::string map;
  if (this->setup.mapWidth > 0)
  {
    map = ", map " + std::to_string(this->setup.mapWidth) + "x" +
        std::to_string(this->setup.mapHeight);
  }
  gzmsg << "[" << label << "] render pass on [" << this->cameraName << "]"
        << map << "\n";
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
  if (this->pass)
  {
    const BridgeApi &api = LoadBridge();
    if (api.loaded)
      api.destroy(this->pass);
  }
  this->pass = nullptr;
}

//////////////////////////////////////////////////
const float *CameraPassClient::PullThunk(void *_context, double _stamp,
    float *_fx)
{
  auto *self = static_cast<CameraPassClient *>(_context);
  if (self->setup.pull)
    self->setup.pull(_stamp, _fx);
  return self->setup.map ? self->setup.map(_stamp) : nullptr;
}

//////////////////////////////////////////////////
int CameraPassClient::WantedThunk(void *_context)
{
  auto *self = static_cast<CameraPassClient *>(_context);
  const bool wanted = self->setup.wanted && self->setup.wanted();
  self->drawing = wanted;
  return wanted ? 1 : 0;
}
