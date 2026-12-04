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
#ifndef GZ_SIM_MARITIME_SYSTEMS_CAMERAPASSCLIENT_HH_
#define GZ_SIM_MARITIME_SYSTEMS_CAMERAPASSCLIENT_HH_

#include <atomic>
#include <functional>
#include <mutex>
#include <string>

#include <gz/common/Event.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>

namespace gz::sim::maritime
{
/// \brief What every system of this package does to put a full screen pass
/// on its camera: it checks the sensor, names the camera and its topics
/// once the sensor is under the world (so a camera spawned at run time
/// works), and on the render thread loads the Ogre bridge, reads the
/// shaders and hands the camera the pass.
///
/// Its two callbacks run on the render thread: they lock what they share
/// with the simulation thread themselves. It connects to scene updates,
/// never to PreRender, which would make the sensors update the scene on
/// every step.
class CameraPassClient
{
  /// \brief Fills the shader's block of numbers for a frame: its
  /// simulation time, s, and CAMERA_PASS_VEC4 * 4 floats.
  public: using Pull = std::function<void(double, float *)>;

  /// \brief Whether the next frame needs the pass.
  public: using Wanted = std::function<bool()>;

  /// \brief What makes one pass.
  public: struct Setup
  {
    /// \brief A short name: the log's tag and the topics' last part.
    std::string label;

    /// \brief The fragment shader's file, in the package's shader folder.
    std::string fragmentShader;

    /// \brief Whether the pass goes after the camera's other passes (what
    /// its electronics do) or before them (what its lens does).
    bool last{false};

    /// \brief Called right before each frame. Render thread.
    Pull pull;

    /// \brief Asked before each frame. Render thread.
    Wanted wanted;
  };

  /// \brief Destructor: no more scene updates, then the pass lets go.
  public: ~CameraPassClient();

  /// \brief Take a sensor. Call from the system's Configure.
  /// \param[in] _sensor The entity the plugin is on.
  /// \param[in] _ecm The entity component manager.
  /// \param[in] _eventMgr The event manager.
  /// \param[in] _setup What makes the pass.
  /// \return False, with an error logged, unless the entity is a
  /// `<sensor type="camera">`.
  public: bool Configure(Entity _sensor, const EntityComponentManager &_ecm,
                         EventManager &_eventMgr, const Setup &_setup);

  /// \brief Name the camera and its topics, once the sensor is under the
  /// world. Call every step until it returns true.
  /// \param[in] _ecm The entity component manager.
  /// \return True once named.
  public: bool Name(const EntityComponentManager &_ecm);

  /// \brief The sensor.
  /// \return The entity, or none before Configure accepted one.
  public: Entity Sensor() const;

  /// \brief The topics' base: `/<scoped sensor name>/<label>`.
  /// \return The base; empty before Name returned true.
  public: const std::string &Base() const;

  /// \brief The image's width over its height, and its horizontal field
  /// of view, rad, from the sensor's description.
  /// \return The value.
  public: double Aspect() const;
  public: double Hfov() const;

  /// \brief Whether the pass is on the camera.
  /// \return True once attached; false again after the renderer went.
  public: bool Attached() const;

  /// \brief Whether the pass was wanted the last time the renderer asked.
  /// \return True if it was.
  public: bool Drawing() const;

  /// \brief On each scene update, until the pass is on the camera.
  private: void OnSceneUpdate();

  /// \brief The renderer is going.
  private: void OnTeardown();

  /// \brief Let go of the pass.
  private: void Release();

  /// \brief The bridge's callbacks.
  private: static void PullThunk(void *_context, double _stamp, float *_fx);
  private: static int WantedThunk(void *_context);

  /// \brief What makes the pass.
  private: Setup setup;

  /// \brief The sensor, its camera's name in the scene and its topics.
  private: Entity sensor{kNullEntity};
  private: std::string cameraName;
  private: std::string base;
  private: double aspect{4.0 / 3.0};
  private: double hfov{1.0};

  /// \brief True once named; then cameraName and base never change.
  private: std::atomic<bool> named{false};

  /// \brief The handle of the pass, and what guards it.
  private: std::mutex passMutex;
  private: void *pass{nullptr};

  /// \brief State for the system's report.
  private: std::atomic<bool> attached{false};
  private: std::atomic<bool> drawing{false};
  private: std::atomic<bool> failed{false};

  /// \brief Scene updates looked at without finding the camera.
  private: int tries{0};

  /// \brief Connections; the destructor cuts them first.
  private: common::ConnectionPtr sceneUpdateConn;
  private: common::ConnectionPtr teardownConn;
};
}  // namespace gz::sim::maritime

#endif  // GZ_SIM_MARITIME_SYSTEMS_CAMERAPASSCLIENT_HH_
