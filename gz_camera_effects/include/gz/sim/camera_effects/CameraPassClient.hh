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
#ifndef GZ_SIM_CAMERA_EFFECTS_CAMERAPASSCLIENT_HH_
#define GZ_SIM_CAMERA_EFFECTS_CAMERAPASSCLIENT_HH_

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
/// \brief What a system inside a camera sensor does to put a full screen
/// pass on its camera, in this package or another: it checks the sensor,
/// names the camera and its topics once the sensor is under the world (so
/// a camera spawned at run time works), and on the render thread loads the
/// Ogre bridge, reads the shaders and hands the camera the pass.
///
/// Its callbacks run on the render thread: they lock what they share with
/// the simulation thread themselves. It connects to scene updates, never
/// to PreRender, which would make the sensors update the scene on every
/// step.
///
/// Declare it after everything its callbacks use, so it is destroyed
/// first: its destructor waits for a callback in progress, and none comes
/// after.
class CameraPassClient
{
  /// \brief Where a pass goes among its camera's passes, whatever the
  /// order the systems attach them in: the lower number first. Negative
  /// is in front of the sensor, before the passes the camera has of its
  /// own (its lens's distortion, its sensor's noise); zero or more is
  /// after them.
  public: enum Order : int
  {
    /// \brief What is on the glass in front of the lens: water.
    kOnTheGlass = -200,

    /// \brief What the lens does to the light: its glare.
    kInTheLens = -100,

    /// \brief What the camera's electronics do to the sensor's image.
    kElectronics = 100
  };

  /// \brief Fills the shader's block of numbers for a frame: its
  /// simulation time, s, and 32 floats, the shader's `uniform vec4 fx[8]`.
  public: using Pull = std::function<void(double, float *)>;

  /// \brief Draws the pass's map for a frame, given its simulation time,
  /// s. It returns mapWidth * mapHeight * 2 floats, row 0 at the top,
  /// valid until the next call, or null if the map did not change.
  public: using Map = std::function<const float *(double)>;

  /// \brief Whether the next frame needs the pass.
  public: using Wanted = std::function<bool()>;

  /// \brief What makes one pass.
  public: struct Setup
  {
    /// \brief A short name: the log's tag.
    std::string label;

    /// \brief The topics' last part; empty for the label.
    std::string topic;

    /// \brief The folder of the shaders; empty for this package's own.
    std::string shaderDir;

    /// \brief The vertex shader's file, in that folder.
    std::string vertexShader{"camera_pass_vs_330.glsl"};

    /// \brief The fragment shader's file, in that folder.
    std::string fragmentShader;

    /// \brief Where the pass goes among the camera's: an Order, or a
    /// number between two of them.
    int order{kInTheLens};

    /// \brief Texels across and down the pass's map, the shader's
    /// `uniform sampler2D map`: two numbers a texel. 0 and 0 for a pass
    /// with none.
    int mapWidth{0};
    int mapHeight{0};

    /// \brief Called right before each frame. Render thread.
    Pull pull;

    /// \brief Called after pull, for a pass with a map. Render thread.
    Map map;

    /// \brief Asked before each frame. Render thread.
    Wanted wanted;
  };

  /// \brief Destructor: a scene update in progress finishes, none after
  /// it does anything, and the pass lets go.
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

  /// \brief The camera's name in the rendering scene.
  /// \return The name; empty before Name returned true.
  public: const std::string &CameraName() const;

  /// \brief The topics' base: `/<scoped sensor name>/<topic>`.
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
  private: static const float *PullThunk(void *_context, double _stamp,
                                         float *_fx);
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

  /// \brief Held through a scene update, so that the destructor waits
  /// for one in progress, which may be attaching the pass; set once the
  /// destructor has begun, so that one coming after does nothing.
  private: std::mutex updateMutex;
  private: bool closing{false};

  /// \brief Connections; the destructor cuts them first.
  private: common::ConnectionPtr sceneUpdateConn;
  private: common::ConnectionPtr teardownConn;
};
}  // namespace gz::sim::maritime

#endif  // GZ_SIM_CAMERA_EFFECTS_CAMERAPASSCLIENT_HH_
