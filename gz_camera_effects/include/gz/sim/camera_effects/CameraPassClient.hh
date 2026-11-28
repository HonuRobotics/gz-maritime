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
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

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
/// The pass also goes on every camera gz_sensors_rosidl_buffer renders the
/// same sensor with (`rosidl_buffer#<n>_<camera name>`), so that the images
/// it publishes in ROS 2 have the effect too: one pass per camera, fed by the
/// same callbacks.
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
  /// valid until the next call that returns one, or null if the map did not
  /// change. Called once per frame stamp, whatever the cameras.
  public: using Map = std::function<const float *(double)>;

  /// \brief Draws the pass's byte map for a frame, given its simulation
  /// time, s, right after the map. It returns mapWidth * mapHeight bytes,
  /// row 0 at the top, valid until the next call that returns some, or
  /// null if they did not change. For what changes far less often than the
  /// map. Called once per frame stamp, whatever the cameras.
  public: using ByteMap = std::function<const std::uint8_t *(double)>;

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

    /// \brief Called after map, for a pass with a map that wants a byte
    /// map too: the shader's `uniform sampler2D byteMap`. Render thread.
    ByteMap byteMap;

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

  /// \brief Whether the pass is on Gazebo's camera.
  /// \return True once attached; false again after the renderer went.
  public: bool Attached() const;

  /// \brief Whether the pass was wanted the last time the renderer asked.
  /// \return True if it was.
  public: bool Drawing() const;

  /// \brief The cameras of gz_sensors_rosidl_buffer the pass is on.
  /// \return How many.
  public: int PluginCameras() const;

  /// \brief On each scene update, until the pass is on the camera.
  private: void OnSceneUpdate();

  /// \brief The renderer is going.
  private: void OnTeardown();

  /// \brief Let go of the passes.
  private: void Release();

  /// \brief A camera with the pass, and what its pass last saw.
  private: struct Target
  {
    /// \brief The client, for the bridge's callbacks.
    CameraPassClient *client{nullptr};
    /// \brief The camera's name in the scene.
    std::string camera;
    /// \brief Whether it is one of gz_sensors_rosidl_buffer's.
    bool plugin{false};
    /// \brief The bridge's handle of its pass.
    void *pass{nullptr};
    /// \brief The map generation its pass has; 0 for none.
    std::uint64_t mapSeen{0};
    /// \brief The byte map generation its pass has; 0 for none.
    std::uint64_t bytesSeen{0};
  };

  /// \brief Make a pass and put it on a camera. Render thread.
  /// \param[in] _camera The camera.
  /// \param[in] _name Its name in the scene.
  /// \return False if it could not; logged.
  private: bool AttachTo(void *_camera, const std::string &_name);

  /// \brief The bridge's callbacks.
  private: static const float *PullThunk(void *_context, double _stamp,
                                         float *_fx,
                                         const std::uint8_t **_bytes);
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

  /// \brief The cameras with the pass (Gazebo's, the plugin's), and what
  /// guards them.
  private: std::mutex passMutex;
  private: std::vector<std::unique_ptr<Target>> targets;

  /// \brief The map of the last frame drawn: its stamp, the data the map
  /// callback last gave and how many it gave. Render thread only.
  private: double mapStamp{-1.0};
  private: const float *lastMap{nullptr};
  private: std::uint64_t mapGeneration{0};

  /// \brief The same for the byte map.
  private: const std::uint8_t *lastBytes{nullptr};
  private: std::uint64_t bytesGeneration{0};

  /// \brief The shaders, read once.
  private: std::string vsText;
  private: std::string fsText;

  /// \brief The plugin's cameras the pass could not go on, not tried
  /// again.
  private: std::vector<std::string> refused;

  /// \brief How many of the plugin's cameras have the pass.
  private: std::atomic<int> pluginCameras{0};

  /// \brief State for the system's report.
  private: std::atomic<bool> attached{false};
  private: std::atomic<bool> drawing{false};
  private: std::atomic<bool> failed{false};

  /// \brief Scene updates looked at without finding Gazebo's camera.
  private: int tries{0};

  /// \brief Connections; the destructor cuts them first.
  private: common::ConnectionPtr sceneUpdateConn;
  private: common::ConnectionPtr teardownConn;
};
}  // namespace gz::sim::maritime

#endif  // GZ_SIM_CAMERA_EFFECTS_CAMERAPASSCLIENT_HH_
