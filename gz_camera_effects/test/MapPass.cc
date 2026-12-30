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
// A test system that puts a pass with a map on a camera, as the lens drops
// do, through CameraPassClient: its shader adds the map's first number to
// the image. The map is drawn once, on the first frame, and never changes,
// so a camera that comes later has the pass draw it only if the client
// hands it the map it kept. Its state goes to <base>/state: attached and
// plugin_cameras.
//
//   <value>   the map's first number, added to each channel (0.5)

#include <gz/msgs/param.pb.h>

#include <memory>
#include <mutex>
#include <vector>

#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>

#include "gz/sim/camera_effects/CameraPassClient.hh"

namespace gz::sim::maritime::test
{
/// \brief A pass with a map drawn once.
class MapPass : public System, public ISystemConfigure,
                public ISystemPostUpdate
{
  // Documentation inherited
  public: void Configure(const Entity &_entity,
                         const std::shared_ptr<const sdf::Element> &_sdf,
                         EntityComponentManager &_ecm,
                         EventManager &_eventMgr) override
  {
    const float value =
        static_cast<float>(_sdf->Get<double>("value", 0.5).first);
    this->data.assign(kWidth * kHeight * 2, 0.0f);
    for (std::size_t i = 0; i < this->data.size(); i += 2)
      this->data[i] = value;

    CameraPassClient::Setup setup;
    setup.label = "map_pass";
    setup.topic = "map";
    setup.shaderDir = MAP_PASS_SHADER_DIR;
    setup.fragmentShader = "map_pass_fs_330.glsl";
    setup.mapWidth = kWidth;
    setup.mapHeight = kHeight;
    // Only on the first frame: after it, the map did not change
    setup.map = [this](double) -> const float *
    {
      if (this->drawn)
        return nullptr;
      this->drawn = true;
      return this->data.data();
    };
    setup.wanted = []() { return true; };
    this->configured =
        this->client.Configure(_entity, _ecm, _eventMgr, setup);
  }

  // Documentation inherited
  public: void PostUpdate(const UpdateInfo &,
                          const EntityComponentManager &_ecm) override
  {
    if (!this->configured || !this->client.Name(_ecm))
      return;
    if (!this->pub)
    {
      this->pub = this->node.Advertise<msgs::Param>(
          this->client.Base() + "/state");
    }
    msgs::Param msg;
    auto &params = *msg.mutable_params();
    params["attached"].set_type(msgs::Any::BOOLEAN);
    params["attached"].set_bool_value(this->client.Attached());
    params["plugin_cameras"].set_type(msgs::Any::INT32);
    params["plugin_cameras"].set_int_value(this->client.PluginCameras());
    this->pub.Publish(msg);
  }

  /// \brief Texels across and down the map.
  private: static constexpr int kWidth{4};
  private: static constexpr int kHeight{4};

  /// \brief The map. Render thread, once drawn.
  private: std::vector<float> data;

  /// \brief Whether the map was drawn. Render thread.
  private: bool drawn{false};

  /// \brief Whether Configure took the sensor.
  private: bool configured{false};

  /// \brief The state's publisher.
  private: transport::Node::Publisher pub;

  /// \brief Transport node.
  private: transport::Node node;

  /// \brief The pass. Last, so it is destroyed first.
  private: CameraPassClient client;
};
}  // namespace gz::sim::maritime::test

GZ_ADD_PLUGIN(gz::sim::maritime::test::MapPass, gz::sim::System,
              gz::sim::ISystemConfigure, gz::sim::ISystemPostUpdate)
