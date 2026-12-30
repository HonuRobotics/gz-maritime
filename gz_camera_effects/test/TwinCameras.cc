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
// A test system that does what gz_sensors_rosidl_buffer does with a
// camera, without it: it makes cameras of its own in the scene that copy a
// sensor's camera, renders them on each render event and publishes their
// images. One is named as the plugin names its cameras,
// rosidl_buffer#<index>_<sensor>, the other <other>#<index>_<sensor>, a
// name no pass client looks for.
//
//   <sensor>   the sensor's camera, as the scene names it (required)
//   <index>    the number in the names (0)
//   <topic>    the images go to <topic>/plugin and <topic>/other (required)
//   <after>    render events to let pass before making them (0)
//   <remove>   render events after making them to remove the plugin's (0:
//              never)

#include <gz/msgs/image.pb.h>

#include <memory>
#include <string>

#include <gz/common/Console.hh>
#include <gz/common/Event.hh>
#include <gz/plugin/Register.hh>
#include <gz/rendering/Camera.hh>
#include <gz/rendering/Image.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/rendering/Events.hh>
#include <gz/transport/Node.hh>

namespace gz::sim::maritime::test
{
/// \brief Cameras that copy a sensor's camera, one named as
/// gz_sensors_rosidl_buffer names its cameras.
class TwinCameras : public System, public ISystemConfigure
{
  // Documentation inherited
  public: void Configure(const Entity &,
                         const std::shared_ptr<const sdf::Element> &_sdf,
                         EntityComponentManager &,
                         EventManager &_eventMgr) override
  {
    this->sensor = _sdf->Get<std::string>("sensor", "").first;
    const std::string topic = _sdf->Get<std::string>("topic", "").first;
    const std::string index =
        std::to_string(_sdf->Get<int>("index", 0).first);
    this->after = _sdf->Get<int>("after", 0).first;
    this->remove = _sdf->Get<int>("remove", 0).first;
    if (this->sensor.empty() || topic.empty())
    {
      gzerr << "[TwinCameras] needs <sensor> and <topic>\n";
      return;
    }
    this->names[0] = "rosidl_buffer#" + index + "_" + this->sensor;
    this->names[1] = "other#" + index + "_" + this->sensor;
    this->pubs[0] = this->node.Advertise<msgs::Image>(topic + "/plugin");
    this->pubs[1] = this->node.Advertise<msgs::Image>(topic + "/other");
    this->conn = _eventMgr.Connect<events::Render>(
        [this]() { this->OnRender(); });
  }

  /// \brief Render thread: make the cameras once the sensor's is there, a
  /// frame later render them, publish their images.
  private: void OnRender()
  {
    rendering::ScenePtr scene = rendering::sceneFromFirstRenderEngine();
    if (!scene)
      return;
    if (!this->made)
    {
      auto source = std::dynamic_pointer_cast<rendering::Camera>(
          scene->SensorByName(this->sensor));
      if (!source || this->seen++ < this->after)
        return;
      for (int i = 0; i < 2; ++i)
      {
        rendering::CameraPtr camera = scene->CreateCamera(this->names[i]);
        camera->SetImageWidth(source->ImageWidth());
        camera->SetImageHeight(source->ImageHeight());
        camera->SetNearClipPlane(source->NearClipPlane());
        camera->SetFarClipPlane(source->FarClipPlane());
        camera->SetAspectRatio(source->AspectRatio());
        camera->SetHFOV(source->HFOV());
        camera->SetImageFormat(rendering::PF_R8G8B8);
        camera->SetAntiAliasing(source->AntiAliasing());
        camera->SetWorldPose(source->WorldPose());
        scene->RootVisual()->AddChild(camera);
        this->cameras[i] = camera;
      }
      // Rendered from the next event: the scene's PreRender takes them
      this->made = true;
      return;
    }
    if (this->remove > 0 && this->cameras[0] &&
        ++this->rendered > this->remove)
    {
      scene->DestroySensor(this->cameras[0]);
      this->cameras[0].reset();
      gzmsg << "[TwinCameras] removed [" << this->names[0] << "]\n";
    }
    for (int i = 0; i < 2; ++i)
    {
      if (!this->cameras[i])
        continue;
      this->cameras[i]->Render();
      this->cameras[i]->PostRender();
      rendering::Image image = this->cameras[i]->CreateImage();
      this->cameras[i]->Copy(image);
      msgs::Image msg;
      msg.set_width(this->cameras[i]->ImageWidth());
      msg.set_height(this->cameras[i]->ImageHeight());
      msg.set_pixel_format_type(msgs::PixelFormatType::RGB_INT8);
      msg.set_step(msg.width() * 3);
      msg.set_data(image.Data<unsigned char>(), image.MemorySize());
      this->pubs[i].Publish(msg);
    }
  }

  /// \brief The sensor's camera's name in the scene.
  private: std::string sensor;

  /// \brief The cameras' names: the plugin's, the other.
  private: std::string names[2];

  /// \brief Render events to let pass, and after making them, to remove
  /// the plugin's.
  private: int after{0};
  private: int remove{0};

  /// \brief Render events seen before, and after, making them.
  private: int seen{0};
  private: int rendered{0};

  /// \brief Whether they were made.
  private: bool made{false};

  /// \brief The cameras.
  private: rendering::CameraPtr cameras[2];

  /// \brief Their images' publishers.
  private: transport::Node::Publisher pubs[2];

  /// \brief Transport node.
  private: transport::Node node;

  /// \brief The render event. Last, so it is cut first.
  private: common::ConnectionPtr conn;
};
}  // namespace gz::sim::maritime::test

GZ_ADD_PLUGIN(gz::sim::maritime::test::TwinCameras, gz::sim::System,
              gz::sim::ISystemConfigure)
