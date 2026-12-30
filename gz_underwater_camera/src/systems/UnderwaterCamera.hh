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
#ifndef GZ_SIM_MARITIME_SYSTEMS_UNDERWATERCAMERA_HH_
#define GZ_SIM_MARITIME_SYSTEMS_UNDERWATERCAMERA_HH_

#include <memory>

#include <gz/sim/System.hh>

namespace gz::sim::maritime
{
  class UnderwaterCameraPrivate;

  /// \brief Turns an RGBD camera into an underwater camera.
  ///
  /// Put it inside an `rgbd_camera` sensor, which renders colour and depth
  /// in one pass. For every frame it pairs the colour image with the depth
  /// image of the same time stamp, reads the world's water
  /// (gz_water_optics) at the camera, and publishes the image the camera
  /// would see through that water, with the CameraInfo.
  ///
  /// ```xml
  /// <sensor name="camera" type="rgbd_camera">
  ///   <topic>rov/camera</topic>
  ///   ...
  ///   <plugin filename="gz-maritime-underwater-camera-system"
  ///           name="gz::sim::maritime::UnderwaterCamera"/>
  /// </sensor>
  /// ```
  ///
  /// The sensor needs a `<topic>`; its own topics are unchanged.
  ///
  /// This comment is the reference for the parameters: the docs and the
  /// package README link here.
  ///
  /// Parameters, all optional. A value that makes no sense takes the default,
  /// with an error logged:
  ///
  /// * `<output_topic>`: base of the output, default `<topic>/underwater`:
  ///   `<output_topic>/image` (gz.msgs.Image, RGB, 8 bits) and
  ///   `<output_topic>/camera_info` (gz.msgs.CameraInfo), which stays the
  ///   in-air pinhole's, also with a flat port.
  /// * `<exposure>`: a positive gain on linear light, default 1, or `auto`,
  ///   which aims the mean luminance at 0.18.
  /// * `<max_gain>`: with `<exposure>` `auto`, the gain stays within
  ///   1 / max_gain and max_gain; 1 or more, default 16.
  /// * `<white_balance>`: `none` (default) or `grey_world`, which makes each
  ///   channel's mean the mean luminance, so the water's tint is taken out,
  ///   as a camera's auto white balance does.
  /// * `<shot_noise>`, `<read_noise>`: Gaussian noise on the linear light the
  ///   sensor caught, of variance shot_noise * signal + read_noise^2, before
  ///   the gain, which amplifies it as in a real camera; 0 or more, default
  ///   0.
  /// * `<seed>`: of the noise, default 1, mixed with the sensor's scoped
  ///   name, so each camera, say each of a stereo pair, gets its own noise,
  ///   the same every run.
  /// * `<forward_scatter>`: forward scatter, a Gaussian blur of the light
  ///   from the objects that grows with the range through the water, in
  ///   radians per metre: sigma = forward_scatter * range radians, at most
  ///   40 pixels, and between two pixels by the smaller of their two ranges.
  ///   0 or more, default 0; 0.005 to 0.02 looks like coastal water.
  /// * `<port>`: the port in front of the lens: `none` (default), `flat`,
  ///   which refracts by Snell's law (the image is magnified about 1.33 times
  ///   at the centre, more at the edges), or `dome`, centred on the lens,
  ///   which changes nothing.
  /// * `<water_index>`: refractive index of the water, for a flat port; 1 or
  ///   more, default 1.333.
  ///
  /// Without water optics in the world, with the camera above the water, or
  /// where the renderer draws the water already (gz_underwater_rendering),
  /// only the camera's response applies: exposure, white balance and noise.
  /// The defaults of those change nothing. Forward scatter and the port
  /// apply only under water that this plugin draws.
  ///
  /// It works only while someone listens to its output: with nobody
  /// subscribed it does not listen to the camera either, so the camera is
  /// not rendered for it. Each frame is processed on a thread of the
  /// plugin's own, with the water of the step it was rendered at; a frame
  /// that comes while one is being processed replaces the one waiting.
  class UnderwaterCamera
    : public System,
      public ISystemConfigure,
      public ISystemPostUpdate
  {
    /// \brief Constructor.
    public: UnderwaterCamera();

    /// \brief Destructor.
    public: ~UnderwaterCamera() override;

    // Documentation inherited.
    public: void Configure(const Entity &_entity,
                           const std::shared_ptr<const sdf::Element> &_sdf,
                           EntityComponentManager &_ecm,
                           EventManager &_eventMgr) override;

    // Documentation inherited.
    public: void PostUpdate(const UpdateInfo &_info,
                            const EntityComponentManager &_ecm) override;

    /// \brief Private data.
    private: std::unique_ptr<UnderwaterCameraPrivate> dataPtr;
  };
}  // namespace gz::sim::maritime

#endif  // GZ_SIM_MARITIME_SYSTEMS_UNDERWATERCAMERA_HH_
