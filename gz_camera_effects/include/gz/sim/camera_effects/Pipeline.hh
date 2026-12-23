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
#ifndef GZ_SIM_CAMERA_EFFECTS_PIPELINE_HH_
#define GZ_SIM_CAMERA_EFFECTS_PIPELINE_HH_

#include <cstdint>
#include <string>

#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>

namespace gz::sim::camera_effects
{
/// \brief What a camera's sensor and electronics do to the image the lens
/// gives them.
struct PipelineParams
{
  /// \brief White balance: the gain on red, green and blue, each 0 to 8.
  /// 1 1 1 leaves the colours as they are; a balance set for another
  /// light gives a cast.
  math::Vector3d whiteBalance{1.0, 1.0, 1.0};

  /// \brief Exposure, in stops, -6 to 6: each stop doubles the light.
  double exposure{0.0};

  /// \brief Vignetting: how much darker the corners are than the middle,
  /// 0 (none) to 1 (black corners).
  double vignette{0.0};

  /// \brief Sensor noise, 0 (none) to 1: grain that grows with the square
  /// root of the light, as photon noise does, on a floor of read noise.
  double noise{0.0};

  /// \brief Rolling shutter: seconds between reading the first row and
  /// the last, 0 (a global shutter) to 0.1.
  double readoutTime{0.0};

  /// \brief Compression, 0 (none) to 1 (a starved link): colour kept per
  /// block of 8 pixels, detail quantized inside each block, and banding.
  double compression{0.0};
};

/// \brief Parameters made safe: a non-finite field takes its default, then
/// each is clamped to the range its member documents.
/// \param[in] _params The parameters.
/// \return The safe parameters.
PipelineParams Sanitize(const PipelineParams &_params);

/// \brief How fast a camera turns, about its own axes, rad/s.
struct CameraRates
{
  /// \brief To its left: the image's content moves right.
  double yaw{0.0};

  /// \brief Nose up: the image's content moves down.
  double pitch{0.0};

  /// \brief About its axis, right side down.
  double roll{0.0};
};

/// \brief A body's angular velocity as a camera's rates. A Gazebo camera
/// looks along its +x; its +y is its left and its +z is up.
/// \param[in] _angularVelocity World frame, rad/s; not finite gives none.
/// \param[in] _camera The camera's orientation in the world.
/// \return yaw, the part about the camera's +z; pitch, minus the part
/// about its +y; roll, the part about its +x.
CameraRates RatesInCamera(const math::Vector3d &_angularVelocity,
                          const math::Quaterniond &_camera);

/// \brief What a rolling shutter does to each row, for the shader: a row
/// at v (0 the top, 1 the bottom) is read (v - 0.5) readout times after
/// the middle one, when the camera has turned on.
struct ShutterSkew
{
  /// \brief How far, in image widths, the content of the bottom row is to
  /// the right of the top row's.
  double across{0.0};

  /// \brief How far, in image heights, the content of the bottom row is
  /// below where it would be: the image is stretched (or squeezed, if
  /// negative) by this.
  double down{0.0};

  /// \brief How much, rad, the bottom row is turned against the top one.
  double turn{0.0};
};

/// \brief The skew of a rolling shutter. Small angles: a turn of a moves
/// the middle of the image by a / (2 tan(fov / 2)).
/// \param[in] _rates How fast the camera turns.
/// \param[in] _readoutTime Seconds from the first row to the last.
/// \param[in] _hfov The horizontal field of view, rad, in (0, pi).
/// \param[in] _aspect Image width over height, positive.
/// \return The skew; none for a readout time, field of view or aspect
/// that is not one.
ShutterSkew RollingShutter(const CameraRates &_rates, double _readoutTime,
                           double _hfov, double _aspect);

/// \brief Whether a pipeline pass has anything to do.
/// \param[in] _params The parameters, sanitized.
/// \param[in] _skew The rolling shutter's skew now.
/// \return False when the image would come out as it went in.
bool PipelineDraws(const PipelineParams &_params, const ShutterSkew &_skew);
/// \brief A 32-bit integer mixer (lowbias32): every input bit changes
/// about half of the output bits. The shader's Mix is the same function.
/// \param[in] _x The value.
/// \return The mixed value.
std::uint32_t Mix32(std::uint32_t _x);

/// \brief The key of a camera's sensor noise: from the sensor's scoped
/// name and the seed, each mixed in on its own, so that two cameras never
/// draw the same grain, and seeds 1 and 1001 differ.
/// \param[in] _sensorName The sensor's scoped name.
/// \param[in] _seed The seed.
/// \return The key the shader hashes with each pixel, frame and channel.
std::uint32_t NoiseKey(const std::string &_sensorName, std::uint32_t _seed);

/// \brief The frame's number for the noise: its stamp in milliseconds, in
/// 32 bits; the grain repeats only every 49 days of simulation.
/// \param[in] _stamp The frame's stamp, s; not finite or negative gives 0.
/// \return The number.
std::uint32_t NoiseFrame(double _stamp);

}  // namespace gz::sim::camera_effects

#endif  // GZ_SIM_CAMERA_EFFECTS_PIPELINE_HH_
