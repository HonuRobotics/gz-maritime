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
#ifndef GZ_SIM_SYSTEMS_OGRE2CAMERAPASSBRIDGE_HH_
#define GZ_SIM_SYSTEMS_OGRE2CAMERAPASSBRIDGE_HH_

// C ABI for a system to add a full screen Ogre Next render pass to a
// camera without itself linking libgz-rendering-ogre2.so,
// which would break gz-rendering's engine loader (see gz_waves_rendering).
// The bridge lives in libcamera-pass-ogre2-bridge.so and is loaded with
// dlopen() on the render thread, after the render engine. No exception
// crosses the boundary.
//
// A pass is a fragment shader over the image the passes before it left,
// with a block of numbers the system fills right before each frame and,
// for a pass that asks for one, a map: a texture of numbers the system
// draws, and with it, if asked for, a byte map of the same size, for what
// changes far less often. The camera owns the pass; a handle only refers
// to it.

#include <stdint.h>

/// \brief The version of this ABI. Change it with any function below.
#define CAMERA_PASS_OGRE2_ABI 3

/// \brief How many vec4 the block of numbers holds: `uniform vec4 fx[8]`.
#define CAMERA_PASS_VEC4 8

/// \brief The largest side of a pass's map, texels.
#define CAMERA_PASS_MAP_MAX 4096

extern "C"
{
  /// \brief Opaque handle to one render pass, for one camera.
  typedef void *camera_pass_t;

  /// \brief What the pass asks for right before its camera draws a frame.
  /// Called on the render thread, never after camera_pass_ogre2_destroy
  /// returned for the pass's handle.
  /// \param[in] _context The context given to camera_pass_ogre2_create.
  /// \param[in] _stamp Simulation time of the frame, s.
  /// \param[out] _fx CAMERA_PASS_VEC4 * 4 floats, the shader's `fx`; as
  /// the last call left them when not written.
  /// \param[out] _bytes For a pass with a byte map, the bytes to upload:
  /// width * height, row 0 at the top, valid until the next call. NULL,
  /// as the pass sets it before the call, if they did not change.
  /// \return For a pass with a map, the map to upload: width * height * 2
  /// floats, row 0 at the top, valid until the next call. NULL if it did
  /// not change, or the pass has no map.
  typedef const float *(*camera_pass_pull_t)(void *_context, double _stamp,
      float *_fx, const uint8_t **_bytes);

  /// \brief Whether the pass is wanted for the next frame. Asked before
  /// the frame's passes are chained. Render thread; cheap.
  /// \param[in] _context The context given to camera_pass_ogre2_create.
  /// \return Non-zero if wanted.
  typedef int (*camera_pass_wanted_t)(void *_context);

  /// \brief The version of this ABI.
  /// \return CAMERA_PASS_OGRE2_ABI.
  int camera_pass_ogre2_abi_version(void);

  /// \brief Create a pass. It is not on a camera yet. Render thread.
  /// \param[in] _vs GLSL source of the vertex shader, not a file name.
  /// \param[in] _fs GLSL source of the fragment shader, not a file name.
  /// It may declare `uniform sampler2D RT` (the image so far),
  /// `uniform vec4 fx[8]`, `uniform float aspect` (width over height),
  /// `uniform float tanHalfH` (of the camera's horizontal field of view),
  /// `uniform vec2 pixel` (one pixel, in uv) and, with a map,
  /// `uniform sampler2D map` (two numbers a texel, in r and g, kept as
  /// half floats), `uniform vec2 texel` (one texel of it, in uv) and, with
  /// a byte map, `uniform sampler2D byteMap` (in r, 0 to 1); one it leaves
  /// out is not set.
  /// \param[in] _label A short name for the log and for Ogre's resources.
  /// \param[in] _mapWidth Texels across the map, in
  /// [1, CAMERA_PASS_MAP_MAX]; 0, with _mapHeight 0, for a pass with none.
  /// \param[in] _mapHeight Texels down the map.
  /// \param[in] _byteMap Non-zero for a byte map too, of the map's size
  /// (a byte a texel, all zeros until the first pull that brings one);
  /// only with a map.
  /// \param[in] _pull Called right before each frame; not NULL.
  /// \param[in] _wanted Asked whether the next frame needs the pass; not
  /// NULL.
  /// \param[in] _context Passed to _pull and _wanted.
  /// \return The handle, or NULL if an argument is NULL, empty or out of
  /// range.
  camera_pass_t camera_pass_ogre2_create(const char *_vs, const char *_fs,
      const char *_label, int _mapWidth, int _mapHeight, int _byteMap,
      camera_pass_pull_t _pull, camera_pass_wanted_t _wanted,
      void *_context);

  /// \brief Add the pass to a camera, which then owns it. Render thread.
  /// \param[in] _pass The handle.
  /// \param[in] _camera Raw pointer to a `gz::rendering::Camera` of the
  /// ogre2 engine.
  /// \param[in] _order Where it goes among the camera's passes, whatever
  /// the order they are attached in. Negative: before the passes the
  /// camera has of its own (its lens's distortion, its sensor's noise).
  /// Zero or more: after them. Among this bridge's passes on a side, the
  /// lower number first; equal ones as they were attached.
  /// \return 1 if added, 0 if an argument is NULL or Ogre refused.
  int camera_pass_ogre2_attach(camera_pass_t _pass, void *_camera,
      int _order);

  /// \brief Let go of a pass, from any thread: it never calls back again
  /// once this returns, waiting for a call in progress. The pass stays
  /// with its camera, drawing nothing, until the camera goes.
  /// \param[in] _pass The handle. NULL does nothing.
  void camera_pass_ogre2_destroy(camera_pass_t _pass);
}

#endif  // GZ_SIM_SYSTEMS_OGRE2CAMERAPASSBRIDGE_HH_
