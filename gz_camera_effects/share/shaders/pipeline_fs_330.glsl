// Copyright (C) 2026 Honu Robotics
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// What a camera's sensor and electronics do to the image: a rolling
// shutter, vignetting, exposure and white balance, sensor noise, and
// compression.

#version 330

uniform sampler2D RT;
// fx[0]: the gains on red, green and blue (white balance times exposure).
// fx[1]: vignette, noise, compression (each 0 to 1), and a number that
//        changes every frame, for the noise.
// fx[2]: the rolling shutter's skew from the top row to the bottom: across
//        (image widths), down (image heights), and the turn (rad).
uniform vec4 fx[8];
uniform float aspect;
uniform vec2 pixel;

in vec2 uv;
out vec4 fragColor;

// A hash of a pixel and a frame, in [0, 1).
float Hash(vec3 _p)
{
  _p = fract(_p * vec3(0.1031, 0.1030, 0.0973));
  _p += dot(_p, _p.yzx + 33.33);
  return fract((_p.x + _p.y) * _p.z);
}

// What the lens and the sensor make of the scene at a place: the row's own
// instant (the rolling shutter), the corners' share of the light, and the
// gains.
vec3 Exposed(vec2 _at)
{
  // The row was read (v - 0.5) readout times from the middle one: the
  // camera had turned on, so its content is from elsewhere in the frame
  // that was rendered for the middle row's instant
  float late = _at.y - 0.5;
  vec2 from = _at - vec2(fx[2].x, fx[2].y) * late;
  float turn = fx[2].z * late;
  if (turn != 0.0)
  {
    vec2 c = (from - 0.5) * vec2(aspect, 1.0);
    float s = sin(turn);
    float k = cos(turn);
    from = 0.5 + vec2(c.x * k - c.y * s, c.x * s + c.y * k) /
        vec2(aspect, 1.0);
  }
  vec3 light = texture(RT, clamp(from, 0.0, 1.0)).rgb;
  // Vignetting: the fourth power of the cosine of the angle off the axis,
  // scaled so the corners lose what the parameter says
  if (fx[1].x > 0.0)
  {
    vec2 c = (_at - 0.5) * vec2(aspect, 1.0);
    float r2 = dot(c, c) / (0.25 * (aspect * aspect + 1.0));
    light *= 1.0 - fx[1].x * r2 * (2.0 - r2);
  }
  return light * fx[0].rgb;
}

void main()
{
  vec3 seen = Exposed(uv);

  // Sensor noise: photon noise grows with the square root of the light,
  // on a floor of read noise; each channel its own, new every frame.
  float noise = fx[1].y;
  if (noise > 0.0)
  {
    vec2 at = floor(uv / pixel);
    vec3 n = vec3(Hash(vec3(at, fx[1].w)), Hash(vec3(at, fx[1].w + 17.0)),
                  Hash(vec3(at, fx[1].w + 43.0))) +
             vec3(Hash(vec3(at, fx[1].w + 71.0)),
                  Hash(vec3(at, fx[1].w + 97.0)),
                  Hash(vec3(at, fx[1].w + 131.0))) - 1.0;
    seen += n * noise * (0.02 + 0.12 * sqrt(max(seen, 0.0)));
    seen = max(seen, 0.0);
  }

  // Compression, as a starved video link does it: colour kept at a
  // quarter of the resolution, detail quantized inside 8 pixel blocks, and
  // few levels of brightness.
  float squeeze = fx[1].z;
  if (squeeze > 0.0)
  {
    vec2 block = 8.0 * pixel;
    vec2 corner = floor(uv / block) * block;
    // The block's mean, from four taps inside it
    vec3 mean = 0.25 * (Exposed(corner + block * vec2(0.25, 0.25)) +
                        Exposed(corner + block * vec2(0.75, 0.25)) +
                        Exposed(corner + block * vec2(0.25, 0.75)) +
                        Exposed(corner + block * vec2(0.75, 0.75)));
    const vec3 kLuma = vec3(0.2126, 0.7152, 0.0722);
    float luma = dot(seen, kLuma);
    float meanLuma = dot(mean, kLuma);
    // Detail: what the pixel has over its block's mean, in steps that
    // grow with the compression
    float quantum = mix(0.004, 0.12, squeeze);
    float detail = round((luma - meanLuma) / quantum) * quantum;
    // Colour: the block's, more the harder the squeeze
    vec3 chroma = mix(seen - luma, mean - meanLuma, squeeze);
    float levels = mix(256.0, 24.0, squeeze);
    float y = round((meanLuma + detail) * levels) / levels;
    seen = mix(seen, max(vec3(y) + chroma, 0.0), min(1.0, squeeze * 4.0));
  }
  fragColor = vec4(seen, 1.0);
}
