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
// fx[1]: vignette, noise, compression (each 0 to 1), unused.
// fx[2]: the rolling shutter's skew from the top row to the bottom: across
//        (image widths), down (image heights), and the turn (rad).
// fx[3]: the noise's key (the camera's and the seed's), then the frame's
//        number, each as two 16-bit halves, low first.
uniform vec4 fx[8];
uniform float aspect;
uniform vec2 pixel;

in vec2 uv;
out vec4 fragColor;

// A 32-bit integer mixer (lowbias32), Mix32 in Pipeline.cc.
uint Mix(uint _x)
{
  _x ^= _x >> 16u;
  _x *= 0x7feb352du;
  _x ^= _x >> 15u;
  _x *= 0x846ca68bu;
  _x ^= _x >> 16u;
  return _x;
}

// A hash of a pixel, a frame and a draw, in [0, 1): each an integer of its
// own, mixed in on its own, so that no two of them share a hash.
float Hash(uvec2 _pixel, uint _frame, uint _key, uint _draw)
{
  uint h = Mix(_key ^ Mix(_draw));
  h = Mix(h ^ _pixel.x);
  h = Mix(h ^ _pixel.y);
  h = Mix(h ^ _frame);
  return float(h >> 8u) * (1.0 / 16777216.0);
}

// Light to the camera's 8-bit code values (a gamma of 2.2), and back: what
// a video link quantizes.
float Encode(float _light)
{
  return pow(max(_light, 0.0), 1.0 / 2.2);
}
float Decode(float _code)
{
  return pow(max(_code, 0.0), 2.2);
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
  // Vignetting: a smooth falloff from the middle that reaches 1 - vignette
  // at the corners, whatever the field of view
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
    uvec2 at = uvec2(floor(uv / pixel));
    uint key = uint(fx[3].x) | (uint(fx[3].y) << 16u);
    uint frame = uint(fx[3].z) | (uint(fx[3].w) << 16u);
    // Two draws a channel, summed: a triangular spread around zero
    vec3 n = vec3(Hash(at, frame, key, 0u), Hash(at, frame, key, 1u),
                  Hash(at, frame, key, 2u)) +
             vec3(Hash(at, frame, key, 3u), Hash(at, frame, key, 4u),
                  Hash(at, frame, key, 5u)) - 1.0;
    seen += n * noise * (0.02 + 0.12 * sqrt(max(seen, 0.0)));
    seen = max(seen, 0.0);
  }

  // Compression, as a starved video link does it: colour kept per block of
  // 8 pixels, detail quantized inside each block, and few levels of
  // brightness. The brightness is quantized as the link codes it, gamma
  // encoded, so its steps are even to the eye: in linear light they would
  // swallow the darks and spare the brights.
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
    float code = Encode(luma);
    float meanCode = Encode(meanLuma);
    // Detail: what the pixel has over its block's mean, in steps that
    // grow with the compression
    float quantum = mix(0.004, 0.12, squeeze);
    float detail = round((code - meanCode) / quantum) * quantum;
    // Colour: the block's, more the harder the squeeze
    vec3 chroma = mix(seen - luma, mean - meanLuma, squeeze);
    float levels = mix(256.0, 24.0, squeeze);
    float y = Decode(round((meanCode + detail) * levels) / levels);
    seen = mix(seen, max(vec3(y) + chroma, 0.0), min(1.0, squeeze * 4.0));
  }
  fragColor = vec4(seen, 1.0);
}
