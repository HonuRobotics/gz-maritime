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

// What a lens does with the sun and with bright things: veiling glare,
// bloom, and the sun's flare.

#version 330

uniform sampler2D RT;
// fx[0]: where the sun is in the image (x across, y down, each 0 to 1 and
//        maybe outside), the cosine of its angle off the lens's axis, and
//        how bright it is.
// fx[1]: veil, bloom, flare (each 0 to 1), and the bloom's threshold.
// fx[2]: the sun's colour.
uniform vec4 fx[8];
uniform float aspect;

in vec2 uv;
out vec4 fragColor;

const vec2 kTaps[12] = vec2[12](
  vec2(-0.326, -0.406), vec2(-0.840, -0.074), vec2(-0.696, 0.457),
  vec2(-0.203, 0.621), vec2(0.962, -0.195), vec2(0.473, -0.480),
  vec2(0.519, 0.767), vec2(0.185, -0.893), vec2(0.507, 0.064),
  vec2(0.896, 0.412), vec2(-0.322, -0.933), vec2(-0.792, -0.598));

// A soft disc: 1 inside _radius of _centre, fading over a fifth of it.
// Distances in image heights.
float Disc(vec2 _at, vec2 _centre, float _radius)
{
  vec2 d = (_at - _centre) * vec2(aspect, 1.0);
  return 1.0 - smoothstep(0.8 * _radius, _radius, length(d));
}

void main()
{
  vec3 scene = texture(RT, uv).rgb;
  vec3 seen = scene;

  // Bloom: what is brighter than the threshold bleeds into what is next
  // to it, from two rings of taps. A pixel takes only what a tap has over
  // the threshold and over the pixel itself, so a wide bright area keeps
  // its level and it is its edge that glows.
  float bloom = fx[1].y;
  if (bloom > 0.0)
  {
    float threshold = fx[1].w;
    vec3 level = max(scene, vec3(threshold));
    vec3 glow = vec3(0.0);
    for (int k = 0; k < 12; ++k)
    {
      vec2 o = kTaps[k] * vec2(1.0 / aspect, 1.0);
      vec3 tapNear = texture(RT, clamp(uv + o * 0.012, 0.0, 1.0)).rgb;
      vec3 tapFar = texture(RT, clamp(uv + o * 0.04, 0.0, 1.0)).rgb;
      glow += max(tapNear - level, 0.0) + 0.6 * max(tapFar - level, 0.0);
    }
    // The taps' weighted mean (12 of 1 and 12 of 0.6), as a part of what
    // there is between the threshold and full white
    seen += glow / 19.2 * (bloom / (1.0 - threshold + 0.05));
  }

  // The sun: only with it in front of the lens.
  vec2 sun = fx[0].xy;
  float facing = fx[0].z;
  float bright = fx[0].w;
  if (facing > 0.0 && bright > 0.0 && (fx[1].x > 0.0 || fx[1].z > 0.0))
  {
    vec3 colour = fx[2].rgb;
    // All of the sun gets in: the pass has no depth, so it cannot tell a
    // building in front of the sun from the sky around it.
    float reaches = 1.0;
    vec2 fromSun = (uv - sun) * vec2(aspect, 1.0);
    float off = length(fromSun);

    // Veiling glare: light scattered inside the lens, over the whole
    // image, most around the sun, more the nearer the sun is to the axis.
    float veil = fx[1].x * reaches * bright * facing * facing *
        (0.12 + 0.88 * exp(-off * off / 0.12));
    seen += colour * veil;

    // Flare: the sun's disc of glare, a streak across it, and ghosts on
    // the line through the image's middle, from reflections between the
    // lens's elements.
    float flare = fx[1].z * reaches * bright;
    if (flare > 0.0)
    {
      seen += colour * flare * 1.5 * exp(-off * off / 0.004);
      seen += colour * flare * 0.5 *
          exp(-abs(fromSun.y) * 90.0) * exp(-abs(fromSun.x) * 2.5);
      vec2 axis = vec2(0.5) - sun;
      seen += flare * 0.10 * vec3(0.5, 1.0, 0.6) *
          Disc(uv, vec2(0.5) + axis * 0.45, 0.045);
      seen += flare * 0.07 * vec3(1.0, 0.6, 0.4) *
          Disc(uv, vec2(0.5) + axis * 0.9, 0.09);
      seen += flare * 0.05 * vec3(0.5, 0.6, 1.0) *
          Disc(uv, vec2(0.5) + axis * 1.5, 0.14);
      seen += flare * 0.08 * vec3(1.0, 0.9, 0.5) *
          Disc(uv, vec2(0.5) - axis * 0.3, 0.025);
    }
  }
  fragColor = vec4(seen, 1.0);
}
