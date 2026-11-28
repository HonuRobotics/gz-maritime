// Copyright (C) 2026 Honu Robotics
//
// Licensed under the Apache License, Version 2.0 (the "License");

#version 330

// Drops as small lenses, by refraction: the height of water on the lens
// gives a surface normal; the camera ray leaves the water through that
// surface by Snell's law, and the direction it goes out on is projected back
// into the image to find what the drop shows.
uniform sampler2D RT;
// The drop map. r: water height (image heights), g: wet film
uniform sampler2D map;
// The salt left by dried drops, 0 to 1: the pass's byte map
uniform sampler2D byteMap;
uniform float aspect;
uniform float tanHalfH;
// fx[0].x: the focus, 0 blurred to 1 sharp. fx[1]: the films on the
// port: x, how fogged it is (condensation inside the housing), 0 to 1; y,
// how much growth covers it, 0 to 1; z, a number in [0, 1) that places
// the patches of both.
uniform vec4 fx[8];
uniform vec2 texel;

in vec2 uv;
out vec4 fragColor;

const float kIor = 1.333;
// What is left of the view where the light is totally reflected
const float kTotalReflection = 0.15;
// How much of a frame beyond its border a drop shows, at most, darkened
const float kOutsideDarkening = 0.35;
// Growth on the port: what it lets through, its own colour, and how much
// of what is behind its thickest part it hides
const vec3 kGrowthTint = vec3(0.42, 0.6, 0.28);
const vec3 kGrowthColour = vec3(0.09, 0.15, 0.04);
const float kGrowthCover = 0.9;
// Condensation: the grey it adds, and how much of what is behind it hides
const float kMistVeil = 0.4;
const float kMistCover = 0.92;
// The white a salt stain adds, and how much of what is behind its
// thickest part it hides
const float kSaltVeil = 0.22;
const float kSaltCover = 0.85;
// Water height, in image heights, over which a texel turns from film to drop
const float kDropEdge = 0.0015;
const vec2 kTaps[12] = vec2[12](
  vec2(-0.326, -0.406), vec2(-0.840, -0.074), vec2(-0.696, 0.457),
  vec2(-0.203, 0.621), vec2(0.962, -0.195), vec2(0.473, -0.480),
  vec2(0.519, 0.767), vec2(0.185, -0.893), vec2(0.507, 0.064),
  vec2(0.896, 0.412), vec2(-0.322, -0.933), vec2(-0.792, -0.598));

// A hash of a lattice point, in [0, 1).
float Hash(vec2 _p)
{
  vec3 q = fract(vec3(_p.xyx) * 0.1031);
  q += dot(q, q.yzx + 33.33);
  return fract((q.x + q.y) * q.z);
}

// Smooth noise in [0, 1]: lattice values, blended.
float Noise(vec2 _p)
{
  vec2 i = floor(_p);
  vec2 f = fract(_p);
  vec2 u = f * f * (3.0 - 2.0 * f);
  return mix(mix(Hash(i), Hash(i + vec2(1.0, 0.0)), u.x),
             mix(Hash(i + vec2(0.0, 1.0)), Hash(i + vec2(1.0, 1.0)), u.x),
             u.y);
}

// Four octaves of it, in [0, 1], each turned against the one before so
// the lattice does not show.
float Patches(vec2 _p)
{
  const mat2 turn = mat2(0.8, -0.6, 0.6, 0.8);
  float sum = 0.0;
  float weight = 0.5;
  for (int k = 0; k < 4; ++k)
  {
    sum += weight * Noise(_p);
    _p = turn * _p * 2.03 + 7.1;
    weight *= 0.5;
  }
  return sum / 0.9375;
}

// How much of a film is at a place, for a level from 0 (none anywhere) to
// 1 (all over): it comes in patches, from the rim of the port inwards, and
// goes the way it came.
// _level: the film's level; _where: 0 to 1, low where the film comes
// first.
float Cover(float _level, float _where)
{
  return smoothstep(_where - 0.12, _where + 0.12, _level * 1.24 - 0.12);
}

vec3 Blur(vec2 _at, float _radius)
{
  vec3 sum = texture(RT, clamp(_at, 0.0, 1.0)).rgb;
  for (int k = 0; k < 12; ++k)
  {
    vec2 o = kTaps[k] * _radius * vec2(1.0 / aspect, 1.0);
    sum += texture(RT, clamp(_at + o, 0.0, 1.0)).rgb;
  }
  return sum / 13.0;
}

void main()
{
  vec4 m = texture(map, uv);
  float h = m.r;
  float wet = m.g;
  float salt = texture(byteMap, uv).r;
  vec3 scene = texture(RT, uv).rgb;
  if (h < 1e-6 && wet < 1e-3 && salt < 1e-3 && fx[1].x < 1e-3 &&
      fx[1].y < 1e-3)
  {
    fragColor = vec4(scene, 1.0);
    return;
  }

  // A thin film of water: a little blur, a little less contrast.
  vec3 filmed = mix(scene, Blur(uv, 0.004) * 0.92 + 0.04, clamp(wet, 0.0, 1.0));

  // Slope of the water, in image heights per image height.
  float hx1 = texture(map, uv + vec2(texel.x, 0.0)).r;
  float hx0 = texture(map, uv - vec2(texel.x, 0.0)).r;
  float hy1 = texture(map, uv + vec2(0.0, texel.y)).r;
  float hy0 = texture(map, uv - vec2(0.0, texel.y)).r;
  float gx = (hx1 - hx0) / (2.0 * texel.x * aspect);
  float gyDown = (hy1 - hy0) / (2.0 * texel.y);
  vec3 n = normalize(vec3(-gx, gyDown, -1.0));   // outward, camera frame, y up

  vec3 d = normalize(vec3((2.0 * uv.x - 1.0) * tanHalfH,
                          (1.0 - 2.0 * uv.y) * tanHalfH / aspect, -1.0));
  // Into the water at the glass, which is flat, then out of it at the
  // drop's surface: flat water turns no ray, only its curve does.
  vec3 dw = refract(d, vec3(0.0, 0.0, 1.0), 1.0 / kIor);
  vec3 r = refract(dw, -n, kIor);

  // Out of focus: drops on the lens are far nearer than the scene.
  float spread = mix(0.03, 0.004, fx[0].x);
  vec3 seen;
  if (dot(r, r) < 1e-6 || r.z > -1e-4)
  {
    // Total internal reflection at the rim, or a ray that leaves sideways:
    // a dim blurred view.
    seen = Blur(uv, spread) * kTotalReflection;
  }
  else
  {
    vec2 q = vec2(r.x / -r.z / tanHalfH, r.y / -r.z / (tanHalfH / aspect));
    vec2 at = vec2(q.x * 0.5 + 0.5, 0.5 - q.y * 0.5);
    // Beyond the frame the drop shows what the camera does not see: darken
    // a little rather than smear the border.
    float outside = length(max(abs(at - 0.5) - 0.5, 0.0));
    seen = Blur(at, spread) * (1.0 - clamp(outside * 2.0, 0.0, kOutsideDarkening));
    // What reflects at the water's surface goes back into the camera's
    // housing, which is dark: Fresnel, from water to air, by Schlick with
    // the angle on the air side.
    float c = abs(dot(r, n));
    float f0 = pow((kIor - 1.0) / (kIor + 1.0), 2.0);
    float fresnel = f0 + (1.0 - f0) * pow(1.0 - c, 5.0);
    seen *= 1.0 - fresnel;
  }

  float cover = smoothstep(0.0, kDropEdge, h);
  vec3 wetLens = mix(filmed, seen, cover);
  // Salt a dried drop left: crystals that scatter the light, so what is
  // behind them is blurred and washed out towards white.
  if (salt > 1e-3)
  {
    vec3 hazy = Blur(uv, 0.008) * (1.0 - kSaltVeil) + vec3(kSaltVeil);
    wetLens = mix(wetLens, hazy, clamp(salt, 0.0, 1.0) * kSaltCover);
  }
  // The films, each where its patches have reached. In from the rim: 0
  // at the port's edge, 1 at its middle.
  if (fx[1].x >= 1e-3 || fx[1].y >= 1e-3)
  {
    vec2 at = vec2(uv.x * aspect, uv.y);
    float inwards = 1.0 - 2.0 * max(abs(uv.x - 0.5), abs(uv.y - 0.5));
    if (fx[1].y >= 1e-3)
    {
      // Growth on the outside: slime and algae, green-brown, thicker
      // where it is older, which blurs and darkens what is behind it
      float where = 0.55 * Patches(at * 5.0 + fx[1].z * 53.0) + 0.45 * inwards;
      float grown = Cover(fx[1].y, where);
      if (grown > 0.0)
      {
        float thick = grown * (0.6 + 0.4 * Patches(at * 9.0 + fx[1].z * 91.0));
        vec3 behind = Blur(uv, 0.012) * kGrowthTint;
        wetLens = mix(wetLens, mix(behind, kGrowthColour, 0.6 * thick),
                      thick * kGrowthCover);
      }
    }
    if (fx[1].x >= 1e-3)
    {
      // Condensation inside: a mist of droplets too small to see one by
      // one, which scatters the light, so the image goes soft and grey
      float where = 0.5 * Patches(at * 2.5 + fx[1].z * 17.0 + 31.0) +
                    0.5 * inwards;
      float misted = Cover(fx[1].x, where);
      if (misted > 0.0)
      {
        vec3 soft = Blur(uv, 0.03) * (1.0 - kMistVeil) + vec3(kMistVeil);
        wetLens = mix(wetLens, soft, misted * kMistCover);
      }
    }
  }
  fragColor = vec4(wetLens, 1.0);
}
