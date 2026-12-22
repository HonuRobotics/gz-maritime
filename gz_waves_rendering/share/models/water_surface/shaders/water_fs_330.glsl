// Copyright (c) 2016 The UUV Simulator Authors.
// Copyright (C) 2026 Honu Robotics
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Baseline water surface shader. Intentionally simple:
//   - One bump-map octave perturbs the surface normal.
//   - Reflection direction samples a cubemap once (no LOD bias).
//   - "Cheap HDR" boosts bright reflection pixels by their own
//     luminance × hdrMultiplier.
//   - Fresnel approximated as pow(1 - cos θ, fresnelPower).
//   - Water body colour blends between shallow and deep by the same
//     angular factor (more deep at grazing angles — artistic choice).
//
// Visual extras (foam mask, Schlick Fresnel, reflection roughness,
// crest colour modulation, multi-octave normals) live in follow-up
// commits so each can be evaluated independently against this
// baseline.

#version 330

uniform sampler2D bumpMap;
uniform samplerCube cubeMap;
// Wave heightmap grid (η, Dx, Dy, foam). Always bound: the vertex shader
// samples it for the surface displacement. Here in the fragment shader it is
// read only for the foam alpha when foamStrength > 0 (the gerstner path leaves
// foamStrength at 0, so this read is skipped, but the texture stays bound).
uniform sampler2D heightMap;

uniform vec4 deepColor;
uniform vec4 shallowColor;
uniform float fresnelPower;
uniform float hdrMultiplier;
// Reflection roughness in [0, 1]. Adds a LOD bias to the cubemap
// sample so the reflected sky reads as a soft diffuse colour rather
// than a sharp mirror — closer to how real water reflects light.
uniform float roughness;

// FFT tile extent in metres — needed to convert finite-difference
// texel deltas back to world-space derivatives.
uniform float tileSize;
// Foam controls. foamStrength=0 disables the foam path entirely and
// the heightmap sampler is never touched.
uniform float foamStrength;
uniform float foamThreshold;
// When non-zero, the heightmap's alpha channel already holds an analytic
// folding metric (the displacement Jacobian's minimum eigenvalue, 1 = flat,
// < 1 → folding) computed on the CPU. The foam mask then reads it with a
// single sample instead of finite-differencing the displacement.
uniform int useFoamMap;

// The water between an underwater camera and the surface above it, set when
// the renderer draws the world's water (gz_underwater_rendering): the
// attenuation of the surface's light, beta^D (xyz; w is 1 when set, else 0
// and the surface is left as it is); the attenuation of the veil's
// build-up, beta^B; the veil just below the surface, scaled by the daylight
// (xyz; w is the daylight); and the daylight's attenuation with depth, K_d.
uniform vec4 uwAttenuation;
uniform vec4 uwBackscatter;
uniform vec4 uwVeil;
uniform vec4 uwDiffuse;
// The light shafts under the surface, as gz_underwater_rendering draws
// them on everything else and tells them: where the sunlight comes from
// under the water (xyz, unit, z up) and their strength (w, 0 for none);
// the caustic pattern's four phases; and the steps of the march.
uniform vec4 uwShafts;
uniform vec4 uwShaftPhase;
uniform float uwShaftSteps;
// The radius of the port every camera is drawn behind, m, 0 for none
// (gz_underwater_rendering's waterline): the surface nearer the camera
// than this is inside the port, and not drawn.
uniform float uwPortRadius;
// The air the surface is seen through from above (gz_atmosphere, drawn
// when gz_underwater_rendering is in the world, as on everything else):
// the colour far things fade to (rgb, linear) and how fast the air loses
// light, 1/m (a, 0 in clear air); the chance of a rain streak in a cell of
// the streaks' grid, 0 without rain; and the time, s, wrapped to a minute.
uniform vec4 uwAir;
uniform float uwRainChance;
uniform float uwRainTime;
// The sun's glint on the water: towards the sun (xyz, world, unit) and how
// strong (w; 0, the default, for none). From the <sunGlint> parameter and
// the scene's sun.
uniform vec4 sunGlint;

in block
{
  mat3 rotMatrix;
  vec3 eyeVec;
  vec2 bumpCoord;
  vec2 baseXY;
  float shelter;
} inPs;

out vec4 fragColor;

// Tessendorf foam mask. The 2D Jacobian of the chop transform
//   (x, y) → (x + Dx, y + Dy)
// (Dx/Dy already carry the engine-applied choppiness) drops below 1
// in compression zones (where chop is bunching the surface).
// Sustained low J is where foam forms in real ocean —
// we ramp foam in below `foamThreshold` and saturate at full white
// once the Jacobian crosses into negative (folding).
float ComputeFoamMask()
{
  if (foamStrength <= 0.0)
    return 0.0;
  ivec2 texSize = textureSize(heightMap, 0);
  // The texel of a grid point is centred half a texel in, as in the vertex
  // shader.
  vec2 heightUV = fract(inPs.baseXY / tileSize + 0.5 / vec2(texSize));

  // Precomputed analytic folding metric in alpha (Ehukai path): one sample,
  // no finite differencing, resolution-independent. 1 = flat, < 1 → folding.
  if (useFoamMap != 0)
  {
    float J = texture(heightMap, heightUV).a;
    return 1.0 - smoothstep(-foamThreshold, foamThreshold, J);
  }

  // Sample the chop derivatives over a FIXED PHYSICAL stencil
  // (~1 m), not one texel. A per-texel stencil makes the foam mask
  // resolution-dependent: at grid_size=1024 / tile_size=256 the
  // step would be 0.25 m, capturing aggressive high-frequency
  // gradients that drive the Jacobian negative across the entire
  // surface → 100% white foam. A fixed metric step keeps the
  // visual identical across grid resolutions.
  float dStep = max(1.0, tileSize / float(texSize.x));
  vec2 stencil = vec2(dStep / tileSize);  // back into UV space

  vec4 px = texture(heightMap, heightUV + vec2( stencil.x, 0.0));
  vec4 nx = texture(heightMap, heightUV + vec2(-stencil.x, 0.0));
  vec4 py = texture(heightMap, heightUV + vec2(0.0,  stencil.y));
  vec4 ny = texture(heightMap, heightUV + vec2(0.0, -stencil.y));

  float dDxdx = (px.g - nx.g) * 0.5 / dStep;
  float dDydy = (py.b - ny.b) * 0.5 / dStep;
  float dDxdy = (py.g - ny.g) * 0.5 / dStep;
  float dDydx = (px.b - nx.b) * 0.5 / dStep;

  float J = (1.0 + dDxdx) * (1.0 + dDydy) - dDxdy * dDydx;

  // Symmetric smoothstep window centred around J = 0 widens the
  // transition so foam edges don't cut hard.
  return 1.0 - smoothstep(-foamThreshold, foamThreshold, J);
}

// A hash of a cell, in [0, 1): gz_underwater_rendering's uwHash.
float Hash(vec3 _p)
{
  _p = fract(_p * 0.3183099 + vec3(0.11, 0.17, 0.13)) * 17.0;
  return fract(_p.x * _p.y * _p.z * (_p.x + _p.y + _p.z));
}

// Rain between the camera and the surface, as light added to the pixel:
// streaks on three shells around the camera. The same as
// gz_underwater_rendering's uwRainStreaks: keep the two alike.
float RainStreaks(vec3 _dir, float _range, float _chance, float _t)
{
  float az = atan(_dir.y, _dir.x);
  float level = max(length(_dir.xy), 0.05);
  float sum = 0.0;
  float shell = 1.5;
  for (int k = 0; k < 3; ++k)
  {
    if (_range > shell)
    {
      float u = az * shell / 0.04;
      float column = floor(u);
      float v = _dir.z / level * shell / 0.6 + _t * 8.0 / 0.6 +
                Hash(vec3(column, 3.7, shell)) * 31.0;
      float row = floor(v);
      if (Hash(vec3(column, row, shell)) < _chance)
      {
        float across = 1.0 - abs(fract(u) - 0.5) / 0.09;
        float fv = fract(v);
        float along = smoothstep(0.0, 0.15, fv) *
                      (1.0 - smoothstep(0.55, 0.9, fv));
        sum += clamp(across, 0.0, 1.0) * along * 0.7 / (1.0 + float(k));
      }
    }
    shell *= 3.0;
  }
  return sum;
}

// The caustic pattern the waves draw, as gz_underwater_rendering's pieces
// have it (uwCaustic): keep the two alike.
float Caustic(vec2 _p, vec4 _ph)
{
  float a = sin(_p.x * 0.9 + 1.7 * sin(_p.y * 1.3 + _ph.x) + _ph.y);
  float b = sin(_p.y * 1.1 + 1.5 * sin(_p.x * 0.7 - _ph.z) - _ph.w);
  return pow(max(0.0, 1.0 - 0.6 * abs(a + b)), 6.0);
}

// The light shafts between the camera and the surface, as a factor on the
// veil: the caustic pattern where each point's sun ray crossed the surface,
// less its mean (0.2), averaged along the view ray with a weight that falls off
// over 6 m. The same march as gz_underwater_rendering's pieces, of as many
// steps and from the same offsets, and like it an effect for the eye, not
// a radiometric model.
// _E: the unit view ray; _range: to the surface, m; _depth: the camera's
// depth, m; _cam: the camera's world x and y.
float Shafts(vec3 _E, float _range, float _depth, vec2 _cam)
{
  const float kLen = 6.0;
  float steps = max(uwShaftSteps, 1.0);
  float full = 1.0 - exp(-_range / kLen);
  // Each pixel starts its march at its own offset, so the few steps do not
  // band, and at another in each frame, so the grain they leave does not
  // stand still on the image.
  float jit = fract(52.9829189 * fract(dot(gl_FragCoord.xy,
      vec2(0.06711056, 0.00583715))) +
      fract(sin(uwShaftPhase.y * 12.9898) * 43758.5453));
  float acc = 0.0;
  for (float s = 0.0; s < steps; s += 1.0)
  {
    float t = -kLen * log(1.0 - (s + jit) / steps * full);
    float d = max(0.0, _depth - _E.z * t);
    vec2 q = _cam + _E.xy * t + uwShafts.xy * (d / uwShafts.z);
    acc += (Caustic(q * 1.3, uwShaftPhase) - 0.2) * exp(-uwDiffuse.g * d);
  }
  float toSun = max(0.0, dot(_E, uwShafts.xyz));
  return acc / steps * full * 2.0 * uwShafts.w *
         (0.6 + 2.4 * toSun * toSun * toSun);
}

// The surface seen from below. Within Snell's window, a cone of half-angle
// asin(1 / n) = 48.6 degrees about the vertical, the sky shows through,
// refracted and weighted by the transmission (1 - Schlick's reflectance);
// outside it the surface is a mirror of the water below (total internal
// reflection), drawn as the deep water colour.
const float kWaterIndex = 1.333;
vec4 FromBelow(vec3 _E, vec3 _N)
{
  // With the water drawn, what the mirror shows is the water itself: its
  // veil; and the sky is as bright as the daylight.
  bool fade = uwAttenuation.w > 0.5;
  vec4 below = vec4(fade ? uwVeil.rgb : deepColor.rgb, 1.0);
  // _E climbs to the surface; the normal facing the camera points down.
  vec3 T = refract(_E, -_N, kWaterIndex);
  if (dot(T, T) < 1e-6)
    return below;  // total internal reflection
  vec3 S = vec3(T.x, T.y, -T.z);  // gz-rendering cubemap Z flip
  vec4 sky = texture(cubeMap, S, roughness * 8.0);
  sky.rgb *= (sky.r + sky.g + sky.b) * hdrMultiplier;
  if (fade)
    sky.rgb *= uwVeil.w;
  float cosAir = abs(T.z);
  float r0 = pow((kWaterIndex - 1.0) / (kWaterIndex + 1.0), 2.0);
  float transmission = 1.0 - (r0 + (1.0 - r0) * pow(1.0 - cosAir, 5.0));
  return vec4(mix(below.rgb, sky.rgb, transmission), 1.0);
}

void main()
{
  // Inside the port: 0.8 of its radius, so that where the surface drawn
  // and the surface the renderer splits the view by differ a little, what
  // shows along the line is this surface, not what is under it as if in
  // air.
  if (uwPortRadius > 0.0 &&
      dot(inPs.eyeVec, inPs.eyeVec) < 0.64 * uwPortRadius * uwPortRadius)
  {
    discard;
  }
  vec4 bump = texture(bumpMap, inPs.bumpCoord) * 2.0 - 1.0;
  vec3 N = normalize(inPs.rotMatrix * bump.xyz);

  vec3 E = normalize(inPs.eyeVec);
  // Seen from below: the view ray runs along the normal of the triangle
  // drawn here, pointing up out of the water. That triangle's own normal,
  // from how the position changes across the pixel, not the normal
  // interpolated from its corners, which far away, at grazing angles,
  // disagrees with the triangle drawn and would shade parts of a surface
  // seen from above as seen from below. Not "higher than the camera",
  // which a crest above a camera on a boat also is (it faces the camera);
  // and not gl_FrontFacing, which render targets flip against the window:
  // the cross product's sign flips with them too, so it is taken to point
  // up, as a surface that does not fold over does.
  vec3 face = cross(dFdx(inPs.eyeVec), dFdy(inPs.eyeVec));
  if (face.z < 0.0)
    face = -face;
  if (dot(E, face) > 0.0)
  {
    fragColor = FromBelow(E, N);
    if (uwAttenuation.w > 0.5)
    {
      // Seen through the water, by the same model as every other surface
      // (gz_underwater_rendering): the light fades over the range and the
      // veil of the camera's depth builds up, so far away the surface is
      // the colour of the water.
      float range = length(inPs.eyeVec);
      float depth = max(inPs.eyeVec.z, 0.0);
      vec3 veil = uwVeil.rgb * exp(-uwDiffuse.rgb * depth);
      vec3 built = veil * (vec3(1.0) - exp(-uwBackscatter.rgb * range));
      if (uwShafts.w > 0.0)
      {
        built = max(built + veil * Shafts(E, range, depth,
            inPs.baseXY - inPs.eyeVec.xy), vec3(0.0));
      }
      fragColor.rgb = fragColor.rgb * exp(-uwAttenuation.rgb * range) + built;
    }
    return;
  }
  vec3 R = reflect(E, N);
  R = vec3(R.x, R.y, -R.z);  // gz-rendering cubemap Z flip

  // Soft reflection: the LOD bias picks a coarser mip of the
  // cubemap, blurring the sky into a diffuse tint instead of a
  // sharp mirror of clouds.
  float lodBias = roughness * 8.0;
  vec4 envColor = texture(cubeMap, R, lodBias);
  envColor.rgb *= (envColor.r + envColor.g + envColor.b) * hdrMultiplier;

  // What the surface reflects is far away: in fog it is the fog. Taken as
  // 800 m off, about where a horizon seen from a small boat's camera is.
  if (uwAir.a > 0.0)
    envColor.rgb = mix(uwAir.rgb, envColor.rgb, exp(-uwAir.a * 800.0));

  float facing = 1.0 - dot(-E, N);
  float waterEnvRatio = clamp(pow(facing, fresnelPower), 0.0, 1.0);

  vec4 waterColor = mix(shallowColor, deepColor, facing);
  vec4 color = mix(waterColor, envColor, waterEnvRatio);

  // The sun's glint: the sun mirrored in the facets of the surface. A
  // sharp core where a facet throws the sun straight at the camera, far
  // brighter than white, and a soft glow around it; the fine normals break
  // it into sparkles.
  if (sunGlint.w > 0.0)
  {
    float towards = max(dot(reflect(E, N), sunGlint.xyz), 0.0);
    color.rgb += vec3(1.0, 0.96, 0.88) * sunGlint.w *
        (6.0 * pow(towards, 900.0) + 0.25 * pow(towards, 60.0));
  }

  // Foam overlay: blend toward white where the Tessendorf Jacobian
  // identifies a compression zone.
  // Sheltered water breaks less: foam scales with the waves drawn.
  float foam = ComputeFoamMask() * foamStrength * inPs.shelter;
  color.rgb = mix(color.rgb, vec3(1.0), foam);

  // Opaque surface: alpha 1.0 keeps the water out of the transparent
  // render path (no blend state is configured), avoiding depth-sort artifacts.
  vec3 seen = color.xyz;
  // The air between the camera and the surface: fog over the range, and
  // the rain's streaks.
  float range = length(inPs.eyeVec);
  if (uwAir.a > 0.0)
  {
    float clear = exp(-uwAir.a * range);
    seen = seen * clear + uwAir.rgb * (1.0 - clear);
  }
  if (uwRainChance > 0.0)
    seen += uwAir.rgb * (0.2 * RainStreaks(E, range, uwRainChance, uwRainTime));
  fragColor = vec4(seen, 1.0);
}
