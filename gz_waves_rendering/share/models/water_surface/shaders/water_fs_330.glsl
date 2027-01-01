// Copyright (c) 2016 The UUV Simulator Authors.
// Copyright (C) 2026 Honu Robotics
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// The water surface's fragment shader.
//
// Seen from above (FromAbove), a model of what a sea shows, for the eye
// and not for radiometry:
//   - the slopes of the wave field and of the wind's ripples, computed here
//     at every scale a pixel can hold, the rest kept as roughness;
//   - the sky mirrored by those slopes, by Schlick's Fresnel term with the
//     roughness in it (a rough sea does not mirror at grazing angles);
//   - the water's own color, with the sunlight it scatters back through
//     steep crests;
//   - the sun's glitter, with facets that twinkle;
//   - foam where the field folds, whitecaps on its sharpest crests, and
//     the foam they leave behind;
//   - the haze of the air over far water.
//
// Seen from below (FromBelow), Snell's window, and the water between the
// camera and the surface when gz_underwater_rendering draws it.

#version 330

uniform sampler2D bumpMap;
uniform samplerCube cubeMap;
// Wave heightmap grid (η, Dx, Dy, foam). Always bound: the vertex shader
// samples it for the surface displacement. Here in the fragment shader it
// gives the surface seen from above its slopes and height, and the foam and
// the whitecaps their folding metric (not read for the Gerstner engine,
// which has foamStrength and whitecaps at 0).
uniform sampler2D heightMap;

uniform vec4 deepColor;
uniform vec4 shallowColor;
uniform float fresnelPower;
uniform float hdrMultiplier;
// Roughness in [0, 1]. Seen from above it adds to the spread of the slopes
// a pixel cannot show, so the mirrored sky blurs and the glitter widens;
// seen from below it is a LOD bias on the cube map sample.
uniform float roughness;

// FFT tile extent in meters — needed to convert finite-difference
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

// Where the sun stands (xyz, unit, z up) and how bright the day is (w; 0
// for no sun): the scene's first directional light that is on, and its
// diffuse color. sunGlitter is the color of the sun's own mirror image
// (rgb): the light's specular color, which an overcast world turns down.
uniform vec4 sunDir;
uniform vec4 sunGlitter;
// The scene's time, s: the ripples and the gusts drift with it.
uniform float sceneTime;
// The wind ripples: the unit direction the wind blows toward (xy) and the
// root mean square of their slopes (z).
uniform vec4 rippleWind;
// How much of the whitecaps is drawn, 0 to 1: the foam of crests that
// sharpen without folding.
uniform float whitecaps;
// The significant height of the wave field, m.
uniform float waveHeight;
// The color of the daylight the water scatters back.
uniform vec4 scatterColor;
// How far one sees through the air over the sea, m.
const float kVisibility = 9000.0;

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
  // The texel of a grid point is centered half a texel in, as in the vertex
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

  // Symmetric smoothstep window centered around J = 0 widens the
  // transition so foam edges don't cut hard.
  return 1.0 - smoothstep(-foamThreshold, foamThreshold, J);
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

// --- The surface seen from above ------------------------------------------
// What a sea looks like is mostly its slopes: they decide which part of the
// sky each point mirrors, where the sun glitters and how much of the water's
// own color shows. So the slopes are taken here, per fragment, at every
// scale the picture can hold, and what it cannot hold is kept as roughness:
//   - the wave field's own slopes, from the height map;
//   - wind ripples below the field's cells, five octaves from 3 m down to
//     20 cm, as strong as the sea's wind makes them (Cox and Munk);
//   - gusts: patches some hundred meters across where the ripples are
//     stronger or weaker, which also hide the repeat of the wave tile.

float Hash(vec2 _p)
{
  vec3 p3 = fract(vec3(_p.xyx) * 0.1031);
  p3 += dot(p3, p3.yzx + 33.33);
  return fract((p3.x + p3.y) * p3.z);
}

// Value noise in [-1, 1].
float Noise(vec2 _p)
{
  vec2 i = floor(_p);
  vec2 f = fract(_p);
  vec2 u = f * f * (3.0 - 2.0 * f);
  return -1.0 + 2.0 * mix(
      mix(Hash(i), Hash(i + vec2(1.0, 0.0)), u.x),
      mix(Hash(i + vec2(0.0, 1.0)), Hash(i + vec2(1.0, 1.0)), u.x), u.y);
}

// One octave of ripples: a height in [0, 1] with rounded troughs and
// sharper crests, on a lattice that noise bends (after TDM's "Seascape").
float Wavelets(vec2 _uv)
{
  _uv += 1.6 * vec2(Noise(_uv * 0.7), Noise(_uv.yx * 0.7 + 5.3));
  vec2 wv = 1.0 - abs(sin(_uv));
  vec2 swv = abs(cos(_uv));
  wv = mix(wv, swv, wv);
  return 1.0 - pow(wv.x * wv.y, 0.65);
}

// The ripples' slope at _p (world, m), and through _lost the variance of
// the slopes a pixel of _foot meters cannot show.
// _rms: the slope's root mean square over all octaves.
vec2 Ripples(vec2 _p, float _foot, float _rms, out float _lost)
{
  // Across the wind the crests run longer.
  const float kAcross = 0.45;
  vec2 w = rippleWind.xy;
  vec2 uv = vec2(dot(_p, w), dot(_p, vec2(-w.y, w.x)) * kAcross);
  const mat2 kTurn = mat2(1.88, 0.68, -0.68, 1.88);
  const mat2 kCross = mat2(0.906, 0.423, -0.423, 0.906);
  const int kOctaves = 5;
  // The share of the slopes' variance each octave carries. The ripples
  // finer than the last one, down to the capillary waves, carry the rest
  // (kFine): no picture shows them, so they are roughness everywhere.
  const float kShare[5] = float[5](0.13, 0.11, 0.09, 0.06, 0.04);
  const float kFine = 0.57;
  vec2 slope = vec2(0.0);
  _lost = kFine * _rms * _rms;
  float freq = 1.1;     // rad/m: crests some 3 m apart
  float speed = 0.9;    // m/s, of that octave
  for (int i = 0; i < kOctaves; ++i)
  {
    float share = kShare[i] * _rms * _rms;
    float seen = clamp(1.6 - 3.0 * _foot * freq, 0.0, 1.0);
    if (seen > 0.0)
    {
      float e = 0.08 / freq;
      vec2 drift = vec2(sceneTime * speed, 0.0);
      vec2 a = (uv + drift) * freq;
      // The second lattice lies across the first, so neither's rows show.
      vec2 b = (kCross * uv - drift * 0.7 + 17.0) * freq * 1.31;
      float h = Wavelets(a) + Wavelets(b);
      float hx = Wavelets(a + vec2(e * freq, 0.0)) +
                 Wavelets(b + vec2(e * freq, 0.0));
      float hy = Wavelets(a + vec2(0.0, e * freq)) +
                 Wavelets(b + vec2(0.0, e * freq));
      // kUnit: one over the slope's rms of the two lattices, per rad/m.
      const float kUnit = 1.0 / 0.62;
      vec2 d = vec2(hx - h, hy - h) / (e * freq) * kUnit;
      // Back from the stretched lattice to the world.
      vec2 g = d.x * w + d.y * kAcross * vec2(-w.y, w.x);
      slope += g * sqrt(share) * seen;
    }
    _lost += share * (1.0 - seen * seen);
    uv = kTurn * uv * 0.5;
    freq *= 2.0;
    speed *= 0.7;
  }
  return slope;
}

// The GGX distribution of facets of roughness _a about the half vector.
float Lobe(float _NH, float _a)
{
  float d = _NH * _NH * (_a * _a - 1.0) + 1.0;
  return _a * _a / (3.14159265 * d * d);
}

// How much a point of the wave field breaks, 0 to 1: its crest sharp
// (the folding metric, _sample.a) and high on a wave of height _h
// (_sample.r).
float Breaking(vec4 _sample, float _h)
{
  return smoothstep(0.13, 0.26, 1.0 - _sample.a) *
         smoothstep(0.10, 0.45, _sample.r / _h);
}

// The wave field at this fragment: its slope (xy), its height (z) and its
// folding metric (w; 1 flat, less where a crest sharpens).
// _texel: half the width the slope is taken over, m; a cell or more.
vec4 Field(float _texel)
{
  vec2 size = vec2(textureSize(heightMap, 0));
  vec2 uv = fract(inPs.baseXY / tileSize + 0.5 / size);
  vec2 du = vec2(_texel / tileSize, 0.0);
  float s = inPs.shelter;
  vec4 c = texture(heightMap, uv);
  vec4 px = texture(heightMap, uv + du.xy);
  vec4 nx = texture(heightMap, uv - du.xy);
  vec4 py = texture(heightMap, uv + du.yx);
  vec4 ny = texture(heightMap, uv - du.yx);
  // The displaced points either side, as the vertex shader has them.
  vec3 dx = vec3(2.0 * _texel + s * (px.g - nx.g), s * (px.b - nx.b),
                 s * (px.r - nx.r));
  vec3 dy = vec3(s * (py.g - ny.g), 2.0 * _texel + s * (py.b - ny.b),
                 s * (py.r - ny.r));
  vec3 n = cross(dx, dy);
  if (n.z < 0.0)
    n = -n;
  return vec4(-n.xy / max(n.z, 1e-4), s * c.r, mix(1.0, c.a, s));
}

// The sky a direction sees, as the reflection has always had it.
vec3 Sky(vec3 _dir)
{
  vec3 sky = texture(cubeMap, vec3(_dir.x, _dir.y, -_dir.z)).rgb;
  // Darker where the sky is, but never brighter than the sky itself.
  return sky * min((sky.r + sky.g + sky.b) * hdrMultiplier, 1.0);
}

vec3 FromAbove(vec3 _E)
{
  vec3 V = -_E;
  float dist = length(inPs.eyeVec);
  // How much water one pixel covers, m: the scales below it are roughness.
  // A pixel near the horizon is long and thin on the water; the mean of
  // two, nearer the short side, keeps the detail across it without too
  // much shimmer along it.
  float footX = length(dFdx(inPs.baseXY));
  float footY = length(dFdy(inPs.baseXY));
  float foot = pow(min(footX, footY), 0.7) * pow(max(footX, footY), 0.3);
  vec2 p = inPs.baseXY;

  // Gusts: slow, wide patches, drifting down the wind.
  vec2 gp = p - rippleWind.xy * sceneTime * 1.5;
  float gust = 0.5 + 0.35 * Noise(gp / 140.0) +
               0.25 * Noise(gp.yx / 47.0 + 9.0);
  float wind = mix(0.55, 1.2, smoothstep(0.2, 0.8, gust));

  // The wave field's slopes, taken over the width of a pixel where that
  // is wider than a cell: the short waves average out of them and the long
  // ones, which give a rough sea its relief, stay to the distance where a
  // pixel holds a good part of a wave.
  float texel = tileSize / float(textureSize(heightMap, 0).x);
  float seen = smoothstep(16.0, 8.0, foot / texel);
  vec4 field = Field(clamp(foot, texel, 16.0 * texel));
  vec2 slope = field.xy * seen;
  float lost = dot(field.xy, field.xy) * (1.0 - seen);

  // The ripples ride the waves: steeper on a crest, where the long wave
  // gathers them, than in a trough.
  float lift = clamp(0.5 + 0.5 * field.z / max(waveHeight, 0.05), 0.0, 1.5);
  // The higher the sea, the more its troughs are in the lee of its crests:
  // smooth, bright water between dark, rough crests is what shows a rough
  // sea's relief.
  wind *= mix(0.7 + 0.6 * lift, 0.35 + 1.1 * lift,
              clamp(waveHeight / 2.0, 0.0, 1.0));
  float lostRipples;
  slope += Ripples(p, foot, rippleWind.z * wind * inPs.shelter, lostRipples);
  // What the picture cannot hold, as the spread of the slopes.
  // <roughness> adds to it: a surface rougher than its wind makes it.
  float sigma = sqrt(lost + lostRipples + 0.25 * roughness * roughness +
                     0.0002);

  vec3 N = normalize(vec3(-slope, 1.0));
  // A facet turned away from the eye is not seen: what shows instead is
  // the one before it, which at most lies along the view.
  float NV = dot(N, V);
  if (NV < 0.02)
  {
    N = normalize(N + V * (0.02 - NV));
    NV = 0.02;
  }
  // A rough sea never mirrors at grazing angles: its facets turn toward
  // the eye.
  float cosine = sqrt(NV * NV + 0.35 * sigma * sigma);
  float fresnel = 0.02 + 0.98 * pow(1.0 - min(cosine, 1.0), fresnelPower);
  // Seen low over a high sea, a trough does not mirror the sky: the wave
  // behind it stands in the way, and it mirrors that wave's water.
  float low = 1.0 - clamp(V.z, 0.0, 1.0);
  fresnel *= 1.0 - 0.65 * clamp(waveHeight / 2.0, 0.0, 1.0) * low * low *
                   (1.0 - smoothstep(0.1, 0.9, lift)) * seen;

  // The sky mirrored, averaged over the facets within a pixel: more of the
  // sky higher up than a flat mirror would show.
  vec3 side = normalize(cross(vec3(0.0, 0.0, 1.0), V) + vec3(1e-5, 0.0, 0.0));
  vec3 toward = cross(side, vec3(0.0, 0.0, 1.0));
  vec3 sky = vec3(0.0);
  const vec2 kTap[4] = vec2[4](vec2(0.0, -0.6), vec2(0.0, 0.3),
                              vec2(0.9, 0.9), vec2(-0.9, 0.9));
  for (int i = 0; i < 4; ++i)
  {
    vec3 n = normalize(N + sigma * (kTap[i].x * side - kTap[i].y * toward));
    vec3 R = reflect(_E, n);
    R.z = abs(R.z) + 0.02;
    sky += Sky(normalize(R));
  }
  sky *= 0.25;

  // The water's own light: the daylight scattered back out of it, more of
  // it where the eye looks down into a wave's face, and brighter and
  // greener through a crest that stands between the eye and the sun.
  vec3 L = sunDir.xyz;
  float sun = sunDir.w;
  float day = 0.35 + 0.65 * max(L.z, 0.0) * sun;
  // A crest the light gets through: high on a wave, and steep.
  float crest = smoothstep(0.25, 0.75, field.z / max(waveHeight, 0.05)) *
                clamp(4.0 * length(field.xy), 0.0, 1.0) * seen;
  vec3 body = mix(deepColor.rgb, shallowColor.rgb,
                  clamp(0.2 + 0.8 * NV + crest, 0.0, 1.0)) * day;
  if (sun > 0.0)
  {
    // Looking toward the sun, low over the water, through the wave.
    vec3 through = normalize(L * vec3(1.0, 1.0, 0.25) + 0.4 * N);
    float back = pow(clamp(dot(_E, through), 0.0, 1.0), 4.0);
    body += scatterColor.rgb * sun *
            (0.10 * lift + back * (0.25 + 0.75 * lift) + 0.6 * crest);
  }

  vec3 color = mix(body, sky, fresnel);

  // The sun's glitter: a facet shines when it mirrors the sun to the eye.
  // The facets a pixel holds give a soft sheen together; and some, too
  // fine to draw, catch the sun on their own, so the glitter twinkles:
  // every few centimeters of water (more, far away) has a facet out of
  // the lost slopes, anew eight times a second, drawn as a dot.
  if (sun > 0.0 && dot(sunGlitter.rgb, vec3(1.0)) > 0.0)
  {
    vec3 H = normalize(L + V);
    float F = 0.02 + 0.98 * pow(1.0 - max(dot(V, H), 0.0), 5.0);
    float NL = max(dot(N, L), 0.0);
    float norm = F * NL / max(4.0 * NV * max(NL, 0.05), 0.05);

    float a = clamp(0.02 + 0.8 * sigma, 0.02, 0.6);
    float glint = 0.6 * Lobe(max(dot(N, H), 0.0), a);

    float cell = max(exp2(ceil(log2(max(foot * 2.5, 1e-4)))), 0.02);
    vec2 q = p / cell;
    vec2 id = floor(q) + floor(sceneTime * 8.0) * vec2(17.0, 31.0);
    vec3 rnd = vec3(Hash(id), Hash(id + 71.3), Hash(id + 113.7));
    vec2 facet = (rnd.xy - 0.5) * 3.4 * sigma;
    vec3 Ng = normalize(vec3(-(slope + facet), 1.0));
    float dotted = smoothstep(0.45, 0.15,
        length(fract(q) - 0.5 - (rnd.yz - 0.5) * 0.4));
    a = clamp(0.03 + 0.2 * sigma, 0.03, 0.6);
    glint += dotted * Lobe(max(dot(Ng, H), 0.0), a);

    // The picture has no more than white to show the sun with.
    color += sunGlitter.rgb * vec3(1.0, 0.95, 0.85) *
             (1.0 - exp(-glint * norm * 1.5));
  }

  // Foam. Where the field folds (the foam mask), and whitecaps: a field
  // of cells a meter or two wide never folds, but its crests sharpen, and
  // the sharpest of them, high on a wave, are the ones that break. The foam
  // a breaker leaves lies behind it, up the wind, thinning out.
  // Sheltered water breaks less: foam scales with the waves drawn.
  float folded = ComputeFoamMask() * foamStrength * inPs.shelter;
  float cover = folded;
  if (whitecaps > 0.0 && foamStrength > 0.0)
  {
    vec2 size = vec2(textureSize(heightMap, 0));
    vec2 uv = inPs.baseXY / tileSize + 0.5 / size;
    vec2 back = rippleWind.xy / tileSize;
    vec4 wake1 = texture(heightMap, fract(uv + back * 2.5));
    vec4 wake2 = texture(heightMap, fract(uv + back * 6.0));
    float h = max(waveHeight, 0.05);
    // The fragment's own height and metric, as the shelter leaves them.
    float breaking = Breaking(vec4(field.z, 0.0, 0.0, field.w), h) +
                     0.55 * Breaking(wake1, h) + 0.30 * Breaking(wake2, h);
    cover = max(cover, min(breaking, 0.75) * inPs.shelter * whitecaps *
                       min(foamStrength / 0.7, 1.0));
  }
  if (cover > 0.0)
  {
    float lace = 0.5 + 0.28 * Noise(p * 0.9 + sceneTime * 0.08) +
                 0.22 * Noise(p * 3.7 - sceneTime * 0.05) +
                 0.16 * Noise(p * 13.0);
    // Lace where the foam is thin; solid only where the field has folded
    // right through.
    float solid = smoothstep(0.55, 1.0, folded);
    // Under the lace the water is milky with air.
    float alpha = max(max(smoothstep(1.0 - cover, 1.25 - cover, lace),
                          0.6 * cover), solid);
    float lit = (0.6 + 0.4 * max(dot(N, L), 0.0) * sun) * (0.45 + 0.55 * day);
    // Foam folded right through is white, whatever lights it.
    vec3 white = mix(vec3(0.93, 0.96, 1.0) * lit * (0.78 + 0.22 * lace),
                     vec3(1.0), solid);
    color = mix(color, white, alpha);
  }

  // The air between: far water takes the color of the sky at the horizon.
  float haze = 1.0 - exp(-dist / kVisibility);
  if (haze > 0.002)
  {
    // The sky low over the horizon that way, taken wide: a skyline in the
    // cube map is not the color of the air.
    vec2 ahead = normalize(_E.xy + vec2(1e-5, 0.0));
    vec2 across = vec2(-ahead.y, ahead.x);
    vec3 air = 0.25 * (Sky(normalize(vec3(ahead + 0.35 * across, 0.20))) +
                       Sky(normalize(vec3(ahead - 0.35 * across, 0.20))) +
                       Sky(normalize(vec3(ahead + 0.9 * across, 0.30))) +
                       Sky(normalize(vec3(ahead - 0.9 * across, 0.30))));
    color = mix(color, air, haze);
  }
  return color;
}

// The surface seen from below. Within Snell's window, a cone of half-angle
// asin(1 / n) = 48.6 degrees about the vertical, the sky shows through,
// refracted and weighted by the transmission (1 - Schlick's reflectance);
// outside it the surface is a mirror of the water below (total internal
// reflection), drawn as the deep water color.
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
  // Seen from below, the surface keeps the one ripple octave it has had.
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
      // the color of the water.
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
  fragColor = vec4(FromAbove(E), 1.0);
  return;
}
