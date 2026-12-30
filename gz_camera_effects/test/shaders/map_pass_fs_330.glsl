// Copyright (C) 2026 Honu Robotics
//
// Licensed under the Apache License, Version 2.0 (the "License");
//
// The test pass of test/MapPass.cc: the image with the map's first number
// added to each channel.

#version 330

uniform sampler2D RT;
uniform sampler2D map;

in vec2 uv;
out vec4 fragColor;

void main()
{
  vec3 scene = texture(RT, uv).rgb;
  fragColor = vec4(clamp(scene + vec3(texture(map, uv).r), 0.0, 1.0), 1.0);
}
