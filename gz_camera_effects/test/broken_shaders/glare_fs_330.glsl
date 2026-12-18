#version 330
// A fragment shader that does not compile, for the rendered test: it
// declares what a pass's shader does, so only its body is wrong. The pass
// must turn itself off and the camera go on publishing the plain image.
uniform sampler2D RT;
uniform vec4 fx[8];
in vec2 uv;
out vec4 fragColor;
void main()
{
  fragColor = texture(RT, uv) * fx[0].x * this is not glsl;
}
