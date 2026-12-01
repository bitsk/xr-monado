// Copyright 2017, James Sarrett.
// Copyright 2017, Bastiaan Olij.
// Copyright 2019, Collabora, Ltd.
// SPDX-License-Identifier: BSL-1.0
// Author: James Sarrett <jsarrett@gmail.com>
// Author: Bastiaan Olij <mux213@gmail.com>
// Author: Lubosz Sarnecki <lubosz.sarnecki@collabora.com>
// Author: Pete Black <pete.black@collabora.com>

#version 450
#extension GL_GOOGLE_include_directive : require
#include "subimage.inc.glsl"


layout (binding = 0) uniform sampler2D tex_sampler;

layout (location = 0)  in vec2 in_ruv;
layout (location = 1)  in vec2 in_guv;
layout (location = 2)  in vec2 in_buv;
layout (location = 3) flat in vec4 in_bounds;
layout (location = 0) out vec4 out_color;


void main()
{
	float r = sample_subimage(tex_sampler, in_ruv, in_bounds, true).x;
	float g = sample_subimage(tex_sampler, in_guv, in_bounds, true).y;
	float b = sample_subimage(tex_sampler, in_buv, in_bounds, true).z;

	out_color = vec4(r, g, b, 1.0);
}
