// SPDX-License-Identifier: BSL-1.0

vec4 subimage_bounds(vec4 rect)
{
	vec2 other = rect.xy + rect.zw;
	return vec4(min(rect.xy, other), max(rect.xy, other));
}

// Reproduce the sampler addressing mode at a packed sub-image's own edge.
vec4 sample_subimage(sampler2D src, vec2 uv, vec4 bounds, bool black_border)
{
	if (bounds == vec4(0, 0, 1, 1)) {
		return texture(src, uv);
	}
	vec2 size = vec2(textureSize(src, 0));
	vec2 first = round(bounds.xy * size) + 0.5;
	vec2 last = round(bounds.zw * size) - 0.5;
	vec2 pos = uv * size;
	vec2 inside = clamp(pos, first, last);
	vec4 color = texture(src, inside / size);
	if (black_border) {
		vec2 weight = max(vec2(0), 1.0 - abs(pos - inside));
		color = mix(vec4(0, 0, 0, 1), color, weight.x * weight.y);
	}
	return color;
}
