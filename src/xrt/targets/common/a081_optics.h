// SPDX-License-Identifier: BSL-1.0
// Qiyu stock optical profiles. See devices/<model>/optics-profile.json.
#pragma once

#include "xrt/xrt_device.h"
#include "util/u_distortion_mesh.h"
#include "qiyu_hmd_profile.h"
#include <math.h>

static xrt_result_t
a081_compute_distortion(struct xrt_device *xdev, uint32_t view, float u, float v,
                        struct xrt_uv_triplet *out)
{
	const struct qiyu_hmd_profile *profile = qiyu_profile_for_serial(xdev->serial);
	if (!profile || view >= 2 || !isfinite(u) || !isfinite(v)) {
		return XRT_ERROR_DEVICE_CREATION_FAILED;
	}
	// The caller has already rotated panel coordinates into the upright eye.
	// SXR builds an oversize mesh with position +/-FrustumDisplay/Display,
	// while its base texture coordinates span [0,1]. Evaluate that mesh at
	// the actual panel position, not at its overscan boundary.
	const float x = 2.0f * u - 1.0f;
	const float y = 2.0f * v - 1.0f;
	const float scale_x = profile->frustum_width_mm / 60.1812f;
	const float scale_y = profile->frustum_height_mm / 63.072f;
	// GenerateWarpCoords' samplePoint branch uses width/4 as focal length
	// in pixels, with width=3664 and height=1920 BEFORE panel rotation.
	const float aspect = 1920.0f / 1832.0f;
	const float r2 = x * x + y * y * aspect * aspect;
	const float radial = 1.0f + r2 * (profile->lens_even[0] + r2 * (profile->lens_even[1] + r2 * profile->lens_even[2]));
	const float sx = x * radial / scale_x;
	const float sy = y * radial / scale_y;
	const struct xrt_uv_triplet rgb = {
	    {0.5f + 0.5f * sx * 0.9965f, 0.5f + 0.5f * sy * 0.9965f},
	    {0.5f + 0.5f * sx, 0.5f + 0.5f * sy},
	    {0.5f + 0.5f * sx * 1.0040f, 0.5f + 0.5f * sy * 1.0040f},
	};
	*out = rgb;
	// Keep out-of-image UVs: the compositor must show the black border,
	// rather than stretching the last texel across the lens periphery.
	return XRT_SUCCESS;
}

// Concentrate samples where radial curvature is greatest. In [-1,1] the
// central spacing is 4/3 of a regular grid, and edge spacing is 1/3.
static inline float
a081_mesh_knot(unsigned index, unsigned cells)
{
	float t = 2.0f * (float)index / (float)cells - 1.0f;
	return 0.5f + 0.5f * (t + (t - t * t * t) / 3.0f);
}

static xrt_result_t
a081_setup_optics(struct xrt_device *xdev)
{
	xdev->compute_distortion = a081_compute_distortion;
	xdev->hmd->distortion.models = XRT_DISTORTION_MODEL_COMPUTE;
	// Native-size and oversampled eye images use the same RGB warp.
	enum { cells = 164 };
	float axis[cells + 1];
	for (unsigned i = 0; i <= cells; ++i) {
		axis[i] = a081_mesh_knot(i, cells);
	}
	const struct u_distortion_mesh_grid grid = {cells, axis};
	xrt_result_t result = u_distortion_mesh_fill_in_compute(xdev, &grid);
	if (result == XRT_SUCCESS) {
		xdev->hmd->distortion.preferred = XRT_DISTORTION_MODEL_MESHUV;
	}
	return result;
}
