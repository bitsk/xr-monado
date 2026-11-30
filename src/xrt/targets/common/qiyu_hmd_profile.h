// SPDX-License-Identifier: BSL-1.0
#pragma once

#include <stdlib.h>
#include <string.h>

struct qiyu_hmd_profile
{
	const char *device;
	const char *model;
	const char *serial;
	const char *dt_model;
	unsigned nominal_refresh_hz;
	float frustum_width_mm;
	float frustum_height_mm;
	float frustum_half_width_m;
	float frustum_half_height_m;
	float lens_even[3];
	// Fixed tracker-body to binocular-center translation, expressed in body axes.
	float body_to_eye_m[3];
};

// Model defaults from each OEM system/etc/qvr/svrapi_config.txt; the SXR
// gSensorHeadOffset vector is in metres in head/view axes. Model-specific configuration hashes:
// MIX SHA256 00dfabfd663dfa46a00d78dab2b134be89e23410a28a7f49da34549529151145
// VR700 SHA256 77e29042f0b9d2e441c2f9db6b5d66e5f31492f5eeac99309355b9398f3d01e1
static const struct qiyu_hmd_profile qiyu_a081_profile = {
	"a081", "Qiyu MIX A081", "A081-LINUX-IIO", "A081", 72,
	82.4f, 91.6f, .0609f, .068f, {.218861984f, -.026857263f, .178005457f},
	{-.057022f, .032557f, .068516f}, // MIX svrapi_config gSensorHeadOffset
};

static const struct qiyu_hmd_profile qiyu_vr700_profile = {
	"vr700", "Qiyu DREAM PRO VR700", "VR700-LINUX-IIO", "VR700", 90,
	77.4746528f, 77.4746528f, .0594416876f, .0594416876f,
	{.213878493f, -.015922299f, .152495336f},
	{-.057022f, .032557f, .068516f}, // VR700 svrapi_config gSensorHeadOffset
};

static inline const struct qiyu_hmd_profile *
qiyu_selected_profile(void)
{
	const char *device = getenv("XR_DEVICE");
	if (!device || !strcmp(device, "a081")) return &qiyu_a081_profile;
	if (!strcmp(device, "vr700")) return &qiyu_vr700_profile;
	return NULL;
}

static inline const struct qiyu_hmd_profile *
qiyu_profile_for_serial(const char *serial)
{
	if (!strcmp(serial, qiyu_a081_profile.serial)) return &qiyu_a081_profile;
	if (!strcmp(serial, qiyu_vr700_profile.serial)) return &qiyu_vr700_profile;
	return NULL;
}
