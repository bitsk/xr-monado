// SPDX-License-Identifier: BSL-1.0
#pragma once

#include "xrt/xrt_defines.h"
#include "math/m_api.h"
#include "qiyu_hmd_profile.h"

// The SXR SDK applies gSensorHeadOffset after its portrait-to-view conversion,
// before recentering. In the existing android-portrait-v1 XR convention its
// camera-to-world position is p_sdk = p_body + R*h - h. h is already in that
// head/view basis: it must not be portrait-rotated or negated again.
// Preserve the shared raw tracking world used by head, controllers and hands:
// p_eye = p_sdk + h = p_body + R*h. The SDK's constant world-origin shift
// -h must not be applied only to the head while other tracked points stay raw.
// Both model configuration files specify gSensorHeadOffset{X,Y,Z}, in metres.
// Apply this after predicting the body at the native XRT query time. The OpenVR bridge
// instead publishes body state plus DriverFromHead: its runtime applies the
// rigid translation after future prediction, rather than predicting an
// already shifted eye position along a tangent.
static inline void
a081_eye_center_relation(const struct qiyu_hmd_profile *profile, struct xrt_space_relation *relation)
{
	const unsigned pose_valid =
	    XRT_SPACE_RELATION_ORIENTATION_VALID_BIT | XRT_SPACE_RELATION_POSITION_VALID_BIT;
	if ((relation->relation_flags & pose_valid) != pose_valid) return;

	const float *offset = profile->body_to_eye_m;
	const struct xrt_vec3 h = {offset[0], offset[1], offset[2]};
	struct xrt_vec3 arm;
	math_quat_rotate_vec3(&relation->pose.orientation, &h, &arm);
	relation->pose.position.x += arm.x;
	relation->pose.position.y += arm.y;
	relation->pose.position.z += arm.z;

	// Differentiate the same rotating arm in world space. A body-origin
	// linear velocity alone is not the velocity of the center of the eyes.
	if (relation->relation_flags & XRT_SPACE_RELATION_LINEAR_VELOCITY_VALID_BIT) {
		if (relation->relation_flags & XRT_SPACE_RELATION_ANGULAR_VELOCITY_VALID_BIT) {
			const struct xrt_vec3 w = relation->angular_velocity;
			relation->linear_velocity.x += w.y * arm.z - w.z * arm.y;
			relation->linear_velocity.y += w.z * arm.x - w.x * arm.z;
			relation->linear_velocity.z += w.x * arm.y - w.y * arm.x;
		} else {
			const struct xrt_vec3 zero = XRT_VEC3_ZERO;
			relation->linear_velocity = zero;
			relation->relation_flags = (enum xrt_space_relation_flags)(relation->relation_flags & ~XRT_SPACE_RELATION_LINEAR_VELOCITY_VALID_BIT);
		}
	}
}
