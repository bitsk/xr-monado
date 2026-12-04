// SPDX-License-Identifier: BSL-1.0
#pragma once
#include "math/m_api.h"
#include <math.h>

// Use the eye centre in raw tracking space for every press. During orientation-only
// tracking, the most recently accepted horizontal position remains authoritative.
static inline bool
direct_home_origin(const struct xrt_space_relation *head, const struct xrt_pose *scene_from_tracking,
                   struct xrt_pose *out)
{
	const unsigned tracked = XRT_SPACE_RELATION_ORIENTATION_VALID_BIT | XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT;
	struct xrt_quat rotation = head->pose.orientation;
	if ((head->relation_flags & tracked) != tracked || !math_quat_validate_within_1_percent(&rotation)) return false;
	math_quat_normalize(&rotation);
	const struct xrt_vec3 forward = {0, 0, -1}, up = XRT_VEC3_UNIT_Y;
	struct xrt_vec3 gaze;
	math_quat_rotate_vec3(&rotation, &forward, &gaze);
	if (gaze.x * gaze.x + gaze.z * gaze.z < 0.0001f) return false;

	struct xrt_pose origin;
	math_pose_invert(scene_from_tracking, &origin);
	math_quat_from_angle_vector(atan2f(-gaze.x, -gaze.z), &up, &origin.orientation);
	if (head->relation_flags & XRT_SPACE_RELATION_POSITION_VALID_BIT) {
		if (!math_vec3_validate(&head->pose.position)) return false;
		origin.position.x = head->pose.position.x;
		origin.position.y = 0;
		origin.position.z = head->pose.position.z;
	}
	*out = origin;
	return true;
}
