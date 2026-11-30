// SPDX-License-Identifier: BSL-1.0
#pragma once

#include "a081_eye_origin.h"
#include "math/m_predict.h"
#include "util/u_time.h"

// Body angular and linear velocities are already in tracking-world axes (rad/s and m/s).
// A prediction spans at most two display intervals from the sensor epoch. Once that budget
// has elapsed even the current pose cannot be estimated from this sample.
static inline void
a081_head_at(const struct qiyu_hmd_profile *profile,
             const struct xrt_space_relation *body,
             int64_t sample_ns,
             int64_t now_ns,
             int64_t at_ns,
             int64_t frame_ns,
             struct xrt_space_relation *head)
{
	const int64_t horizon = 2 * frame_ns;
	if (sample_ns <= 0 || sample_ns > now_ns || now_ns - sample_ns > horizon) {
		const struct xrt_space_relation invalid = XRT_SPACE_RELATION_ZERO;
		*head = invalid;
		return;
	}

	struct xrt_space_relation measured = *body;
	if (!(measured.relation_flags & XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT)) {
		measured.relation_flags = (enum xrt_space_relation_flags)(measured.relation_flags & ~XRT_SPACE_RELATION_ANGULAR_VELOCITY_VALID_BIT);
	}
	if (!(measured.relation_flags & XRT_SPACE_RELATION_POSITION_TRACKED_BIT)) {
		measured.relation_flags = (enum xrt_space_relation_flags)(measured.relation_flags & ~XRT_SPACE_RELATION_LINEAR_VELOCITY_VALID_BIT);
	}
	*head = measured;
	const unsigned velocities = XRT_SPACE_RELATION_ANGULAR_VELOCITY_VALID_BIT | XRT_SPACE_RELATION_LINEAR_VELOCITY_VALID_BIT;
	if (at_ns > sample_ns && (measured.relation_flags & velocities)) {
		const int64_t ahead = at_ns - sample_ns;
		m_predict_relation(&measured, time_ns_to_s(ahead < horizon ? ahead : horizon), head);
	}
	a081_eye_center_relation(profile, head);
}
