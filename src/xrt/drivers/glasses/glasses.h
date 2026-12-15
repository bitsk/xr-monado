// SPDX-License-Identifier: BSL-1.0
#pragma once

#include "math/m_api.h"
#include "math/m_clock_tracking.h"
#include "math/m_imu_3dof.h"
#include "math/m_relation_history.h"
#include "os/os_time.h"
#include "util/u_device.h"
#include "util/u_distortion_mesh.h"
#include <math.h>

// Device time is converted to the host monotonic domain once, on the reader.
struct glasses_tracking
{
	struct m_imu_3dof fusion;
	struct m_relation_history *history;
	time_duration_ns offset;
};

static inline void
glasses_init(struct glasses_tracking *t)
{
	m_imu_3dof_init(&t->fusion, M_IMU_3DOF_USE_GRAVITY_DUR_20MS);
	m_relation_history_create(&t->history);
}

static inline void
glasses_close(struct glasses_tracking *t)
{
	m_relation_history_destroy(&t->history);
	m_imu_3dof_close(&t->fusion);
}

static inline void
glasses_push(struct glasses_tracking *t, int64_t device_ns, float hz, struct xrt_vec3 accel, struct xrt_vec3 gyro)
{
	if (!math_vec3_validate(&accel) || !math_vec3_validate(&gyro)) return;
	int64_t now = os_monotonic_get_ns();
	if (t->fusion.last.timestamp_ns && now - (int64_t)t->fusion.last.timestamp_ns >= U_TIME_1S_IN_NS) {
		m_relation_history_clear(t->history);
		m_imu_3dof_reset(&t->fusion);
		t->offset = 0;
	}
	int64_t stamp = m_clock_offset_a2b(hz, device_ns, now, &t->offset);
	if (stamp <= (int64_t)t->fusion.last.timestamp_ns) return;
	bool first = t->fusion.state == M_IMU_3DOF_STATE_START;
	m_imu_3dof_update(&t->fusion, stamp, &accel, &gyro);
	if (first || !math_quat_validate_within_1_percent(&t->fusion.rot)) return;
	struct xrt_space_relation sample = {
	    .relation_flags = XRT_SPACE_RELATION_ORIENTATION_VALID_BIT | XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT |
	                      XRT_SPACE_RELATION_ANGULAR_VELOCITY_VALID_BIT,
	    .pose.orientation = t->fusion.rot,
	};
	math_vec3_subtract(&t->fusion.gyro_bias.value, &gyro);
	math_quat_rotate_vec3(&t->fusion.rot, &gyro, &sample.angular_velocity);
	m_relation_history_push(t->history, &sample, stamp);
}

static inline xrt_result_t
glasses_pose(struct glasses_tracking *t, enum xrt_input_name name, int64_t at, struct xrt_space_relation *out)
{
	if (name != XRT_INPUT_GENERIC_HEAD_POSE) return XRT_ERROR_INPUT_UNSUPPORTED;
	*out = (struct xrt_space_relation)XRT_SPACE_RELATION_ZERO;
	struct xrt_space_relation relation;
	int64_t latest;
	if (!m_relation_history_get_latest(t->history, &latest, &relation) ||
	    os_monotonic_get_ns() - latest > 50 * U_TIME_1MS_IN_NS ||
	    at - latest > 50 * U_TIME_1MS_IN_NS ||
	    m_relation_history_get(t->history, at, &relation) == M_RELATION_HISTORY_RESULT_INVALID ||
	    !math_quat_validate_within_1_percent(&relation.pose.orientation)) {
		return XRT_SUCCESS; // No valid or tracked bits during startup or loss.
	}
	*out = relation;
	return XRT_SUCCESS;
}

static inline bool
glasses_display(struct xrt_device *xdev, bool sbs, float diagonal_deg, unsigned refresh_hz)
{
	// Rectilinear 16:9 microdisplays. In mirror mode the bridge duplicates
	// one full-width central view optically. SBS has two distinct viewports.
	float half_tan = tanf(diagonal_deg * (float)M_PI / 360.f) * 16.f / hypotf(16.f, 9.f);
	float hfov = 2.f * atanf(half_tan);
	struct u_device_simple_info info = {
	    .display = {.w_pixels = 3840, .h_pixels = 1080, .w_meters = .128f, .h_meters = .036f},
	    .lens_horizontal_separation_meters = .064f,
	    .lens_vertical_position_meters = .018f,
	    .fov = {hfov, hfov},
	};
	if (!u_device_setup_split_side_by_side(xdev, &info)) return false;
	struct xrt_hmd_parts *hmd = xdev->hmd;
	hmd->blend_modes[0] = XRT_BLEND_MODE_ADDITIVE;
	hmd->screens[0].nominal_frame_interval_ns = U_TIME_1S_IN_NS / refresh_hz;
	if (!sbs) {
		hmd->screens[0].w_pixels = hmd->views[0].viewport.w_pixels;
		hmd->views[1].viewport = hmd->views[0].viewport;
	}
	u_distortion_mesh_set_none(xdev);
	return true;
}
