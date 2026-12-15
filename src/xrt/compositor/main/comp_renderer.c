// Copyright 2019-2026, Collabora, Ltd.
// Copyright 2024-2026, NVIDIA CORPORATION.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Compositor rendering code.
 * @author Lubosz Sarnecki <lubosz.sarnecki@collabora.com>
 * @author Jakob Bornecrantz <jakob@collabora.com>
 * @author Rylie Pavlik <rylie.pavlik@collabora.com>
 * @author Moshi Turner <moshiturner@protonmail.com>
 * @ingroup comp_main
 */

#include "render/render_interface.h"
#include "xrt/xrt_defines.h"
#include "xrt/xrt_frame.h"
#include "xrt/vultra_direct.h"
#include "comp_direct_density.h"
#include "util/u_wait.h"
#include "xrt/xrt_compositor.h"
#include "xrt/xrt_results.h"

#include "os/os_time.h"

#include "math/m_api.h"
#include "math/m_matrix_2x2.h"
#include "math/m_space.h"

#include "util/u_misc.h"
#include "util/u_trace_marker.h"
#include "util/u_distortion_mesh.h"
#include "util/u_sink.h"
#include "util/u_var.h"
#include "util/u_frame_times_widget.h"
#include "util/u_debug.h"

#include "util/comp_render.h"
#include "util/comp_high_level_render.h"

#include "main/comp_frame.h"
#include "main/comp_mirror_to_debug_gui.h"

#ifdef XRT_FEATURE_WINDOW_PEEK
#include "main/comp_window_peek.h"
#endif

#include "vk/vk_helpers.h"
#include "vk/vk_cmd.h"
#include "vk/vk_image_readback_to_xf_pool.h"
#include "vk/vk_submit_helpers.h"

#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <assert.h>
#include <math.h>
#include <inttypes.h>
#include <errno.h>

DEBUG_GET_ONCE_BOOL_OPTION(a081_frame_timing, "XRT_A081_COMPOSITOR_TIMING", false)
DEBUG_GET_ONCE_NUM_OPTION(direct_latch_tail_us, "XRT_DIRECT_LATCH_TAIL_US", 150)


/*
 *
 * Helper macros for adding semaphores to lists.
 *
 */

#define ADD_WAIT(LIST, SEMAPHORE, STAGE, IS_TIMELINE)                                                                  \
	do {                                                                                                           \
		VkSemaphore _semaphore = SEMAPHORE;                                                                    \
		if (_semaphore != VK_NULL_HANDLE) {                                                                    \
			if (IS_TIMELINE) {                                                                             \
				vk_semaphore_list_wait_add_timeline(&LIST, _semaphore, (uint64_t)frame_id, STAGE);     \
			} else {                                                                                       \
				vk_semaphore_list_wait_add_binary(&LIST, _semaphore, STAGE);                           \
			}                                                                                              \
		}                                                                                                      \
	} while (false)

#define ADD_SIGNAL(LIST, SEMAPHORE, IS_TIMELINE)                                                                       \
	do {                                                                                                           \
		VkSemaphore _semaphore = SEMAPHORE;                                                                    \
		if (_semaphore != VK_NULL_HANDLE) {                                                                    \
			if (IS_TIMELINE) {                                                                             \
				vk_semaphore_list_signal_add_timeline(&LIST, _semaphore, (uint64_t)frame_id);          \
			} else {                                                                                       \
				vk_semaphore_list_signal_add_binary(&LIST, _semaphore);                                \
			}                                                                                              \
		}                                                                                                      \
	} while (false)


/*
 *
 * Private struct(s).
 *
 */

/*!
 * What is the source of the FoV values used for the final image that the
 * compositor produces and is sent to the hardware (or software).
 */
enum comp_target_fov_source
{
	/*!
	 * The FoV values used for the final target is taken from the
	 * distortion information on the @ref xrt_hmd_parts struct.
	 */
	COMP_TARGET_FOV_SOURCE_DISTORTION,

	/*!
	 * The FoV values used for the final target is taken from the
	 * those returned from the device's get_views.
	 */
	COMP_TARGET_FOV_SOURCE_DEVICE_VIEWS,
};

enum render_slot_state { SLOT_FREE, SLOT_SUBMITTED, SLOT_COMPLETE };

struct render_slot
{
	struct render_frame_resources resources;
	struct comp_layer_image_refs inputs;
	struct chl_frame_state frame_state;
	struct render_compute compute;
	struct render_gfx gfx;
	VkFence fence;
	enum render_slot_state state;
	VkResult result;
	int64_t frame_id, submit_ns, complete_ns;
	int64_t direct_wait_entry_ns, direct_wake_target_ns, direct_present_target_ns;
	int64_t direct_timer_target_ns, direct_timer_return_ns, direct_frame_sleep_ns;
	int64_t direct_pose_ready_ns, direct_pose_target_ns, direct_pose_read_ns, direct_pose_wait_ns;
	int64_t direct_latch_wake_ns, direct_latch_deadline_ns;
	uint64_t start_ns, acquired_ns, dispatched_ns, presented_ns, end_ns, reuse_wait_ns, wsi_wait_ns;
	uint32_t depth;
};

/*!
 * Holds associated vulkan objects and state to render with a distortion.
 *
 * @ingroup comp_main
 */
struct comp_renderer
{
#ifdef XRT_OS_LINUX
	//! Timer delivery error measured on this renderer thread.
	int64_t direct_timer_late_ns[64];
	unsigned next_direct_timer_sample;
#endif
	int64_t direct_prepare_budget_ns;
	struct {
		int64_t id, done_ns;
		uint64_t gpu_ns;
		bool valid;
	} direct_retired;
	//! @name Durable members
	//! @brief These don't require the images to be created and don't depend on it.
	//! @{

	//! The compositor we were created by
	struct comp_compositor *c;
	struct comp_settings *settings;

	struct comp_mirror_to_debug_gui mirror_to_debug_gui;

	//! @}

	//! @name Image-dependent members
	//! @{

	//! Index of the current buffer/image
	int32_t acquired_buffer;
	bool acquired_suboptimal;

	struct os_thread_helper completion;
	struct render_slot *slots;
	uint32_t slot_count;
	uint32_t next_slot;
	uint32_t oldest_slot;
	uint32_t outstanding;

	/*!
	 * The render pass used to render to the target, it depends on the
	 * target's format so will be recreated each time the target changes.
	 */
	struct render_gfx_render_pass target_render_pass;
	struct render_gfx_render_pass overwrite_pass;
	struct render_gfx_render_pass controller_pass;
	struct comp_direct_density density;
	struct render_gfx_target_resources *overwrite_targets;

	/*!
	 * Array of "rendering" target resources equal in size to the number of
	 * comp_target images. Each target resources holds all of the resources
	 * needed to render to that target and its views.
	 */
	struct render_gfx_target_resources *rtr_array;

	/*!
	 * The number of renderings/fences we've created: set from comp_target when we use that data.
	 */
	uint32_t buffer_count;

	//! @}
};


/*
 *
 * Functions.
 *
 */

static void
calc_viewport_data(struct comp_renderer *r,
                   struct render_viewport_data out_viewport_data[XRT_MAX_VIEWS],
                   size_t view_count)
{
	struct comp_compositor *c = r->c;

	bool pre_rotate = false;
	if (r->c->target->surface_transform & VK_SURFACE_TRANSFORM_ROTATE_90_BIT_KHR ||
	    r->c->target->surface_transform & VK_SURFACE_TRANSFORM_ROTATE_270_BIT_KHR) {
		COMP_SPEW(c, "Swapping width and height, since we are pre rotating");
		pre_rotate = true;
	}

	int w_i32 = pre_rotate ? r->c->xdev->hmd->screens[0].h_pixels : r->c->xdev->hmd->screens[0].w_pixels;
	int h_i32 = pre_rotate ? r->c->xdev->hmd->screens[0].w_pixels : r->c->xdev->hmd->screens[0].h_pixels;

	float scale_x = (float)r->c->target->width / (float)w_i32;
	float scale_y = (float)r->c->target->height / (float)h_i32;

	for (uint32_t i = 0; i < view_count; ++i) {
		struct xrt_view *v = &r->c->xdev->hmd->views[i];
		if (pre_rotate) {
			out_viewport_data[i] = (struct render_viewport_data){
			    .x = (uint32_t)(v->viewport.y_pixels * scale_x),
			    .y = (uint32_t)(v->viewport.x_pixels * scale_y),
			    .w = (uint32_t)(v->viewport.h_pixels * scale_x),
			    .h = (uint32_t)(v->viewport.w_pixels * scale_y),
			};
		} else {
			out_viewport_data[i] = (struct render_viewport_data){
			    .x = (uint32_t)(v->viewport.x_pixels * scale_x),
			    .y = (uint32_t)(v->viewport.y_pixels * scale_y),
			    .w = (uint32_t)(v->viewport.w_pixels * scale_x),
			    .h = (uint32_t)(v->viewport.h_pixels * scale_y),
			};
		}
	}
}

static void
calc_vertex_rot_data(struct comp_renderer *r, struct xrt_matrix_2x2 out_vertex_rots[XRT_MAX_VIEWS], size_t view_count)
{
	bool pre_rotate = false;
	if (r->c->target->surface_transform & VK_SURFACE_TRANSFORM_ROTATE_90_BIT_KHR ||
	    r->c->target->surface_transform & VK_SURFACE_TRANSFORM_ROTATE_270_BIT_KHR) {
		COMP_SPEW(r->c, "Swapping width and height, since we are pre rotating");
		pre_rotate = true;
	}

	const struct xrt_matrix_2x2 rotation_90_cw = {{
	    .vecs =
	        {
	            {0, 1},
	            {-1, 0},
	        },
	}};

	for (uint32_t i = 0; i < view_count; i++) {
		// Get the view.
		struct xrt_view *v = &r->c->xdev->hmd->views[i];

		// Copy data.
		struct xrt_matrix_2x2 rot = v->rot;

		// Should we rotate.
		if (pre_rotate) {
			m_mat2x2_multiply(&rot, &rotation_90_cw, &rot);
		}

		out_vertex_rots[i] = rot;
	}
}

static XRT_CHECK_RESULT bool
calc_pose_data(struct comp_renderer *r,
               enum comp_target_fov_source fov_source,
               struct xrt_fov out_fovs[XRT_MAX_VIEWS],
               struct xrt_pose out_world_scanout_begin[XRT_MAX_VIEWS],
               struct xrt_pose out_world_scanout_end[XRT_MAX_VIEWS],
               struct xrt_pose out_eye[XRT_MAX_VIEWS],
               uint32_t view_count)
{
	COMP_TRACE_MARKER();

	struct xrt_vec3 default_eye_relation = {
	    0.063000f, /*! @todo get actual ipd_meters */
	    0.0f,
	    0.0f,
	};

	struct xrt_space_relation head_relation[2] = XRT_SPACE_RELATION_ZERO;
	struct xrt_fov xdev_fovs[XRT_MAX_VIEWS] = XRT_STRUCT_INIT;
	struct xrt_pose xdev_poses[2][XRT_MAX_VIEWS] = XRT_STRUCT_INIT;

	// Determine view type based on view count
	enum xrt_view_type view_type = (view_count == 1) ? XRT_VIEW_TYPE_MONO : XRT_VIEW_TYPE_STEREO;

	int64_t scanout_time_ns = 0;
	if (r->c->xdev->supported.compositor_info) {
		struct xrt_device_compositor_mode compositor_mode = {
		    .frame_interval_ns = r->c->frame_interval_ns,
		};
		struct xrt_device_compositor_info device_compositor_info;
		xrt_result_t xret = xrt_device_get_compositor_info( //
		    r->c->xdev,                                     //
		    &compositor_mode,                               //
		    &device_compositor_info);                       //

		if (xret != XRT_SUCCESS) {
			COMP_ERROR(r->c, "xrt_device_get_compositor_info failed: %d", xret);
			return false;
		} else if (device_compositor_info.scanout_direction == XRT_SCANOUT_DIRECTION_TOP_TO_BOTTOM) {
			scanout_time_ns = device_compositor_info.scanout_time_ns;
		} else {
			COMP_SPEW(r->c,
			          "Unable to apply scanout compensation as only DIRECTION_TOP_TO_BOTTOM is supported");
		}
	}

	int64_t begin_timestamp_ns = r->c->frame.rendering.predicted_display_time_ns;
	int64_t end_timestamp_ns = begin_timestamp_ns + scanout_time_ns;

	// Pose at beginning of scanout
	xrt_result_t xret = xrt_device_get_view_poses( //
	    r->c->xdev,                                //
	    &default_eye_relation,                     //
	    begin_timestamp_ns,                        // at_timestamp_ns
	    view_type,                                 //
	    view_count,                                //
	    &head_relation[0],                         // out_head_relation
	    xdev_fovs,                                 // out_fovs
	    xdev_poses[0]);                            //
	if (xret != XRT_SUCCESS) {
		struct u_pp_sink_stack_only sink;
		u_pp_delegate_t dg = u_pp_sink_stack_only_init(&sink);
		u_pp_xrt_result(dg, xret);
		U_LOG_E("xrt_device_get_view_poses failed: %s", sink.buffer);
		return false;
	}

	// Pose at end of scanout
	if (scanout_time_ns != 0) {
		xret = xrt_device_get_view_poses( //
		    r->c->xdev,                   //
		    &default_eye_relation,        //
		    end_timestamp_ns,             // at_timestamp_ns
		    view_type,                    //
		    view_count,                   //
		    &head_relation[1],            // out_head_relation
		    xdev_fovs,                    // out_fovs
		    xdev_poses[1]);               // out_poses
		if (xret != XRT_SUCCESS) {
			struct u_pp_sink_stack_only sink;
			u_pp_delegate_t dg = u_pp_sink_stack_only_init(&sink);
			u_pp_xrt_result(dg, xret);
			U_LOG_E("xrt_device_get_view_poses failed: %s", sink.buffer);
			return false;
		}
	} else {
		for (size_t i = 0; i < XRT_MAX_VIEWS; ++i) {
			xdev_poses[1][i] = xdev_poses[0][i];
		}
		head_relation[1] = head_relation[0];
	}

	struct xrt_fov dist_fov[XRT_MAX_VIEWS] = XRT_STRUCT_INIT;
	for (uint32_t i = 0; i < view_count; i++) {
		dist_fov[i] = r->c->xdev->hmd->distortion.fov[i];
	}

	bool use_xdev = false; // Probably what we want.

	switch (fov_source) {
	case COMP_TARGET_FOV_SOURCE_DISTORTION: use_xdev = false; break;
	case COMP_TARGET_FOV_SOURCE_DEVICE_VIEWS: use_xdev = true; break;
	}

	for (uint32_t i = 0; i < view_count; i++) {
		const struct xrt_fov fov = use_xdev ? xdev_fovs[i] : dist_fov[i];
		const struct xrt_pose eye_pose_scanout_start = xdev_poses[0][i];
		const struct xrt_pose eye_pose_scanout_end = xdev_poses[1][i];

		struct xrt_space_relation result_scanout_start = {0};
		struct xrt_space_relation result_scanout_end = {0};
		struct xrt_relation_chain xrc = {0};

		m_relation_chain_push_pose_if_not_identity(&xrc, &eye_pose_scanout_start);
		m_relation_chain_push_relation(&xrc, &head_relation[0]);
		m_relation_chain_resolve(&xrc, &result_scanout_start);

		xrc = (struct xrt_relation_chain){0};

		m_relation_chain_push_pose_if_not_identity(&xrc, &eye_pose_scanout_end);
		m_relation_chain_push_relation(&xrc, &head_relation[1]);
		m_relation_chain_resolve(&xrc, &result_scanout_end);

		// Results to callers.
		out_fovs[i] = fov;
		out_world_scanout_begin[i] = result_scanout_start.pose;
		out_world_scanout_end[i] = result_scanout_end.pose;
		out_eye[i] = eye_pose_scanout_start;

		// For remote rendering targets.
		r->c->base.frame_params.fovs[i] = fov;
		r->c->base.frame_params.poses[i] = result_scanout_start.pose;
	}
	return true;
}

//! @pre comp_target_has_images(r->c->target)
static bool
renderer_build_rendering_target_resources(struct comp_renderer *r,
                                          struct render_gfx_target_resources *rtr,
                                          uint32_t index)
{
	COMP_TRACE_MARKER();

	struct comp_compositor *c = r->c;

	VkImageView image_view = r->c->target->images[index].view;
	VkExtent2D extent = {r->c->target->width, r->c->target->height};

	return render_gfx_target_resources_init( //
	    rtr,                          //
	    &c->nr,                       //
	    &r->target_render_pass,       //
	    image_view,                   //
	    extent);                      //
}

static void *
wait_submissions(void *ptr)
{
	struct comp_renderer *r = ptr;
	struct vk_bundle *vk = &r->c->base.vk;
	uint32_t next = 0;
	os_thread_helper_lock(&r->completion);
	while (os_thread_helper_is_running_locked(&r->completion)) {
		struct render_slot *slot = &r->slots[next];
		if (slot->state != SLOT_SUBMITTED) {
			os_thread_helper_wait_locked(&r->completion);
			continue;
		}
		os_thread_helper_unlock(&r->completion);
		VkResult ret = vk->vkWaitForFences(vk->device, 1, &slot->fence, VK_TRUE, UINT64_MAX);
		int64_t done_ns = os_monotonic_get_ns();
		if (ret == VK_SUCCESS) {
			comp_target_gpu_complete(r->c->target, slot->frame_id, slot->submit_ns, done_ns);
		} else if (ret != VK_ERROR_DEVICE_LOST) {
			COMP_ERROR(r->c, "Cannot return pending render images: %s", vk_result_string(ret));
			abort();
		}
		if (comp_layer_image_refs_release(&slot->inputs) != XRT_SUCCESS) {
			COMP_ERROR(r->c, "Cannot release frame %" PRIi64 " input images", slot->frame_id);
			ret = VK_ERROR_UNKNOWN;
		}
		os_thread_helper_lock(&r->completion);
		slot->complete_ns = done_ns;
		slot->result = ret;
		slot->state = SLOT_COMPLETE;
		next = (next + 1) % r->slot_count;
		os_thread_helper_signal_locked(&r->completion);
	}
	os_thread_helper_unlock(&r->completion);
	return NULL;
}

static VkResult
retire_slot(struct comp_renderer *r, struct render_slot *slot, uint32_t index)
{
	struct comp_compositor *c = r->c;
	struct vk_bundle *vk = &c->base.vk;
	c->nr.frame = &slot->resources;
	VkResult ret = slot->result;
	bool timing = debug_get_bool_option_a081_frame_timing();
	uint64_t start = 0, end = 0, gpu_ns = 0;
	bool valid = false;
	if (ret == VK_SUCCESS) {
		if (render_resources_get_timestamps(&c->nr, &start, &end)) {
			comp_target_info_gpu(c->target, slot->frame_id, start, end, slot->complete_ns);
			valid = end >= start;
			if (valid) {
				gpu_ns = end - start;
			}
		} else if ((timing || c->direct_atw) && vk->features.timestamp_valid_bits) {
			valid = render_resources_get_duration(&c->nr, &gpu_ns);
		}
		if (c->direct_atw) {
			r->direct_retired.id = slot->frame_id;
			r->direct_retired.done_ns = slot->complete_ns;
			r->direct_retired.gpu_ns = gpu_ns;
			r->direct_retired.valid = valid;
		}
		if (slot->resources.profile_passes) {
			ret = render_log_passes(&c->nr, slot->frame_id, r->settings->use_compute);
		}
		if (timing) {
			fprintf(stderr, "A081_COMP_SLOT frame=%" PRIi64 " slot=%u slots=%u outstanding=%u submit_ns=%" PRIi64
			        " complete_ns=%" PRIi64 " reuse_wait_ns=%" PRIu64 " wsi_wait_ns=%" PRIu64 "\n",
			        slot->frame_id, index, r->slot_count, slot->depth, slot->submit_ns, slot->complete_ns, slot->reuse_wait_ns, slot->wsi_wait_ns);
			if (c->direct_scene) {
				fprintf(stderr, "DIRECT_WAIT frame=%" PRIi64 " before_ns=%" PRIi64 " requested_ns=%" PRIi64
				                " actual_ns=%" PRIi64 " desired_ns=%" PRIi64
				                " timer_entry_ns=%" PRIu64 " timer_target_ns=%" PRIi64 " timer_return_ns=%" PRIi64
				                " frame_sleep_ns=%" PRIi64
				                " pose_ready_ns=%" PRIi64 " pose_target_ns=%" PRIi64 " pose_read_ns=%" PRIi64
				                " direct_pose_wait_ns=%" PRIi64 " overshoot_ns=%" PRIi64
				                " sleep_overshoot_ns=%" PRIi64 " tail_spin_ns=%" PRIi64 "\n",
				        slot->frame_id, slot->direct_wait_entry_ns, slot->direct_wake_target_ns,
				        slot->direct_timer_return_ns, slot->direct_present_target_ns, slot->acquired_ns,
				        slot->direct_timer_target_ns, slot->direct_timer_return_ns, slot->direct_frame_sleep_ns,
				        slot->direct_pose_ready_ns,
				        slot->direct_pose_target_ns, slot->direct_pose_read_ns, slot->direct_pose_wait_ns,
				        MAX(INT64_C(0), slot->direct_pose_read_ns - slot->direct_pose_target_ns),
				        MAX(INT64_C(0), slot->direct_latch_wake_ns - slot->direct_latch_deadline_ns),
				        slot->direct_pose_read_ns - MAX(slot->direct_pose_ready_ns, slot->direct_latch_wake_ns));
			}
			fprintf(stderr, "A081_COMP_TIMING frame=%" PRIi64 " mono_start_ns=%" PRIu64
			        " acquire_update_ns=%" PRIu64 " dispatch_ns=%" PRIu64 " present_call_ns=%" PRIu64
			        " frame_fence_ns=%" PRIu64 " finish_query_ns=%" PRIu64 " wait_present_ns=0 total_ns=%" PRIu64
			        " gpu_duration_valid=%u gpu_duration_ns=%" PRIu64 " compute=%u calibrated=%u present_wait_supported=%u\n",
			        slot->frame_id, slot->start_ns, slot->acquired_ns - slot->start_ns - slot->reuse_wait_ns,
			        slot->dispatched_ns - slot->acquired_ns, slot->presented_ns - slot->dispatched_ns,
			        slot->reuse_wait_ns, slot->end_ns - slot->presented_ns, slot->end_ns - slot->start_ns,
			        (unsigned)valid, gpu_ns, (unsigned)r->settings->use_compute,
			        (unsigned)vk->has_EXT_calibrated_timestamps, (unsigned)c->target->wait_for_present_supported);
		}
	}
	if (!c->direct_scene) {
		chl_frame_state_fini(&slot->frame_state);
		VkResult reset = r->settings->use_compute ? render_compute_fini(&slot->compute) : render_gfx_fini(&slot->gfx);
		if (ret == VK_SUCCESS) ret = reset;
	}
	os_thread_helper_lock(&r->completion);
	slot->state = SLOT_FREE;
	os_thread_helper_unlock(&r->completion);
	r->oldest_slot = (index + 1) % r->slot_count;
	r->outstanding--;
	c->nr.frame = NULL;
	return ret;
}

static VkResult
retire_frames(struct comp_renderer *r, bool drain, uint64_t *wait_ns)
{
	VkResult first_error = VK_SUCCESS;
	while (r->outstanding) {
		struct render_slot *slot = &r->slots[r->oldest_slot];
		os_thread_helper_lock(&r->completion);
		if (slot->state != SLOT_COMPLETE && !drain && r->outstanding < r->slot_count) {
			os_thread_helper_unlock(&r->completion);
			break;
		}
		if (slot->state != SLOT_COMPLETE) {
			uint64_t start_ns = os_monotonic_get_ns();
			while (slot->state != SLOT_COMPLETE) {
				os_thread_helper_wait_locked(&r->completion);
			}
			if (wait_ns) *wait_ns += os_monotonic_get_ns() - start_ns;
		}
		os_thread_helper_unlock(&r->completion);
		VkResult ret = retire_slot(r, slot, r->oldest_slot);
		if (ret != VK_SUCCESS && first_error == VK_SUCCESS) first_error = ret;
	}
	return first_error;
}

/*!
 * @pre comp_target_has_images(r->c->target)
 * Update r->buffer_count before calling.
 */
static VkResult
renderer_create_renderings_and_fences(struct comp_renderer *r)
{
	assert(r->slots == NULL);
	if (r->buffer_count == 0) {
		return VK_ERROR_INITIALIZATION_FAILED;
	}

	COMP_DEBUG(r->c, "Allocating %d Command Buffers.", r->buffer_count);

	struct vk_bundle *vk = &r->c->base.vk;

	bool use_compute = r->settings->use_compute;
	if (!use_compute) {
		r->rtr_array = U_TYPED_ARRAY_CALLOC(struct render_gfx_target_resources, r->buffer_count);
		if (!r->rtr_array) return VK_ERROR_OUT_OF_HOST_MEMORY;

		if (r->c->direct_scene) {
			r->target_render_pass.r = &r->c->nr;
			r->target_render_pass.direct_depth = true;
			struct xrt_hmd_parts *hmd = r->c->xdev->hmd;
			if (hmd->distortion.mesh.stride != 8 * sizeof(float) || hmd->distortion.mesh.uv_channels_count != 3 ||
			    !hmd->distortion.mesh.vertices || !hmd->distortion.mesh.indices)
				return VK_ERROR_FORMAT_NOT_SUPPORTED;
			struct vultra_direct_gpu geometry;
			comp_direct_gpu(r, &geometry);
			VkResult ret = comp_direct_density_init(&r->density, &r->c->nr, &geometry, r->c->direct_ffr);
			VK_CHK_AND_RET(ret, "direct fixed foveation map");
			bool density = r->density.view != VK_NULL_HANDLE;
			r->target_render_pass.density_view = r->overwrite_pass.density_view = r->density.view;
			ret = render_gfx_create_render_pass(vk, r->c->target->format, VK_ATTACHMENT_LOAD_OP_CLEAR,
			                                             r->c->target->final_layout, true, density, &r->target_render_pass.render_pass);
			VK_CHK_AND_RET(ret, "direct panel render pass");
			r->overwrite_pass.r = &r->c->nr;
			ret = render_gfx_create_render_pass(vk, r->c->target->format, VK_ATTACHMENT_LOAD_OP_DONT_CARE,
			                                    r->c->target->final_layout, false, density, &r->overwrite_pass.render_pass);
			VK_CHK_AND_RET(ret, "direct panel overwrite pass");
			r->controller_pass.r = &r->c->nr;
			ret = render_gfx_create_render_pass(vk, r->c->target->format, VK_ATTACHMENT_LOAD_OP_LOAD,
			                                    r->c->target->final_layout, true, false, &r->controller_pass.render_pass);
			VK_CHK_AND_RET(ret, "direct late controller overlay");
			r->target_render_pass.overlay_pass = r->controller_pass.render_pass;
			r->overwrite_targets = U_TYPED_ARRAY_CALLOC(struct render_gfx_target_resources, r->buffer_count);
			if (!r->overwrite_targets) return VK_ERROR_OUT_OF_HOST_MEMORY;
		} else if (!render_gfx_render_pass_init(&r->target_render_pass, &r->c->nr, r->c->target->format,
		                                        VK_ATTACHMENT_LOAD_OP_CLEAR, r->c->target->final_layout)) {
			return VK_ERROR_INITIALIZATION_FAILED;
		}

		for (uint32_t i = 0; i < r->buffer_count; ++i) {
			if (r->overwrite_targets &&
			    !render_gfx_target_resources_init(&r->overwrite_targets[i], &r->c->nr, &r->overwrite_pass,
			                                      r->c->target->images[i].view,
			                                      (VkExtent2D){r->c->target->width, r->c->target->height})) {
				return VK_ERROR_INITIALIZATION_FAILED;
			}
			if (!renderer_build_rendering_target_resources(r, &r->rtr_array[i], i)) {
				return VK_ERROR_INITIALIZATION_FAILED;
			}
		}
	}

	// Scratch has one image per view and slot. A larger WSI chain can still expose all of its images.
	r->slot_count = MIN(r->buffer_count, r->c->direct_scene ? 2u : COMP_SCRATCH_NUM_IMAGES);
	r->slots = U_TYPED_ARRAY_CALLOC(struct render_slot, r->slot_count);
	if (!r->slots) return VK_ERROR_OUT_OF_HOST_MEMORY;
	for (uint32_t i = 0; i < r->slot_count; i++) {
		struct render_slot *slot = &r->slots[i];
		VkFenceCreateInfo info = {.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
		VkResult ret = vk->vkCreateFence(vk->device, &info, NULL, &slot->fence);
		VK_CHK_AND_RET(ret, "vkCreateFence");
		ret = render_frame_commands_init(&r->c->nr, &slot->resources);
		VK_CHK_AND_RET(ret, "render_frame_commands_init");
		if (r->c->direct_scene) continue;
		ret = render_frame_resources_init(&r->c->nr, &slot->resources, use_compute);
		VK_CHK_AND_RET(ret, "render_frame_resources_init");
	}
	if (os_thread_helper_init(&r->completion) != 0 ||
	    os_thread_helper_start(&r->completion, wait_submissions, r) != 0) {
		return VK_ERROR_INITIALIZATION_FAILED;
	}
	return VK_SUCCESS;
}

static VkResult
renderer_close_renderings_and_fences(struct comp_renderer *r)
{
	struct vk_bundle *vk = &r->c->base.vk;
	VkResult result = retire_frames(r, true, NULL);
	if (r->completion.initialized) os_thread_helper_destroy(&r->completion);
	// Renderings
	if (r->buffer_count > 0 && r->rtr_array != NULL) {
		for (uint32_t i = 0; i < r->buffer_count; i++) {
			if (r->rtr_array[i].framebuffer) {
				render_gfx_target_resources_fini(&r->rtr_array[i]);
			}
		}

		if (r->overwrite_targets) {
			for (uint32_t i = 0; i < r->buffer_count; ++i) {
				if (r->overwrite_targets[i].framebuffer) render_gfx_target_resources_fini(&r->overwrite_targets[i]);
			}
			free(r->overwrite_targets);
			r->overwrite_targets = NULL;
		}
		if (r->controller_pass.render_pass) render_gfx_render_pass_fini(&r->controller_pass);
		if (r->overwrite_pass.render_pass) render_gfx_render_pass_fini(&r->overwrite_pass);

		// Close the render pass used for rendering to the target.
		if (r->target_render_pass.render_pass) {
			render_gfx_render_pass_fini(&r->target_render_pass);
		}

		comp_direct_density_fini(&r->density, vk);
		free(r->rtr_array);
		r->rtr_array = NULL;
	}

	for (uint32_t i = 0; r->slots && i < r->slot_count; i++) {
		render_frame_resources_fini(&r->c->nr, &r->slots[i].resources);
		vk->vkDestroyFence(vk->device, r->slots[i].fence, NULL);
	}
	free(r->slots);
	r->slots = NULL;
	r->slot_count = 0;
	r->next_slot = r->oldest_slot = 0;
	r->buffer_count = 0;
	r->acquired_buffer = -1;
	return result;
}

/*!
 * @brief Ensure that target images and renderings are created, if possible.
 *
 * @param r Self pointer
 * @param force_recreate If true, will tear down and re-create images and renderings, e.g. for a resize
 *
 * @returns true if images and renderings are ready and created.
 *
 * @private @memberof comp_renderer
 * @ingroup comp_main
 */
static bool
renderer_ensure_images_and_renderings(struct comp_renderer *r, bool force_recreate)
{
	struct comp_compositor *c = r->c;
	struct comp_target *target = c->target;

	if (!comp_target_check_ready(target)) {
		// Not ready, so can't render anything.
		return false;
	}

	// We will create images if we don't have any images or if we were told to recreate them.
	bool create = force_recreate || !comp_target_has_images(target) || (r->buffer_count == 0);
	if (!create) {
		return true;
	}

	COMP_DEBUG(c, "Creating images and renderings (force_recreate: %s).", force_recreate ? "true" : "false");


	// Make we sure we destroy all dependent things before creating new images.
	if (renderer_close_renderings_and_fences(r) != VK_SUCCESS) return false;

	VkImageUsageFlags image_usage = 0;
	if (r->settings->use_compute) {
		image_usage |= VK_IMAGE_USAGE_STORAGE_BIT;
	} else {
		image_usage |= VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT;
	}

	if (c->peek || c->direct_atw) {
		image_usage |= VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
	}

	struct comp_target_create_images_info info = {
	    .extent =
	        {
	            .width = r->c->settings.preferred.width,
	            .height = r->c->settings.preferred.height,
	        },
	    .image_usage = image_usage,
	    .color_space = r->settings->color_space,
	    .present_mode = r->settings->present_mode,
	};

	static_assert(ARRAY_SIZE(info.formats) == ARRAY_SIZE(r->c->settings.formats), "Miss-match format array sizes");
	for (uint32_t i = 0; i < r->c->settings.format_count; i++) {
		info.formats[info.format_count++] = r->c->settings.formats[i];
	}

	VkResult ret = comp_target_create_images(target, &info, r->c->base.vk.main_queue);
	if (ret != VK_SUCCESS) {
		COMP_ERROR(c, "comp_target_create_images: %s", vk_result_string(ret));
		return false;
	}

	bool pre_rotate = false;
	if (target->surface_transform & VK_SURFACE_TRANSFORM_ROTATE_90_BIT_KHR ||
	    target->surface_transform & VK_SURFACE_TRANSFORM_ROTATE_270_BIT_KHR) {
		pre_rotate = true;
	}

	if (r->settings->use_compute &&
	    !render_distortion_images_ensure(&c->nr, &c->base.vk, c->xdev, pre_rotate))
		return false;

	r->buffer_count = r->c->target->image_count;

	ret = renderer_create_renderings_and_fences(r);
	if (ret != VK_SUCCESS) {
		COMP_ERROR(c, "Cannot create compositor frame slots: %s", vk_result_string(ret));
		renderer_close_renderings_and_fences(r);
		return false;
	}

	assert(r->buffer_count != 0);

	return true;
}

//! Create renderer and initialize non-image-dependent members
static bool
renderer_init(struct comp_renderer *r, struct comp_compositor *c, VkExtent2D scratch_extent)
{
	COMP_TRACE_MARKER();

	r->c = c;
	r->settings = &c->settings;

	r->acquired_buffer = -1;
	r->rtr_array = NULL;

	if (c->direct_scene) return true;

	// Setup the scratch images.
	bool bret = chl_scratch_ensure( //
	    &c->scratch,                // scratch
	    &c->nr,                     // struct render_resources
	    c->nr.view_count,           // view_count
	    scratch_extent,             // extent
	    r->settings->use_compute);  // use_compute
	if (!bret) {
		COMP_ERROR(c, "chl_scratch_ensure: false");
		return false;
	}

	struct vk_bundle *vk = &r->c->base.vk;

	VkResult ret = comp_mirror_init( //
	    &r->mirror_to_debug_gui,     //
	    vk,                          //
	    &c->shaders,                 //
	    scratch_extent);             //
	if (ret != VK_SUCCESS) {
		COMP_ERROR(c, "comp_mirror_init: %s", vk_result_string(ret));
		return false;
	}
	return true;
}

static XRT_CHECK_RESULT VkResult
renderer_submit_queue(struct comp_renderer *r, VkCommandBuffer cmd, VkPipelineStageFlags pipeline_stage_flag,
                      uint32_t acquire_count, const VkSemaphore *acquires, uint32_t release_count, const VkSemaphore *releases)
{
	COMP_TRACE_MARKER();

	struct vk_bundle *vk = &r->c->base.vk;
	int64_t frame_id = r->c->frame.rendering.id;
	VkResult ret;

	struct render_slot *slot = &r->slots[r->next_slot];
	assert(frame_id >= 0);



	assert(r->acquired_buffer >= 0);
	ret = vk->vkResetFences(vk->device, 1, &slot->fence);
	VK_CHK_AND_RET(ret, "vkResetFences");


	/*
	 * Semaphore and queue submit info setup.
	 */

	struct comp_target *ct = r->c->target;
	struct vk_semaphore_list_wait wait_sems = XRT_STRUCT_INIT;
	struct vk_semaphore_list_signal signal_sems = XRT_STRUCT_INIT;
	struct vk_submit_info_builder builder = XRT_STRUCT_INIT;

	// Add wait semaphore (present_complete from target).
	ADD_WAIT(wait_sems, ct->semaphores.present_complete, pipeline_stage_flag, false);

	// Add signal semaphore (render_complete to target).
	ADD_SIGNAL(signal_sems, ct->semaphores.render_complete, ct->semaphores.render_complete_is_timeline);

	for (uint32_t i = 0; i < acquire_count; i++) {
		vk_semaphore_list_wait_add_binary(&wait_sems, acquires[i], VK_PIPELINE_STAGE_ALL_COMMANDS_BIT);
	}
	for (uint32_t i = 0; i < release_count; i++) {
		vk_semaphore_list_signal_add_binary(&signal_sems, releases[i]);
	}

	// Build the submit info struct, handles all of the semaphores for us.
	vk_submit_info_builder_prepare( //
	    &builder,                   //
	    &wait_sems,                 //
	    &cmd,                       //
	    1,                          //
	    &signal_sems,               //
	    NULL);                      //

	// Everything prepared, now we are submitting.
	if (comp_layer_image_refs_hold(&slot->inputs, &r->c->base.layer_accum) != XRT_SUCCESS) {
		return VK_ERROR_UNKNOWN;
	}
	slot->frame_id = frame_id;
	vk_queue_lock(vk->main_queue);
	slot->submit_ns = os_monotonic_get_ns();
	ret = vk->vkQueueSubmit(vk->main_queue->queue, 1, &builder.submit_info, slot->fence);
	vk_queue_unlock(vk->main_queue);
	// Intentional waiting for a pose and waits on older images do not
	// measure the CPU work needed to prepare and record the next frame.
	comp_target_mark_submit_begin(ct, frame_id, slot->submit_ns,
	                              slot->reuse_wait_ns + slot->wsi_wait_ns + slot->direct_frame_sleep_ns +
	                                  slot->direct_pose_wait_ns);

	// We have now completed the submit, even if we failed.
	comp_target_mark_submit_end(ct, frame_id, os_monotonic_get_ns());

	// Check after marking as submit complete.
	if (ret != VK_SUCCESS) {
		VK_ERROR(vk, "vkQueueSubmit: %s", vk_result_string(ret));
		if (comp_layer_image_refs_release(&slot->inputs) != XRT_SUCCESS) {
			COMP_ERROR(r->c, "Failed to release images after failed submit");
		}
		return ret;
	}
	os_thread_helper_lock(&r->completion);
	r->outstanding++;
	slot->depth = 1;
	for (uint32_t i = 0; i < r->slot_count; i++) {
		if (r->slots[i].state == SLOT_SUBMITTED) slot->depth++;
	}
	slot->state = SLOT_SUBMITTED;
	os_thread_helper_signal_locked(&r->completion);
	os_thread_helper_unlock(&r->completion);

	return ret;
}

static VkResult
renderer_acquire_swapchain_image(struct comp_renderer *r, uint64_t *wait_ns, uint64_t *wsi_wait_ns)
{
	COMP_TRACE_MARKER();

	struct vk_bundle *vk = &r->c->base.vk;
	uint32_t buffer_index = 0;
	VkResult ret;

	assert(r->acquired_buffer < 0);

	if (!renderer_ensure_images_and_renderings(r, false)) {
		return VK_ERROR_INITIALIZATION_FAILED;
	}
	ret = retire_frames(r, false, wait_ns);
	VK_CHK_AND_RET(ret, "retire_frames");
	ret = comp_target_acquire(r->c->target, r->next_slot, &buffer_index, wsi_wait_ns);
	if (ret == VK_ERROR_OUT_OF_DATE_KHR) {
		if (!renderer_ensure_images_and_renderings(r, true)) {
			return VK_ERROR_INITIALIZATION_FAILED;
		}
		ret = comp_target_acquire(r->c->target, r->next_slot, &buffer_index, wsi_wait_ns);
	}
	if (ret != VK_SUCCESS && ret != VK_SUBOPTIMAL_KHR) {
		return ret;
	}
	r->acquired_suboptimal = ret == VK_SUBOPTIMAL_KHR;
	r->acquired_buffer = buffer_index;
	return VK_SUCCESS;
}

static VkResult
renderer_resize(struct comp_renderer *r)
{
	if (!comp_target_check_ready(r->c->target)) {
		// Can't create images right now.
		// Just close any existing renderings.
		return renderer_close_renderings_and_fences(r);
	}
	// Force recreate.
	return renderer_ensure_images_and_renderings(r, true) ? VK_SUCCESS : VK_ERROR_INITIALIZATION_FAILED;
}

static VkResult
renderer_present_swapchain_image(struct comp_renderer *r, uint64_t desired_present_time_ns, uint64_t present_slop_ns)
{
	COMP_TRACE_MARKER();

	VkResult ret;

	assert(!comp_frame_is_invalid_locked(&r->c->frame.rendering));
	uint64_t render_complete_signal_value = (uint64_t)r->c->frame.rendering.id;

	ret = comp_target_present(        //
	    r->c->target,                 //
	    r->c->base.vk.main_queue,     //
	    r->acquired_buffer,           //
	    render_complete_signal_value, //
	    desired_present_time_ns,      //
	    present_slop_ns);             //
	r->acquired_buffer = -1;

	return ret;
}

static void
renderer_fini(struct comp_renderer *r)
{
	struct vk_bundle *vk = &r->c->base.vk;

	// Command buffers
	VkResult ret = renderer_close_renderings_and_fences(r);
	VK_CHK_ONLY_PRINT(ret, "renderer_close_renderings_and_fences");
	if (r->c->direct_scene) return;

	// Do before layer render just in case it holds any references.
	comp_mirror_fini(&r->mirror_to_debug_gui, vk);

	// Do this after the layer renderer.
	chl_scratch_free_resources(&r->c->scratch, &r->c->nr);
}


/*
 *
 * Graphics
 *
 */

/*!
 * @pre render_gfx_init(render, &c->nr)
 */
static XRT_CHECK_RESULT VkResult
dispatch_graphics(struct comp_renderer *r,
                  struct render_gfx *render,
                  struct chl_frame_state *frame_state,
                  enum comp_target_fov_source fov_source)
{
	COMP_TRACE_MARKER();

	struct comp_compositor *c = r->c;
	struct vk_bundle *vk = &c->base.vk;
	VkResult ret;

	// Basics
	const struct comp_layer *layers = c->base.layer_accum.layers;
	uint32_t layer_count = c->base.layer_accum.layer_count;

	// Resources for the distortion render target.
	struct render_gfx_target_resources *rtr = &r->rtr_array[r->acquired_buffer];

	// Viewport information.
	struct render_viewport_data viewport_datas[XRT_MAX_VIEWS];
	calc_viewport_data(r, viewport_datas, render->r->view_count);

	// Vertex rotation information.
	struct xrt_matrix_2x2 vertex_rots[XRT_MAX_VIEWS];
	calc_vertex_rot_data(r, vertex_rots, render->r->view_count);

	// Device view information.
	struct xrt_fov fovs[XRT_MAX_VIEWS];
	struct xrt_pose world_poses_scanout_begin[XRT_MAX_VIEWS];
	struct xrt_pose world_poses_scanout_end[XRT_MAX_VIEWS];
	struct xrt_pose eye_poses[XRT_MAX_VIEWS];
	if (!calc_pose_data(           //
	    r,                         //
	    fov_source,                //
	    fovs,                      //
	    world_poses_scanout_begin, //
	    world_poses_scanout_end,   //
	    eye_poses,                 //
	    render->r->view_count)) {
		return VK_ERROR_INITIALIZATION_FAILED;
	}

	// Does everything.
	bool recorded = chl_frame_state_gfx_default_pipeline( //
	    frame_state,                      //
	    render,                           //
	    layers,                           //
	    layer_count,                      //
	    world_poses_scanout_begin,        //
	    world_poses_scanout_end,          //
	    eye_poses,                        //
	    fovs,                             //
	    rtr,                              //
	    viewport_datas,                   //
	    vertex_rots);                     //

	if (!recorded) {
		return VK_ERROR_INITIALIZATION_FAILED;
	}

	// Everything is ready, submit to the queue.
	ret = renderer_submit_queue(r, render->r->frame->cmd, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT, 0, NULL, 0, NULL);
	VK_CHK_AND_RET(ret, "renderer_submit_queue");

	return ret;
}


/*
 *
 * Compute
 *
 */

/*!
 * @pre render_compute_init(render, &c->nr)
 */
static XRT_CHECK_RESULT VkResult
dispatch_compute(struct comp_renderer *r,
                 struct render_compute *render,
                 struct chl_frame_state *frame_state,
                 enum comp_target_fov_source fov_source)
{
	COMP_TRACE_MARKER();

	struct comp_compositor *c = r->c;
	struct vk_bundle *vk = &c->base.vk;
	VkResult ret;

	// Basics
	const struct comp_layer *layers = c->base.layer_accum.layers;
	uint32_t layer_count = c->base.layer_accum.layer_count;

	// Device view information.
	struct xrt_fov fovs[XRT_MAX_VIEWS];
	struct xrt_pose world_poses_scanout_begin[XRT_MAX_VIEWS];
	struct xrt_pose world_poses_scanout_end[XRT_MAX_VIEWS];
	struct xrt_pose eye_poses[XRT_MAX_VIEWS];
	if (!calc_pose_data(           //
	    r,                         //
	    fov_source,                //
	    fovs,                      //
	    world_poses_scanout_begin, //
	    world_poses_scanout_end,   //
	    eye_poses,                 //
	    render->r->view_count)) {
		return VK_ERROR_INITIALIZATION_FAILED;
	}

	// Target Vulkan resources..
	VkImage target_image = r->c->target->images[r->acquired_buffer].handle;
	VkImageView target_storage_view = r->c->target->images[r->acquired_buffer].view;

	// Target view information.
	struct render_viewport_data target_viewport_datas[XRT_MAX_VIEWS];
	calc_viewport_data(r, target_viewport_datas, render->r->view_count);

	// Does everything.
	bool recorded = chl_frame_state_cs_default_pipeline( //
	    frame_state,                     //
	    render,                          //
	    layers,                          //
	    layer_count,                     //
	    world_poses_scanout_begin,       //
	    world_poses_scanout_end,         //
	    eye_poses,                       //
	    fovs,                            //
	    target_image,                    //
	    target_storage_view,             //
	    target_viewport_datas);          //

	if (!recorded) {
		return VK_ERROR_INITIALIZATION_FAILED;
	}

	// Everything is ready, submit to the queue.
	ret = renderer_submit_queue(r, render->r->frame->cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, 0, NULL, 0, NULL);
	VK_CHK_AND_RET(ret, "renderer_submit_queue");

	return ret;
}


/*
 *
 * Interface functions.
 *
 */

XRT_CHECK_RESULT xrt_result_t
comp_renderer_draw(struct comp_renderer *r)
{
	COMP_TRACE_MARKER();

	struct comp_target *ct = r->c->target;
	struct comp_compositor *c = r->c;
	struct vk_bundle *vk = &c->base.vk;

	// Opt-in observation only: do not change submission, waits or pacing.
	const bool timing = debug_get_bool_option_a081_frame_timing();
	uint64_t start_ns = timing ? os_monotonic_get_ns() : 0;
	uint64_t wait_ns = 0, wsi_wait_ns = 0;

	// Check that we don't have any bad data.
	assert(!comp_frame_is_invalid_locked(&c->frame.waited));
	assert(comp_frame_is_invalid_locked(&c->frame.rendering));

	// Move waited frame to rendering frame, clear waited.
	comp_frame_move_and_clear_locked(&c->frame.rendering, &c->frame.waited);

	// Tell the target we are starting to render, for frame timing.
	comp_target_mark_begin(ct, c->frame.rendering.id, os_monotonic_get_ns());

	// Are we ready to render? No - skip rendering.
	if (!comp_target_check_ready(r->c->target)) {
		// Need to emulate rendering for the timing.
		//! @todo This should be discard.
		comp_target_mark_submit_begin(ct, c->frame.rendering.id, os_monotonic_get_ns(), 0);
		comp_target_mark_submit_end(ct, c->frame.rendering.id, os_monotonic_get_ns());

		// Clear the rendering frame.
		comp_frame_clear_locked(&c->frame.rendering);
		return XRT_SUCCESS;
	}

	comp_target_flush(ct);

	VkResult res = comp_target_update_timings(ct);
	if (res != VK_SUCCESS) {
		VK_ERROR(vk, "Display feedback: %s", vk_result_string(res));
		goto frame_failed;
	}

	if (r->acquired_buffer < 0) {
		VkResult ret = renderer_acquire_swapchain_image(r, &wait_ns, &wsi_wait_ns);
		if (ret != VK_SUCCESS) {
			VK_ERROR(vk, "comp_target_acquire: %s", vk_result_string(ret));
			goto frame_failed;
		}
	}

	res = comp_target_update_timings(ct);
	if (res != VK_SUCCESS) {
		VK_ERROR(vk, "Display feedback: %s", vk_result_string(res));
		goto frame_failed;
	}

	struct render_slot *slot = &r->slots[r->next_slot];
	c->nr.frame = &slot->resources;
	slot->reuse_wait_ns = wait_ns;
	slot->wsi_wait_ns = wsi_wait_ns;
	slot->start_ns = start_ns;
	if (timing) slot->acquired_ns = os_monotonic_get_ns();

	// Hardcoded for now.
	const uint32_t view_count = c->nr.view_count;
	enum comp_target_fov_source fov_source = COMP_TARGET_FOV_SOURCE_DISTORTION;

	bool fast_path = c->base.frame_params.one_projection_layer_fast_path;
	bool do_timewarp = !c->debug.atw_off;

	// Consistency check.
	assert(!fast_path || c->base.layer_accum.layer_count >= 1);

	// For scratch image debugging.
	struct chl_frame_state *frame_state = &slot->frame_state;
	chl_frame_state_init( //
	    frame_state,     //
	    &c->nr,           //
	    view_count,       //
	    do_timewarp,      //
	    fast_path,        //
	    r->next_slot,
	    &c->scratch);     //

	bool use_compute = r->settings->use_compute;
	slot->resources.profile_passes = timing && c->base.vk.features.timestamp_valid_bits > 0;
	slot->resources.pass_count = 0;
	struct render_gfx *render_g = &slot->gfx;
	struct render_compute *render_c = &slot->compute;

	res = VK_SUCCESS;
	if (use_compute) {
		if (!render_compute_init(render_c, &c->nr)) goto frame_failed;
		res = dispatch_compute(r, render_c, frame_state, fov_source);
	} else {
		if (!render_gfx_init(render_g, &c->nr)) goto frame_failed;
		res = dispatch_graphics(r, render_g, frame_state, fov_source);
	}
	if (res != VK_SUCCESS) goto frame_failed;
	if (timing) slot->dispatched_ns = os_monotonic_get_ns();

#ifdef XRT_FEATURE_WINDOW_PEEK
	if (c->peek) {
		switch (comp_window_peek_get_eye(c->peek)) {
		case COMP_WINDOW_PEEK_EYE_LEFT: {
			uint32_t scratch_index = frame_state->scratch_state.views[0].index;
			struct comp_scratch_single_images *view = &c->scratch.views[0].cssi;

			res = comp_window_peek_blit(                 //
			    c->peek,                           //
			    view->images[scratch_index].image, //
			    view->info.width,                  //
			    view->info.height);                //
		} break;
		case COMP_WINDOW_PEEK_EYE_RIGHT: {
			uint32_t scratch_index = frame_state->scratch_state.views[1].index;
			struct comp_scratch_single_images *view = &c->scratch.views[1].cssi;

			res = comp_window_peek_blit(                 //
			    c->peek,                           //
			    view->images[scratch_index].image, //
			    view->info.width,                  //
			    view->info.height);                //
		} break;
		case COMP_WINDOW_PEEK_EYE_BOTH:
			/* TODO: display the undistorted image */
			res = comp_window_peek_blit(c->peek, c->target->images[r->acquired_buffer].handle, c->target->width,
			                      c->target->height);
			break;
		}
	}
#endif

	VkResult present = renderer_present_swapchain_image(r, c->frame.rendering.desired_present_time_ns,
	                                                    c->frame.rendering.present_slop_ns);
	if (timing) slot->presented_ns = os_monotonic_get_ns();

	// Save for timestamps below.
	uint64_t frame_id = c->frame.rendering.id;
	uint64_t predicted_display_time_ns = c->frame.rendering.predicted_display_time_ns;

	// Clear the rendered frame.
	comp_frame_clear_locked(&c->frame.rendering);

	xrt_result_t xret = res == VK_SUCCESS ? XRT_SUCCESS : XRT_ERROR_VULKAN;
	comp_mirror_fixup_ui_state(&r->mirror_to_debug_gui, c);
	if (xret == XRT_SUCCESS && comp_mirror_is_ready_and_active(&r->mirror_to_debug_gui, c, predicted_display_time_ns)) {

		uint32_t scratch_index = frame_state->scratch_state.views[0].index;
		struct comp_scratch_single_images *view = &c->scratch.views[0].cssi;
		struct render_scratch_color_image *rsci = &view->images[scratch_index];
		VkExtent2D extent = {view->info.width, view->info.width};

		// Used for both, want clamp to edge to no bring in black.
		VkSampler clamp_to_edge = c->nr.samplers.clamp_to_edge;

		// Covers the whole view.
		struct xrt_normalized_rect rect = {0, 0, 1.0f, 1.0f};

		xret = comp_mirror_do_blit(    //
		    &r->mirror_to_debug_gui,   //
		    &c->base.vk,               //
		    frame_id,                  //
		    predicted_display_time_ns, //
		    rsci->image,               //
		    rsci->srgb_view,           //
		    clamp_to_edge,             //
		    extent,                    //
		    rect);                     //
	}

	if (timing) slot->end_ns = os_monotonic_get_ns();
	r->next_slot = (r->next_slot + 1) % r->slot_count;
	if (present == VK_ERROR_OUT_OF_DATE_KHR || present == VK_SUBOPTIMAL_KHR ||
	    (present == VK_SUCCESS && r->acquired_suboptimal)) {
		res = renderer_resize(r);
		VK_CHK_WITH_RET(res, "renderer_resize", XRT_ERROR_VULKAN);
	} else if (present != VK_SUCCESS) {
		VK_CHK_WITH_RET(present, "comp_target_present", XRT_ERROR_VULKAN);
	}
	res = comp_target_update_timings(ct);
	VK_CHK_WITH_RET(res, "Display feedback after present", XRT_ERROR_VULKAN);
	return xret;

frame_failed:
	// A failed recording or submit leaves its WSI image acquired. Recreate the
	// render resources and swapchain before trying to acquire another image.
	comp_frame_clear_locked(&c->frame.rendering);
	res = renderer_close_renderings_and_fences(r);
	VK_CHK_ONLY_PRINT(res, "renderer_close_renderings_and_fences");
	return XRT_ERROR_VULKAN;
}

struct comp_renderer *
comp_renderer_create(struct comp_compositor *c, VkExtent2D scratch_extent)
{
	struct comp_renderer *r = U_TYPED_CALLOC(struct comp_renderer);

	if (r == NULL || !renderer_init(r, c, scratch_extent)) {
		free(r);
		return NULL;
	}
	// Ready targets create their pacing state together with their first image set.
	if (comp_target_check_ready(c->target) && !renderer_ensure_images_and_renderings(r, false)) {
		comp_renderer_destroy(&r);
	}
	return r;
}

void
comp_renderer_destroy(struct comp_renderer **ptr_r)
{
	if (ptr_r == NULL) {
		return;
	}

	struct comp_renderer *r = *ptr_r;
	if (r == NULL) {
		return;
	}

	renderer_fini(r);

	free(r);
	*ptr_r = NULL;
}

VkResult
comp_direct_scanout(struct comp_renderer *r, struct vultra_direct_scanout *out)
{
	if (!out || !r->c->direct_atw || r->acquired_buffer < 0) return VK_ERROR_INITIALIZATION_FAILED;
	struct comp_target *ct = r->c->target;
	*out = (struct vultra_direct_scanout){
	    .image = ct->images[r->acquired_buffer].handle,
	    .completed_frame = r->direct_retired.done_ns ? r->direct_retired.id : -1,
	    .completed_ns = r->direct_retired.done_ns,
	    .completed_gpu_ns = r->direct_retired.gpu_ns,
	    .has_gpu_time = r->direct_retired.valid,
	    .vblank_counter = ct->vblank_counter,
	    .has_vblank_counter = ct->has_vblank_counter,
	};
	return VK_SUCCESS;
}

VkFramebuffer
comp_direct_controller_target(struct comp_renderer *r, uint32_t image)
{
	return image < r->buffer_count ? r->rtr_array[image].overlay_framebuffer : VK_NULL_HANDLE;
}

VkRenderPass
comp_direct_controller_pass(struct comp_renderer *r)
{
	return r->controller_pass.render_pass;
}

VkResult
comp_direct_overwrite_target(struct comp_renderer *r, uint32_t image, VkRenderPass *pass, VkFramebuffer *fb)
{
	if (image >= r->buffer_count) return VK_ERROR_INITIALIZATION_FAILED;
	*pass = r->overwrite_pass.render_pass;
	*fb = r->overwrite_targets[image].framebuffer;
	return VK_SUCCESS;
}

uint32_t
comp_direct_ffr_state(struct comp_renderer *r)
{
	return (r->density.available ? 1u : 0u) | (r->density.view ? 2u : 0u);
}

void
comp_direct_gpu(struct comp_renderer *r, struct vultra_direct_gpu *gpu)
{
	struct comp_compositor *c = r->c;
	struct vk_bundle *vk = &c->base.vk;
	struct xrt_hmd_parts *hmd = c->xdev->hmd;
	VkPhysicalDeviceProperties properties;
	vk->vkGetPhysicalDeviceProperties(vk->physical_device, &properties);
	*gpu = (struct vultra_direct_gpu){
	    .instance = vk->instance,
	    .physical_device = vk->physical_device,
	    .device = vk->device,
	    .queue = vk->main_queue->queue,
	    .queue_family = vk->main_queue->family_index,
	    .image_count = r->buffer_count,
	    .slot_count = r->slot_count,
	    .format = c->target->format,
	    .extent = {c->target->width, c->target->height},
	    .render_pass = r->target_render_pass.render_pass,
	    .vertices = hmd->distortion.mesh.vertices,
	    .indices = (const uint32_t *)hmd->distortion.mesh.indices,
	    .vertex_count = hmd->distortion.mesh.vertex_count,
	    .index_count = hmd->distortion.mesh.index_count_total,
	    .anisotropy = vk->features.sampler_anisotropy ? properties.limits.maxSamplerAnisotropy : 1.0f,
	    .external_images = strcmp(c->target_factory->identifier, "vk_display") == 0 ||
	                       strcmp(c->target_factory->identifier, "direct_wayland") == 0,
	    .position_tracking_supported = c->xdev->supported.position_tracking,
	};
	struct render_viewport_data views[XRT_MAX_VIEWS];
	struct xrt_matrix_2x2 rotations[XRT_MAX_VIEWS];
	calc_viewport_data(r, views, 2);
	calc_vertex_rot_data(r, rotations, 2);
	for (uint32_t i = 0; i < 2; ++i) {
		const struct xrt_fov *fov = &hmd->distortion.fov[i];
		gpu->eyes[i] = (struct vultra_direct_eye){
		    .viewport = {views[i].x, views[i].y, views[i].w, views[i].h},
		    .tan_fov = {tanf(fov->angle_left), tanf(fov->angle_right), tanf(fov->angle_up), tanf(fov->angle_down)},
		    .first_index = hmd->distortion.mesh.index_offsets[i],
		    .index_count = hmd->distortion.mesh.index_counts[i],
		};
		memcpy(gpu->eyes[i].rotation, rotations[i].v, sizeof(rotations[i].v));
	}
}

#ifdef XRT_OS_LINUX
static int
direct_sleep_until(int64_t target_ns)
{
	struct timespec deadline;
	os_ns_to_timespec(target_ns, &deadline);
	int error;
	do {
		error = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &deadline, NULL);
	} while (error == EINTR);
	return error;
}

static VkResult
sleep_before_direct_prepare(struct comp_renderer *r, int64_t wake_ns, int64_t entered_ns, int64_t *timer_target, int64_t *timer_return)
{
	// Allow at most one fifth of one physical scan for the thread's measured
	// timer delivery tail. Missed GPU periods do not enlarge that CPU budget.
	int64_t guard = 0;
	for (unsigned i = 0; i < ARRAY_SIZE(r->direct_timer_late_ns); ++i) {
		guard = MAX(guard, r->direct_timer_late_ns[i]);
	}
	*timer_target = wake_ns - guard;
	*timer_return = entered_ns;
	if (*timer_target > entered_ns) {
		int error = direct_sleep_until(*timer_target);
		if (error != 0) {
			COMP_ERROR(r->c, "Direct frame timer: %s", strerror(error));
			return VK_ERROR_INITIALIZATION_FAILED;
		}
		*timer_return = os_monotonic_get_ns();
		r->direct_timer_late_ns[r->next_direct_timer_sample++ % ARRAY_SIZE(r->direct_timer_late_ns)] =
		    MIN(*timer_return - *timer_target, r->c->frame_interval_ns / 5);
	}

	return VK_SUCCESS;
}
#endif

// An Xwayland present can succeed with SUBOPTIMAL even at the native extent.
// The optical window tracks ConfigureNotify and rejects actual size changes.
static bool
optical_window(struct comp_compositor *c)
{
	return c->xdev->hmd->blend_modes[0] == XRT_BLEND_MODE_ADDITIVE &&
	       strcmp(c->target_factory->identifier, "x11") == 0;
}

VkResult
comp_direct_frame_begin(struct comp_renderer *r, struct vultra_direct_frame *out)
{
	struct comp_compositor *c = r->c;
	struct comp_target *ct = c->target;
	if (r->acquired_buffer >= 0) return VK_ERROR_INITIALIZATION_FAILED;
	comp_target_flush(ct);
	if (c->xdev->hmd->blend_modes[0] == XRT_BLEND_MODE_ADDITIVE && !comp_target_check_ready(ct)) {
		return VK_ERROR_OUT_OF_DATE_KHR;
	}
	VkResult ret = comp_target_update_timings(ct);
	if (ret != VK_SUCCESS) return ret;
	int64_t wake, period, desired, slop, predicted;
	comp_target_calc_frame_pacing(ct, &c->frame.rendering.id, &wake, &desired, &slop, &predicted, &period);
	c->frame.rendering.desired_present_time_ns = desired;
	c->frame.rendering.present_slop_ns = slop;
	c->frame.rendering.predicted_display_time_ns = predicted;
	struct render_slot *slot = &r->slots[r->next_slot];
	const bool trace_wait = debug_get_bool_option_a081_frame_timing();
	const int64_t wait_entry = os_monotonic_get_ns();
	comp_target_mark_wake_up(ct, c->frame.rendering.id, wait_entry);
	comp_target_mark_begin(ct, c->frame.rendering.id, wait_entry);

	uint64_t reuse_wait = 0, wsi_wait = 0;
	ret = retire_frames(r, false, &reuse_wait);
	if (ret != VK_SUCCESS) return ret;
	uint32_t image;
	ret = comp_target_acquire(ct, r->next_slot, &image, &wsi_wait);
	if (ret != VK_SUCCESS && ret != VK_SUBOPTIMAL_KHR) return ret;
	r->acquired_buffer = (int32_t)image;
	if (ret != VK_SUCCESS && !optical_window(c)) return ret; // Reopen and rebind the render pass.
	// Start the independent slot and WSI waits as soon as the scan is predicted.
	// If they span our planned wake, their wakeup also suffices for this frame.
	// Otherwise keep the original absolute timer and its measured delivery guard.
	const int64_t acquired = os_monotonic_get_ns();
	int64_t timer_target = wake, timer_return = acquired;
#ifdef XRT_OS_LINUX
	ret = sleep_before_direct_prepare(r, wake, acquired, &timer_target, &timer_return);
	if (ret != VK_SUCCESS) return ret;
#else
	if (wake > acquired) {
		u_wait_until(&c->base.sleeper, wake);
		timer_return = os_monotonic_get_ns();
	}
#endif
	slot->direct_frame_sleep_ns = timer_return - acquired;
	slot->direct_wake_target_ns = wake;
	slot->direct_present_target_ns = desired;
	slot->direct_pose_ready_ns = slot->direct_pose_target_ns = slot->direct_pose_read_ns = 0;
	slot->direct_pose_wait_ns = slot->direct_latch_wake_ns = slot->direct_latch_deadline_ns = 0;
	if (trace_wait) {
		slot->direct_wait_entry_ns = wait_entry;
		slot->direct_timer_target_ns = timer_target;
		slot->direct_timer_return_ns = timer_return;
	}
	slot->start_ns = wait_entry;
	slot->reuse_wait_ns = reuse_wait;
	slot->wsi_wait_ns = wsi_wait;
	slot->acquired_ns = acquired;
	c->nr.frame = &slot->resources;
	slot->gfx.r = &c->nr;
	if (!render_gfx_begin(&slot->gfx)) return VK_ERROR_INITIALIZATION_FAILED;
	*out = (struct vultra_direct_frame){
	    .cmd = slot->resources.cmd,
	    .framebuffer = r->rtr_array[image].framebuffer,
	    .slot = r->next_slot,
	    .image_index = image,
	    .frame_id = c->frame.rendering.id,
	    .predicted_display_ns = c->frame.rendering.predicted_display_time_ns,
	    .display_period_ns = period,
	};
	return VK_SUCCESS;
}

VkResult
comp_direct_prepare_latch(struct comp_renderer *r)
{
	struct render_slot *slot = &r->slots[r->next_slot];
	const int64_t ready = os_monotonic_get_ns();
	const int64_t scan = r->c->frame_interval_ns;
	const int64_t wake = slot->direct_wake_target_ns;
	const int64_t lead = slot->direct_present_target_ns - wake;
	// The planned wake covers an entire frame. The preparation CPU budget
	// has already been spent here. The rest still belongs to GPU and recording.
	int64_t target = lead < scan ? MIN(wake + r->direct_prepare_budget_ns, ready + scan / 5) : ready;
	int64_t prepare = ready - slot->start_ns - (int64_t)(slot->wsi_wait_ns + slot->reuse_wait_ns) -
	                  slot->direct_frame_sleep_ns;
	prepare = MIN(prepare, 2 * scan);
	int64_t previous = r->direct_prepare_budget_ns;
	r->direct_prepare_budget_ns += (prepare - previous) / (prepare > previous ? 2 : 8);

	// Leave a short tail for the final pose latch. Negative or excessively
	// large diagnostic settings cannot turn the whole frame into a spin.
	const int tail_us = debug_get_num_option_direct_latch_tail_us();
	const int64_t deadline = target - 1000 * MIN(500, MAX(0, tail_us));
	int64_t read_ns = os_monotonic_get_ns();
	if (read_ns < deadline) {
#ifdef XRT_OS_LINUX
		int error = direct_sleep_until(deadline);
		if (error != 0) {
			COMP_ERROR(r->c, "Direct pose timer: %s", strerror(error));
			return VK_ERROR_INITIALIZATION_FAILED;
		}
#else
		os_nanosleep(deadline - read_ns);
#endif
		read_ns = os_monotonic_get_ns();
		slot->direct_latch_deadline_ns = deadline;
		slot->direct_latch_wake_ns = read_ns;
	}
	while (read_ns < target) {
		read_ns = os_monotonic_get_ns();
	}
	slot->direct_pose_ready_ns = ready;
	slot->direct_pose_target_ns = target;
	slot->direct_pose_read_ns = read_ns;
	slot->direct_pose_wait_ns = read_ns - ready;
	return VK_SUCCESS;
}

VkResult
comp_direct_frame_present(struct comp_renderer *r, uint32_t acquire_count, const VkSemaphore *acquires,
                          uint32_t release_count, const VkSemaphore *releases)
{
	if (r->acquired_buffer < 0 || acquire_count >= VK_SEMAPHORE_LIST_MAX_COUNT ||
	    release_count >= VK_SEMAPHORE_LIST_MAX_COUNT) return VK_ERROR_INITIALIZATION_FAILED;
	struct comp_compositor *c = r->c;
	struct render_slot *slot = &r->slots[r->next_slot];
	if (!render_gfx_end(&slot->gfx)) return VK_ERROR_INITIALIZATION_FAILED;
	VkResult ret = renderer_submit_queue(r, slot->resources.cmd, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,
	                                    acquire_count, acquires, release_count, releases);
	if (ret != VK_SUCCESS) return ret;
	slot->dispatched_ns = os_monotonic_get_ns();
	ret = renderer_present_swapchain_image(r, c->frame.rendering.desired_present_time_ns,
	                                      c->frame.rendering.present_slop_ns);
	slot->presented_ns = slot->end_ns = os_monotonic_get_ns();
	r->next_slot = (r->next_slot + 1) % r->slot_count;
	comp_frame_clear_locked(&c->frame.rendering);
	if (ret != VK_SUCCESS && !(ret == VK_SUBOPTIMAL_KHR && optical_window(c))) return ret;
	return comp_target_update_timings(c->target);
}

VkResult
comp_direct_frame_drain(struct comp_renderer *r)
{
	return retire_frames(r, true, NULL);
}


void
comp_renderer_add_debug_vars(struct comp_renderer *self)
{
	struct comp_renderer *r = self;

	comp_mirror_add_debug_vars(&r->mirror_to_debug_gui, r->c);
}
