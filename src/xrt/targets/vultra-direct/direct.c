// SPDX-License-Identifier: BSL-1.0
#include "xrt/vultra_direct.h"
#include "direct_origin.h"
#include "xrt/xrt_instance.h"
#include "xrt/xrt_system.h"
#include "xrt/xrt_space.h"
#include "b_system.h"
#include "b_space_overseer.h"
#include "server/ipc_server_interface.h"
#include "multi/comp_multi_interface.h"
#include "util/comp_render_helpers.h"
#include <math.h>
#include "main/comp_compositor.h"
#include "main/comp_window.h"
#include "xrt/xrt_config_have.h"
#include "xrt/xrt_config_drivers.h"
#include "os/os_time.h"
#include "vk/vk_cmd_pool.h"
#ifdef XRT_BUILD_DRIVER_A081
#include "../common/qiyu_controller_ray.h"
#include "hands.h"
#include "../common/a081_atw.h"
#endif
#include "math/m_api.h"

#include <stdlib.h>
#include <string.h>

struct vultra_direct
{
	bool kms;
#ifdef XRT_BUILD_DRIVER_A081
	struct optical_reader *hands;
#endif
	bool hold_inputs;
	bool prepared_pose;
	bool replay_clients;
	struct xrt_instance *instance;
	struct xrt_system *system;
	struct xrt_system_devices *devices;
	struct xrt_space_overseer *spaces;
	struct comp_compositor *c;
	VkCommandBuffer recording;
	struct xrt_space_relation latched_head;
	int64_t latched_ns;
	struct xrt_pose scene_from_tracking;
	int64_t sensor_sample_ns;
	uint64_t tracker_packets;
	struct ipc_server *ipc;
	struct xrt_system_compositor *clients;
	struct comp_layer_image_refs frame_images;
	struct vultra_direct_projection projections[XRT_MAX_LAYERS];
	struct comp_multi_direct_layer layers[XRT_MAX_LAYERS];

};

// IMU startup can include a per-unit calibration transfer. Keep the desktop
// visible until the driver actually tracks orientation.
static bool
wait_for_ar_tracking(struct xrt_device *head)
{
	const unsigned required = XRT_SPACE_RELATION_ORIENTATION_VALID_BIT | XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT;
	const int64_t deadline = os_monotonic_get_ns() + 2 * U_TIME_1S_IN_NS;
	while (os_monotonic_get_ns() < deadline) {
		struct xrt_space_relation pose;
		xrt_result_t ret = xrt_device_get_tracked_pose(head, XRT_INPUT_GENERIC_HEAD_POSE, os_monotonic_get_ns(), &pose);
		if (ret != XRT_SUCCESS) {
			U_LOG_E("AR orientation query failed (%d)", ret);
			return false;
		}
		if ((pose.relation_flags & required) == required) return true;
		os_nanosleep(5 * U_TIME_1MS_IN_NS);
	}
	U_LOG_E("No tracked orientation from the glasses within two seconds");
	return false;
}

int32_t
vultra_direct_open(enum vultra_direct_target target, const VkDebugUtilsMessengerCreateInfoEXT *validation,
                   struct vultra_direct **out, struct vultra_direct_gpu *gpu)
{
	bool ar = ((unsigned)target & VULTRA_AR) != 0;
	bool ffr = ((unsigned)target & VULTRA_DISABLE_FFR) == 0;
	bool realtime = ((unsigned)target & VULTRA_REALTIME) != 0;
	target = (enum vultra_direct_target)((unsigned)target & ~(VULTRA_DISABLE_FFR | VULTRA_REALTIME | VULTRA_AR));
	if ((unsigned)target > VULTRA_XCB_ATW || (ar && target >= VULTRA_KMS_ATW)) return VK_ERROR_INITIALIZATION_FAILED;
	struct vultra_direct *d = calloc(1, sizeof(*d));
	if (d == NULL) return VK_ERROR_OUT_OF_HOST_MEMORY;
	d->scene_from_tracking = (struct xrt_pose)XRT_POSE_IDENTITY;
	d->kms = target == VULTRA_KMS || target == VULTRA_KMS_ATW;
#ifdef XRT_BUILD_DRIVER_A081
	const char *hand_socket = getenv("XR_HAND_STATE_SOCKET");
	if (d->kms && !ar && hand_socket && *hand_socket) {
		d->hands = optical_reader_create(hand_socket);
		if (!d->hands) {
			U_LOG_E("Invalid optical hand endpoint or reader allocation failed");
			free(d);
			return VK_ERROR_INITIALIZATION_FAILED;
		}
	}
#endif
	struct xrt_instance_info info = {.app_info.application_name = "Vultra-Direct"};
	int32_t ret = xrt_instance_create(&info, &d->instance);
	if (ret != XRT_SUCCESS) goto fail;
	ret = xrt_instance_create_system(d->instance, &d->system, &d->devices, &d->spaces, NULL);
	if (ret != XRT_SUCCESS) goto fail;
	struct xrt_device *head = d->devices->static_roles.head;
	if (head == NULL) {
		ret = VK_ERROR_INITIALIZATION_FAILED;
		goto fail;
	}
	struct xrt_hmd_parts *hmd = head->hmd;
	bool additive = hmd && hmd->blend_mode_count && hmd->blend_modes[0] == XRT_BLEND_MODE_ADDITIVE;
	if (ar != additive) {
		U_LOG_E("AR targets require optical see-through glasses and an explicit AR session");
		ret = VK_ERROR_INCOMPATIBLE_DISPLAY_KHR;
		goto fail;
	}
	if (ar && d->kms && hmd->views[1].viewport.x_pixels == 0) {
		U_LOG_E("AR DP requires the glasses to be in side-by-side mode before leasing the connector");
		ret = VK_ERROR_INCOMPATIBLE_DISPLAY_KHR;
		goto fail;
	}
	if (ar && !wait_for_ar_tracking(head)) {
		ret = VK_ERROR_INITIALIZATION_FAILED;
		goto fail;
	}
	const char *window = d->kms ? (ar ? "direct_wayland" : "vk_display") : "x11";
	d->c = comp_direct_target_open(head, window, validation, target >= VULTRA_KMS_ATW, ffr, realtime);
	if (d->c == NULL) {
		ret = VK_ERROR_INITIALIZATION_FAILED;
		goto fail;
	}
	if (!d->c->base.vk.features.dual_src_blend) {
		U_LOG_E("Direct scene requires Vulkan dual-source blending");
		ret = VK_ERROR_FEATURE_NOT_PRESENT;
		goto fail;
	}
	if (hmd->distortion.mesh.stride != 8 * sizeof(float) || hmd->distortion.mesh.uv_channels_count != 3 ||
	    hmd->distortion.mesh.index_count_total == 0 || hmd->distortion.mesh.vertex_count == 0) {
		U_LOG_E("Direct scene requires indexed RGB optical mesh geometry");
		ret = VK_ERROR_FORMAT_NOT_SUPPORTED;
		goto fail;
	}
	comp_direct_gpu(d->c->r, gpu);
	*out = d;
	return VK_SUCCESS;
fail:
	vultra_direct_close(d);
	return ret;
}

int32_t
vultra_direct_ar_lease(struct vultra_direct *d, uint32_t *connector, uint32_t *refresh_millihz)
{
#ifdef XRT_HAVE_WAYLAND_DIRECT
	if (d->c->target_factory == &comp_target_factory_direct_wayland) {
		*refresh_millihz = (uint32_t)(1000000000000LL / d->c->frame_interval_ns);
		return comp_window_direct_wayland_lease(d->c->target, connector);
	}
#endif
	return -1;
}

uint32_t
vultra_direct_ffr_state(struct vultra_direct *d)
{
	return comp_direct_ffr_state(d->c->r);
}

VkFramebuffer
vultra_direct_controller_target(struct vultra_direct *d, uint32_t image)
{
	return comp_direct_controller_target(d->c->r, image);
}

VkRenderPass
vultra_direct_controller_pass(struct vultra_direct *d)
{
	return comp_direct_controller_pass(d->c->r);
}

int32_t
vultra_direct_read_controller_actions(struct vultra_direct *d, uint32_t hand, uint32_t bytes, struct vultra_direct_controller_ray *out)
{
	if (!d || !d->kms || hand >= 2 || bytes != sizeof(*out) || !out) return 0;
#ifdef XRT_BUILD_DRIVER_A081
	for (size_t i = 0; i < d->devices->static_xdev_count; ++i) {
		struct xrt_device *dev = d->devices->static_xdevs[i];
		struct qiyu_controller_ray ray;
		if (dev->tracking_origin != d->c->xdev->tracking_origin ||
		    !qiyu_read_physical_ray(dev, hand, &ray)) continue;
		math_pose_transform(&d->scene_from_tracking, &ray.aim, &ray.aim);
		math_pose_transform(&d->scene_from_tracking, &ray.grip, &ray.grip);
		struct xrt_vec3 direction;
		math_quat_rotate_vec3(&d->scene_from_tracking.orientation, &ray.direction, &direction);
		*out = (struct vultra_direct_controller_ray){
		    .received_ns = ray.received_ns, .expires_ns = ray.expires_ns,
		    .origin = {ray.aim.position.x, ray.aim.position.y, ray.aim.position.z},
		    .direction = {direction.x, direction.y, direction.z}, .trigger = ray.trigger,
		    .grip = {{ray.grip.orientation.x, ray.grip.orientation.y, ray.grip.orientation.z, ray.grip.orientation.w},
		             {ray.grip.position.x, ray.grip.position.y, ray.grip.position.z}},
		    .aim_orientation = {ray.aim.orientation.x, ray.aim.orientation.y, ray.aim.orientation.z, ray.aim.orientation.w},
		    .controls_valid = ray.controls_valid, .squeeze = ray.squeeze, .stick = {ray.stick[0], ray.stick[1]},
		    .secondary = ray.secondary, .thumb_click = ray.thumb_click, .back = ray.back, .stick_valid = ray.stick_valid};
		return 1;
	}
#endif
	return 0;
}

int32_t
vultra_direct_read_hands(struct vultra_direct *d, uint32_t bytes, struct vultra_direct_hand hands[2])
{
#ifdef XRT_BUILD_DRIVER_A081
	if (d && d->hands && !d->replay_clients && hands && bytes == 2 * sizeof(*hands)) {
		return optical_reader_sample(d->hands, &d->scene_from_tracking, hands);
	}
#endif
	return XRT_ERROR_INPUT_UNSUPPORTED;
}

int32_t
vultra_direct_read_home(struct vultra_direct *d, uint32_t hand, uint64_t *observed_ns, uint32_t *pressed)
{
	if (!d || !d->kms || hand >= 2 || !observed_ns || !pressed) return 0;
#ifdef XRT_BUILD_DRIVER_A081
	for (size_t i = 0; i < d->devices->static_xdev_count; ++i) {
		struct xrt_device *dev = d->devices->static_xdevs[i];
		if (dev->tracking_origin == d->c->xdev->tracking_origin &&
		    qiyu_read_physical_home(dev, hand, observed_ns, pressed)) return 1;
	}
#endif
	return 0;
}

int32_t
vultra_direct_recenter(struct vultra_direct *d)
{
	if (!d || d->latched_ns <= 0 || os_monotonic_get_ns() - d->latched_ns >= 100000000) return 0;
	struct xrt_pose origin;
	if (!direct_home_origin(&d->latched_head, &d->scene_from_tracking, &origin)) return 0;

	if (d->ipc) {
		// LOCAL and LOCAL_FLOOR use the same horizontal origin as the shell.
		// Their offsets live in the space graph root, while the head is in device tracking space.
		struct xrt_pose root_from_tracking, local, root_origin;
		if (xrt_space_overseer_get_tracking_origin_offset(d->spaces, d->c->xdev->tracking_origin,
		                                                  &root_from_tracking) != XRT_SUCCESS ||
		    xrt_space_overseer_get_reference_space_offset(d->spaces, XRT_SPACE_REFERENCE_TYPE_LOCAL, &local) != XRT_SUCCESS)
			return 0;
		math_pose_transform(&root_from_tracking, &origin, &root_origin);
		root_origin.position.y = local.position.y;
		if (b_space_overseer_set_local_home(d->spaces, &root_origin) != XRT_SUCCESS)
			return 0;
	}
	math_pose_invert(&origin, &d->scene_from_tracking);
	return 1;
}

int32_t
vultra_direct_haptic(struct vultra_direct *d, uint32_t hand, float amplitude, uint32_t milliseconds)
{
    if (!d || !d->kms || hand > 1 || milliseconds > 1000) return 0;
    const enum xrt_device_type type = hand ? XRT_DEVICE_TYPE_RIGHT_HAND_CONTROLLER : XRT_DEVICE_TYPE_LEFT_HAND_CONTROLLER;
    for (size_t i = 0; i < d->devices->static_xdev_count; ++i) {
        struct xrt_device *dev = d->devices->static_xdevs[i];
        if (dev->tracking_origin != d->c->xdev->tracking_origin || dev->device_type != type || !dev->set_output) continue;
        for (size_t j = 0; j < dev->output_count; ++j) {
            if (dev->outputs[j].name != XRT_OUTPUT_NAME_TOUCH_HAPTIC) continue;
            const struct xrt_output_value value = {.type = XRT_OUTPUT_VALUE_TYPE_VIBRATION,
                .vibration = {.amplitude = amplitude, .duration_ns = (int64_t)milliseconds * 1000000}};
            return dev->set_output(dev, XRT_OUTPUT_NAME_TOUCH_HAPTIC, &value) == XRT_SUCCESS;
        }
    }
    return 0;
}

int32_t
vultra_direct_xcb_window(struct vultra_direct *d, uint32_t *out)
{
#ifdef VK_USE_PLATFORM_XCB_KHR
	if (d->c->target_factory == &comp_target_factory_xcb) {
		*out = comp_window_xcb_id(d->c->target);
		return VK_SUCCESS;
	}
#else
	(void)d;
	(void)out;
#endif
	return VK_ERROR_FEATURE_NOT_PRESENT;
}

int32_t
vultra_direct_start_clients(struct vultra_direct *d)
{
	if (d->clients) return XRT_ERROR_INVALID_ARGUMENT;
	xrt_result_t ret = comp_direct_create_clients(d->c, &d->clients);
	if (ret != XRT_SUCCESS) return ret;
	struct b_system *system = (struct b_system *)d->system;
	b_system_fill_properties(system, d->c->xdev->str);
	b_system_set_system_compositor(system, d->clients);
	return ipc_server_open_display_owner(d->instance, d->system, d->devices, d->spaces, d->clients,
	                                     comp_multi_reserve_direct_projections, &d->ipc);
}

int32_t
vultra_direct_start_replay_clients(struct vultra_direct *d)
{
#ifdef XRT_BUILD_DRIVER_A081
	if (d->ipc || d->devices->static_xdev_count != 1 || !a081_enable_replay_head(d->c->xdev))
		return XRT_ERROR_INVALID_ARGUMENT;
	d->replay_clients = true;
	return vultra_direct_start_clients(d);
#else
	return XRT_ERROR_INPUT_UNSUPPORTED;
#endif
}

int32_t
vultra_direct_replay_head(struct vultra_direct *d, const struct vultra_direct_pose *pose, int64_t stamp)
{
#ifdef XRT_BUILD_DRIVER_A081
	if (!d->replay_clients) return XRT_ERROR_INVALID_ARGUMENT;
	struct xrt_space_relation head = {0};
	memcpy(&head.pose.orientation, pose->orientation, sizeof(pose->orientation));
	memcpy(&head.pose.position, pose->position, sizeof(pose->position));
	head.relation_flags = XRT_SPACE_RELATION_ORIENTATION_VALID_BIT | XRT_SPACE_RELATION_POSITION_VALID_BIT |
	                      XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT | XRT_SPACE_RELATION_POSITION_TRACKED_BIT;
	d->latched_head = head;
	a081_replay_head_sample(d->c->xdev, &head, stamp);
	return XRT_SUCCESS;
#else
	return XRT_ERROR_INPUT_UNSUPPORTED;
#endif
}

int32_t
vultra_direct_exit_session(struct vultra_direct *d, uint64_t session)
{
	return d->clients ? comp_multi_exit_opaque_session(d->clients, session) : XRT_ERROR_INVALID_ARGUMENT;
}

static void
projection_rect(const struct xrt_layer_data *layer, const struct xrt_sub_image *sub, float dst[4])
{
	struct xrt_normalized_rect rect;
	set_post_transform_rect(layer, &sub->norm_rect, false, &rect);
	dst[0] = rect.x; dst[1] = rect.y; dst[2] = rect.w; dst[3] = rect.h;
}

uint64_t
vultra_direct_opaque_session(struct vultra_direct *d)
{
	for (uint32_t n = 0; n < d->c->base.layer_accum.layer_count; n++) {
		if (d->layers[n].opaque_base) {
			return d->layers[n].session_id;
		}
	}
	return 0;
}

int32_t
vultra_direct_projections(struct vultra_direct *d, const struct vultra_direct_projection **layers, uint32_t *count)
{
	if (!d->ipc || d->c->frame.rendering.id < 0) return XRT_ERROR_INVALID_ARGUMENT;
	const struct comp_layer_accum *acc = &d->c->base.layer_accum;
	for (uint32_t n = 0; n < acc->layer_count; n++) {
		const struct comp_layer *l = &acc->layers[n];
		const struct xrt_layer_data *data = &l->data;
		const bool depth = data->type == XRT_LAYER_PROJECTION_DEPTH;
		struct vultra_direct_projection *out = &d->projections[n];
		*out = (struct vultra_direct_projection){
		    .display_ns = data->timestamp, .session_id = d->layers[n].session_id,
		    .flags = ((data->flags & XRT_LAYER_COMPOSITION_BLEND_TEXTURE_SOURCE_ALPHA_BIT) ? VULTRA_PROJECTION_SOURCE_ALPHA : 0) |
		             (is_layer_unpremultiplied(data) ? VULTRA_PROJECTION_STRAIGHT_ALPHA : 0) |
		             (is_layer_view_space(data) ? VULTRA_PROJECTION_VIEW_SPACE : 0)};
		for (uint32_t e = 0; e < 2; e++) {
			const struct xrt_layer_projection_view_data *v = depth ? &data->depth.v[e] : &data->proj.v[e];
			struct vultra_projection_eye *eye = &out->eyes[e];
			struct xrt_pose pose = v->pose;
			if (is_layer_view_space(data)) {
				if (!(d->latched_head.relation_flags & XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT))
					return XRT_ERROR_POSE_NOT_ACTIVE;
				math_pose_transform(&d->latched_head.pose, &v->pose, &pose);
			}
			math_pose_transform(&d->scene_from_tracking, &pose, &pose);
			memcpy(eye->pose.orientation, &pose.orientation, sizeof(eye->pose.orientation));
			memcpy(eye->pose.position, &pose.position, sizeof(eye->pose.position));
			eye->tan_fov[0] = tanf(v->fov.angle_left); eye->tan_fov[1] = tanf(v->fov.angle_right);
			eye->tan_fov[2] = tanf(v->fov.angle_up); eye->tan_fov[3] = tanf(v->fov.angle_down);
			struct comp_swapchain *color = comp_swapchain(comp_layer_get_swapchain(l, e));
			eye->color = get_image_view(&color->images[v->sub.image_index], data->flags, v->sub.array_index);
			projection_rect(data, &v->sub, eye->color_rect);
			if (depth) {
				const struct xrt_layer_depth_data *z = &data->depth.d[e];
				struct comp_swapchain *sc = comp_swapchain(comp_layer_get_depth_swapchain(l, e));
				eye->depth = sc->images[z->sub.image_index].views.alpha[z->sub.array_index];
				projection_rect(data, &z->sub, eye->depth_rect);
				eye->min_depth = z->min_depth; eye->max_depth = z->max_depth;
				eye->near_z = z->near_z; eye->far_z = z->far_z;
			}
		}
	}
	*layers = d->projections;
	*count = acc->layer_count;
	return XRT_SUCCESS;
}

static void
transfer_projection_images(struct vultra_direct *d, bool acquire)
{
	struct vk_bundle *vk = &d->c->base.vk;
	VkImageMemoryBarrier barriers[XRT_MAX_LAYERS * 2 * 2];
	uint32_t count = 0;
	for (unsigned i = 0; i < d->frame_images.count; i++) {
		struct comp_swapchain *sc = comp_swapchain(d->frame_images.images[i].xsc);
		VkImage image = sc->vkic.images[d->frame_images.images[i].index].handle;
		bool duplicate = false;
		for (uint32_t k = 0; k < count; k++) duplicate |= barriers[k].image == image;
		if (duplicate) continue;
		const uint32_t family = vk->main_queue->family_index;
		barriers[count++] = (VkImageMemoryBarrier){
		    .sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER,
		    .srcAccessMask = acquire ? 0 : VK_ACCESS_SHADER_READ_BIT,
		    .dstAccessMask = acquire ? VK_ACCESS_SHADER_READ_BIT : 0,
		    .oldLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
		    .newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
		    .srcQueueFamilyIndex = acquire ? VK_QUEUE_FAMILY_EXTERNAL : family,
		    .dstQueueFamilyIndex = acquire ? family : VK_QUEUE_FAMILY_EXTERNAL,
		    .image = image,
		    .subresourceRange = {vk_csci_get_barrier_aspect_mask(sc->vkic.info.format), 0, VK_REMAINING_MIP_LEVELS,
		                         0, VK_REMAINING_ARRAY_LAYERS},
		};
	}
	if (count)
		vk->vkCmdPipelineBarrier(d->recording,
		    acquire ? VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT : VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
		    acquire ? VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT : VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT,
		    0, 0, NULL, 0, NULL, count, barriers);
}

int32_t
vultra_direct_scanout(struct vultra_direct *d, struct vultra_direct_scanout *out)
{
	int32_t ret = comp_direct_scanout(d->c->r, out);
	if (ret == VK_SUCCESS) {
		out->sensor_sample_ns = d->sensor_sample_ns;
		out->tracker_packets = d->tracker_packets;
		out->physical_period_ns = d->c->frame_interval_ns;
	}
	return ret;
}

void
vultra_direct_hold_inputs(struct vultra_direct *d, uint32_t hold)
{
	d->hold_inputs = d->c->direct_atw && hold != 0;
}

int32_t
vultra_direct_overwrite_target(struct vultra_direct *d, uint32_t image, VkRenderPass *pass, VkFramebuffer *fb)
{
	return comp_direct_overwrite_target(d->c->r, image, pass, fb);
}

int32_t
vultra_direct_begin(struct vultra_direct *d, struct vultra_direct_frame *frame)
{
	if (d->ipc) {
		xrt_result_t ret = ipc_server_poll_display_owner(d->ipc);
		if (ret != XRT_SUCCESS) return ret;
		comp_swapchain_shared_garbage_collect(&d->c->base.cscs);
	}
	d->prepared_pose = false;
	int32_t ret = comp_direct_frame_begin(d->c->r, frame);
	if (ret != VK_SUCCESS || !d->ipc) return ret;
	d->latched_head.relation_flags = XRT_SPACE_RELATION_BITMASK_NONE;
	d->recording = frame->cmd;
	if (d->hold_inputs) {
		comp_multi_direct_timing(d->clients, frame->predicted_display_ns, frame->display_period_ns);
		return VK_SUCCESS;
	}
	ret = comp_multi_display_frame(d->clients, frame->frame_id, frame->predicted_display_ns,
	                               frame->display_period_ns, &d->frame_images, d->layers);
	if (ret == XRT_SUCCESS) transfer_projection_images(d, true);
	return ret;
}

static void
direct_world_eyes(const struct vultra_direct *d, const struct xrt_space_relation *head, const struct xrt_pose local[2],
                  struct vultra_direct_pose eyes[2], uint32_t *flags)
{
	*flags = head->relation_flags;
	const unsigned tracked = XRT_SPACE_RELATION_ORIENTATION_VALID_BIT | XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT;
	if ((*flags & tracked) == tracked) {
		struct xrt_pose scene_head;
		math_pose_transform(&d->scene_from_tracking, &head->pose, &scene_head);
		for (unsigned i = 0; i < 2; ++i) {
			struct xrt_pose world;
			math_pose_transform(&scene_head, &local[i], &world);
			eyes[i] = (struct vultra_direct_pose){
			    .orientation = {world.orientation.x, world.orientation.y, world.orientation.z, world.orientation.w},
			    .position = {world.position.x, world.position.y, world.position.z},
			};
		}
	}
}

int32_t
vultra_direct_views_at(struct vultra_direct *d, int64_t at, struct vultra_direct_pose eyes[2], uint32_t *flags)
{
	struct xrt_device *xdev = d->c->xdev;
	if (!xdev->get_recorded_stereo_views) return XRT_ERROR_INPUT_UNSUPPORTED;
	struct xrt_space_relation head;
	struct xrt_pose local[2];
	xrt_result_t ret = xdev->get_recorded_stereo_views(xdev, at, &head, local);
	if (ret != XRT_SUCCESS) return ret;
	direct_world_eyes(d, &head, local, eyes, flags);
	return XRT_SUCCESS;
}

int32_t
vultra_direct_prepare_latch(struct vultra_direct *d)
{
	struct comp_compositor *c = d->c;
	if (c->frame.rendering.id < 0) return VK_ERROR_INITIALIZATION_FAILED;
	if (!d->prepared_pose) {
		VkResult wait = comp_direct_prepare_latch(c->r);
		if (wait != VK_SUCCESS) return wait;
		d->prepared_pose = true;
	}
	return VK_SUCCESS;
}

int32_t
vultra_direct_latch(struct vultra_direct *d, struct vultra_direct_pose eyes[2], uint32_t *flags)
{
	struct comp_compositor *c = d->c;
	int32_t wait = vultra_direct_prepare_latch(d);
	if (wait != VK_SUCCESS) return wait;
	struct xrt_space_relation head;
	struct xrt_pose local[2];
	struct xrt_fov fovs[2];
	const struct xrt_vec3 default_eye_relation = {0.063f, 0, 0};
	d->sensor_sample_ns = 0;
	d->tracker_packets = 0;
	xrt_result_t ret = XRT_SUCCESS;
#ifdef XRT_BUILD_DRIVER_A081
	if (!(d->kms && c->direct_atw && a081_get_atw_views(c->xdev, c->frame.rendering.predicted_display_time_ns,
	                                                   &head, local, &d->sensor_sample_ns, &d->tracker_packets)))
#endif
	ret = xrt_device_get_view_poses(c->xdev, &default_eye_relation,
	                                            c->frame.rendering.predicted_display_time_ns, XRT_VIEW_TYPE_STEREO,
	                                            2, &head, fovs, local);
	if (ret != XRT_SUCCESS) return ret;
	d->latched_head = head;
	d->latched_ns = d->sensor_sample_ns > 0 ? d->sensor_sample_ns : os_monotonic_get_ns();
	direct_world_eyes(d, &head, local, eyes, flags);
	return VK_SUCCESS;
}

int32_t
vultra_direct_present(struct vultra_direct *d, uint32_t acquire_count, const VkSemaphore *acquires,
                      uint32_t release_count, const VkSemaphore *releases)
{
	if (d->ipc && !d->hold_inputs) transfer_projection_images(d, false);
	int32_t ret = comp_direct_frame_present(d->c->r, acquire_count, acquires, release_count, releases);
	xrt_result_t release = d->hold_inputs ? XRT_SUCCESS : comp_layer_image_refs_release(&d->frame_images);
	return ret == VK_SUCCESS ? release : ret;
}

int32_t
vultra_direct_drain(struct vultra_direct *d)
{
	int32_t ret = comp_direct_frame_drain(d->c->r);
	if (ret != VK_SUCCESS || d->frame_images.count == 0) return ret;
	// A stop may arrive in the middle of a segmented scene. Transfer back
	// the leases that were deliberately retained across scanout submissions.
	struct vk_bundle *vk = &d->c->base.vk;
	struct vk_cmd_pool *pool = &d->c->base.cscs.pool;
	ret = vk_cmd_pool_create_and_begin_cmd_buffer(vk, pool, VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT,
	                                               &d->recording);
	if (ret != VK_SUCCESS) return ret;
	transfer_projection_images(d, false);
	ret = vk_cmd_pool_end_submit_wait_and_free_cmd_buffer(vk, pool, d->recording);
	d->recording = VK_NULL_HANDLE;
	if (ret != VK_SUCCESS) return ret;
	return comp_layer_image_refs_release(&d->frame_images);
}

void
vultra_direct_close(struct vultra_direct *d)
{
	if (d->ipc) ipc_server_close_display_owner(d->ipc);
#ifdef XRT_BUILD_DRIVER_A081
	optical_reader_destroy(d->hands);
#endif
	if (comp_layer_image_refs_release(&d->frame_images) != XRT_SUCCESS) abort();
	if (d->clients) xrt_syscomp_destroy(&d->clients);
	else if (d->c) d->c->base.base.base.destroy(&d->c->base.base.base);
	xrt_space_overseer_destroy(&d->spaces);
	xrt_system_devices_destroy(&d->devices);
	xrt_system_destroy(&d->system);
	xrt_instance_destroy(&d->instance);
	free(d);
}
