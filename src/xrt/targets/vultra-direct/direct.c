// SPDX-License-Identifier: BSL-1.0
#include "xrt/vultra_direct.h"
#include "xrt/xrt_instance.h"
#include "xrt/xrt_system.h"
#include "xrt/xrt_space.h"
#include "main/comp_compositor.h"
#include "math/m_api.h"

#include <stdlib.h>
#include <string.h>

struct vultra_direct
{
	struct xrt_instance *instance;
	struct xrt_system *system;
	struct xrt_system_devices *devices;
	struct xrt_space_overseer *spaces;
	struct comp_compositor *c;
};

int32_t
vultra_direct_open(enum vultra_direct_target target, const VkDebugUtilsMessengerCreateInfoEXT *validation,
                   struct vultra_direct **out, struct vultra_direct_gpu *gpu)
{
	if (target != VULTRA_KMS && target != VULTRA_XCB) return VK_ERROR_INITIALIZATION_FAILED;
	struct vultra_direct *d = calloc(1, sizeof(*d));
	if (d == NULL) return VK_ERROR_OUT_OF_HOST_MEMORY;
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
	d->c = comp_direct_target_open(head, target == VULTRA_KMS ? "vk_display" : "x11", validation);
	if (d->c == NULL) {
		ret = VK_ERROR_INITIALIZATION_FAILED;
		goto fail;
	}
	struct xrt_hmd_parts *hmd = head->hmd;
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
vultra_direct_begin(struct vultra_direct *d, struct vultra_direct_frame *frame)
{
	return comp_direct_frame_begin(d->c->r, frame);
}

int32_t
vultra_direct_latch(struct vultra_direct *d, struct vultra_direct_pose eyes[2], uint32_t *flags)
{
	struct comp_compositor *c = d->c;
	if (c->frame.rendering.id < 0) return VK_ERROR_INITIALIZATION_FAILED;
	struct xrt_space_relation head;
	struct xrt_pose local[2];
	struct xrt_fov fovs[2];
	const struct xrt_vec3 default_eye_relation = {0.063f, 0, 0};
	comp_direct_prepare_latch(c->r);
	xrt_result_t ret = xrt_device_get_view_poses(c->xdev, &default_eye_relation,
	                                            c->frame.rendering.predicted_display_time_ns, XRT_VIEW_TYPE_STEREO,
	                                            2, &head, fovs, local);
	if (ret != XRT_SUCCESS) return ret;
	*flags = head.relation_flags;
	const unsigned tracked = XRT_SPACE_RELATION_ORIENTATION_VALID_BIT | XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT;
	if ((*flags & tracked) == tracked) {
		for (unsigned i = 0; i < 2; ++i) {
			struct xrt_pose world;
			math_pose_transform(&head.pose, &local[i], &world);
			eyes[i] = (struct vultra_direct_pose){
			    .orientation = {world.orientation.x, world.orientation.y, world.orientation.z, world.orientation.w},
			    .position = {world.position.x, world.position.y, world.position.z},
			};
		}
	}
	return VK_SUCCESS;
}

int32_t
vultra_direct_present(struct vultra_direct *d, uint32_t acquire_count, const VkSemaphore *acquires,
                      uint32_t release_count, const VkSemaphore *releases)
{
	return comp_direct_frame_present(d->c->r, acquire_count, acquires, release_count, releases);
}

int32_t
vultra_direct_drain(struct vultra_direct *d)
{
	return comp_direct_frame_drain(d->c->r);
}

void
vultra_direct_close(struct vultra_direct *d)
{
	if (d->c) d->c->base.base.base.destroy(&d->c->base.base.base);
	xrt_space_overseer_destroy(&d->spaces);
	xrt_system_devices_destroy(&d->devices);
	xrt_system_destroy(&d->system);
	xrt_instance_destroy(&d->instance);
	free(d);
}
