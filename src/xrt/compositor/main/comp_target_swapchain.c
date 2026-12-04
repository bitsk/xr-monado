// Copyright 2019-2026, Collabora, Ltd.
// Copyright 2024-2026, NVIDIA CORPORATION.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Target Vulkan swapchain code.
 * @author Lubosz Sarnecki <lubosz.sarnecki@collabora.com>
 * @author Jakob Bornecrantz <jakob@collabora.com>
 * @ingroup comp_main
 */

#include "os/os_threading.h"

#include "util/u_misc.h"
#include "util/u_pacing.h"
#include "util/u_debug.h"
#include "util/u_pretty_print.h"

#include "vk/vk_surface_info.h"

#include "main/comp_compositor.h"
#include "main/comp_target_swapchain.h"

#include <assert.h>
#include <stdlib.h>
#ifdef XRT_OS_LINUX
#include <errno.h>
#include <sched.h>
#include <string.h>
#include <sys/mman.h>
#endif


/*
 *
 * Vulkan functions.
 *
 */

// Window-system targets also apply the minimum and maximum reported by their surface.
DEBUG_GET_ONCE_NUM_OPTION(preferred_at_least_image_count, "XRT_COMPOSITOR_PREFERRED_IMAGE_COUNT", 2)
DEBUG_GET_ONCE_BOOL_OPTION(a081_frame_timing, "XRT_A081_COMPOSITOR_TIMING", false)

static inline struct vk_bundle *
get_vk(struct comp_target_swapchain *cts)
{
	return &cts->base.c->base.vk;
}

static VkResult
wait_target_images(struct comp_target_swapchain *cts)
{
	struct vk_bundle *vk = get_vk(cts);
	for (uint32_t i = 0; i < cts->base.image_count; i++) {
		struct comp_wsi_acquire *acquire = &cts->swapchain.acquires[i];
		if (acquire->pending) {
			VkResult ret = vk->vkWaitForFences(vk->device, 1, &acquire->fence, VK_TRUE, UINT64_MAX);
			VK_CHK_AND_RET(ret, "vkWaitForFences(final acquire)");
		}
		struct comp_target_image *image = &cts->base.images[i];
		if (image->present_pending) {
			VkResult ret = vk->vkWaitForFences(vk->device, 1, &image->present_fence, VK_TRUE, UINT64_MAX);
			VK_CHK_AND_RET(ret, "vkWaitForFences(final presentation)");
		}
	}
	return VK_SUCCESS;
}

static void
destroy_target_images(struct comp_target_swapchain *cts)
{
	struct vk_bundle *vk = get_vk(cts);
	for (uint32_t i = 0; i < cts->base.image_count; i++) {
		struct comp_target_image *image = &cts->base.images[i];
		vk->vkDestroyFence(vk->device, cts->swapchain.acquires[i].fence, NULL);
		vk->vkDestroySemaphore(vk->device, cts->swapchain.acquires[i].semaphore, NULL);
		vk->vkDestroyImageView(vk->device, image->view, NULL);
		vk->vkDestroyFence(vk->device, image->present_fence, NULL);
		vk->vkDestroySemaphore(vk->device, image->present_wait, NULL);
	}
	free(cts->base.images);
	cts->base.images = NULL;
	cts->base.image_count = 0;
	free(cts->swapchain.acquires);
	cts->swapchain.acquires = NULL;
	cts->base.semaphores = (struct comp_target_semaphores){0};
}

static VkResult
create_image_views(struct comp_target_swapchain *cts)
{
	struct vk_bundle *vk = get_vk(cts);
	uint32_t image_count = 0;
	VkImage *images = NULL;
	VkResult ret = vk_enumerate_swapchain_images(vk, cts->swapchain.handle, &image_count, &images);
	VK_CHK_AND_RET(ret, "vk_enumerate_swapchain_images");

	cts->base.images = U_TYPED_ARRAY_CALLOC(struct comp_target_image, image_count);
	if (!cts->base.images) {
		free(images);
		return VK_ERROR_OUT_OF_HOST_MEMORY;
	}
	cts->swapchain.acquires = U_TYPED_ARRAY_CALLOC(struct comp_wsi_acquire, image_count);
	if (!cts->swapchain.acquires) {
		free(cts->base.images);
		cts->base.images = NULL;
		free(images);
		return VK_ERROR_OUT_OF_HOST_MEMORY;
	}
	cts->base.image_count = image_count;
	VkSemaphoreCreateInfo semaphore = {.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
	VkImageSubresourceRange subresource_range = {
	    .aspectMask = VK_IMAGE_ASPECT_COLOR_BIT,
	    .baseMipLevel = 0,
	    .levelCount = 1,
	    .baseArrayLayer = 0,
	    .layerCount = 1,
	};

	for (uint32_t i = 0; i < cts->base.image_count; i++) {
		cts->base.images[i].handle = images[i];
		ret = vk_create_view(           //
		    vk,                         // vk_bundle
		    cts->base.images[i].handle, // image
		    VK_IMAGE_VIEW_TYPE_2D,      // type
		    cts->surface.format.format, // format
		    subresource_range,          // subresource_range
		    &cts->base.images[i].view); // out_view

		if (ret != VK_SUCCESS) {
			break;
		}
		// The presentation engine releases this binary semaphore when this same image is reacquired.
		ret = vk->vkCreateSemaphore(vk->device, &semaphore, NULL, &cts->base.images[i].present_wait);
		if (ret != VK_SUCCESS) {
			break;
		}
		VkFenceCreateInfo fence = {.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
		ret = vk->vkCreateSemaphore(vk->device, &semaphore, NULL, &cts->swapchain.acquires[i].semaphore);
		if (ret != VK_SUCCESS) {
			break;
		}
		ret = vk->vkCreateFence(vk->device, &fence, NULL, &cts->swapchain.acquires[i].fence);
		if (ret != VK_SUCCESS) {
			break;
		}
		ret = vk->vkCreateFence(vk->device, &fence, NULL, &cts->base.images[i].present_fence);
		if (ret != VK_SUCCESS) {
			break;
		}
		VK_NAME_SEMAPHORE(vk, cts->base.images[i].present_wait, "WSI image present wait");
		VK_NAME_IMAGE_VIEW(vk, cts->base.images[i].view, "comp_target_swapchain image view");
	}
	free(images);
	return ret;
}

static VkExtent2D
select_extent(struct comp_target_swapchain *cts, VkSurfaceCapabilitiesKHR caps, VkExtent2D preferred)
{
	/*
	 * A sub-class wants us to use these extents over the ones the
	 * compositor preferred, this is probably due to the target only
	 * supporting this size so we better respect those wishes.
	 */
	if (cts->override.compositor_extent) {
		preferred.width = cts->override.extent.width;
		preferred.height = cts->override.extent.height;
	}

	// If width (and height) equals the special value 0xFFFFFFFF,
	// the size of the surface will be set by the swapchain
	if (caps.currentExtent.width == (uint32_t)-1) {
		assert(preferred.width > 0 && preferred.height > 0);

		VkExtent2D extent = {
		    .width = preferred.width,
		    .height = preferred.height,
		};
		return extent;
	}

	if (caps.currentExtent.width != preferred.width || //
	    caps.currentExtent.height != preferred.height) {
		COMP_DEBUG(cts->base.c, "Using swap chain extent dimensions %dx%d instead of requested %dx%d.",
		           caps.currentExtent.width,  //
		           caps.currentExtent.height, //
		           preferred.width,           //
		           preferred.height);         //
	}

	return caps.currentExtent;
}

static uint32_t
select_image_count(struct comp_target_swapchain *cts, VkSurfaceCapabilitiesKHR caps)
{
	// With two images, direct FIFO can block acquire while the display still owns the previous frame.
	const bool direct_fifo = cts->display != VK_NULL_HANDLE && cts->present_mode == VK_PRESENT_MODE_FIFO_KHR;
	const uint32_t preferred_at_least_image_count = direct_fifo ? 3 : debug_get_num_option_preferred_at_least_image_count();

	// Min is equals to or greater to what we prefer, pick min then.
	if (caps.minImageCount >= preferred_at_least_image_count) {
		return caps.minImageCount;
	}

	// Any max is good, so pick the one we want.
	if (caps.maxImageCount == 0) {
		return preferred_at_least_image_count;
	}

	// Clamp to max.
	if (caps.maxImageCount < preferred_at_least_image_count) {
		return caps.maxImageCount;
	}

	// More then min less the max, pick what we want.
	return preferred_at_least_image_count;
}

static bool
check_surface_present_mode(struct comp_target_swapchain *cts,
                           const struct vk_surface_info *info,
                           VkPresentModeKHR present_mode)
{
	for (uint32_t i = 0; i < info->present_mode_count; i++) {
		if (info->present_modes[i] == present_mode) {
			return true;
		}
	}

	struct u_pp_sink_stack_only sink;
	u_pp_delegate_t dg = u_pp_sink_stack_only_init(&sink);

	u_pp(dg, "Present mode %s not supported, available:", vk_present_mode_string(present_mode));
	for (uint32_t i = 0; i < info->present_mode_count; i++) {
		u_pp(dg, "\n\t%s", vk_present_mode_string(info->present_modes[i]));
	}

	COMP_ERROR(cts->base.c, "%s", sink.buffer);

	return false;
}

static bool
pick_first_matching_surface_format(const struct comp_target_create_images_info *create_info,
                                   VkSurfaceFormatKHR *surface_formats,
                                   uint32_t surface_format_count,
                                   VkSurfaceFormatKHR *out_surface_format)
{
	for (uint32_t i = 0; i < create_info->format_count; i++) {
		// Format to check against.
		VkFormat format = create_info->formats[i];

		for (uint32_t k = 0; k < surface_format_count; k++) {
			if (surface_formats[k].format == format) {
				// Perfect match.
				*out_surface_format = surface_formats[k];
				return true;
			}
		}
	}

	return false;
}

static bool
find_surface_format(struct comp_target_swapchain *cts,
                    const struct comp_target_create_images_info *create_info,
                    const struct vk_surface_info *info,
                    VkSurfaceFormatKHR *out_surface_format)
{
	VkSurfaceFormatKHR *colorspace_matches = NULL;
	uint32_t colorspace_match_count = 0;
	bool bret = false;


	/*
	 * Gather surface formats that match our color space,
	 * we will select from these in preference to others.
	 */
	colorspace_matches = U_TYPED_ARRAY_CALLOC(VkSurfaceFormatKHR, info->format_count);
	for (uint32_t i = 0; i < info->format_count; i++) {
		if (info->formats[i].colorSpace == cts->preferred.color_space) {
			colorspace_matches[colorspace_match_count++] = info->formats[i];
		}
	}

	/*
	 * We first try the list of surface formats with
	 * a matching color space, if any, to the one we want.
	 */
	bret = pick_first_matching_surface_format( //
	    create_info,                           //
	    colorspace_matches,                    //
	    colorspace_match_count,                //
	    out_surface_format);                   //

	// Always free these formats.
	free(colorspace_matches);

	// Check result.
	if (bret) {
		// Done now.
		goto done;
	}

	/*
	 * Try to find any surface format that at least has a matching
	 * Vulkan format to one of the formats the compositor can use.
	 */
	bret = pick_first_matching_surface_format( //
	    create_info,                           //
	    info->formats,                         //
	    info->format_count,                    //
	    out_surface_format);                   //
	if (!bret) {
		COMP_ERROR(cts->base.c, "Could not find any matching surface formats!");
		return false;
	}

	COMP_WARN(cts->base.c,
	          "Returning VkSurfaceFormat with known-wrong color space!\n"
	          "\tVkSurfaceFormat::format matched one we wanted.\n"
	          "\tBut color shift will probably be happening.");

done:
	COMP_DEBUG(cts->base.c,
	           "VkSurfaceFormatKHR"
	           "\n\tpicked: [format = %s, colorSpace = %s]"
	           "\n\tpreferred: [format = %s, colorSpace = %s]",
	           vk_format_string(out_surface_format->format),          //
	           vk_color_space_string(out_surface_format->colorSpace), //
	           vk_format_string(create_info->formats[0]),             //
	           vk_color_space_string(cts->preferred.color_space));    //

	return true;
}

static VkResult
do_update_timings_google_display_timing(struct comp_target_swapchain *cts)
{
	struct vk_bundle *vk = get_vk(cts);
	if (!vk->has_GOOGLE_display_timing || cts->swapchain.handle == VK_NULL_HANDLE) {
		return VK_SUCCESS;
	}
	uint32_t count = 0;
	VkResult ret = vk->vkGetPastPresentationTimingGOOGLE(vk->device, cts->swapchain.handle, &count, NULL);
	VK_CHK_AND_RET(ret, "vkGetPastPresentationTimingGOOGLE(count)");
	if (count == 0) {
		return VK_SUCCESS;
	}
	VkPastPresentationTimingGOOGLE *timings = U_TYPED_ARRAY_CALLOC(VkPastPresentationTimingGOOGLE, count);
	if (timings == NULL) {
		return VK_ERROR_OUT_OF_HOST_MEMORY;
	}
	ret = vk->vkGetPastPresentationTimingGOOGLE(vk->device, cts->swapchain.handle, &count, timings);
	if (ret != VK_SUCCESS && ret != VK_INCOMPLETE) {
		free(timings);
		VK_ERROR(vk, "vkGetPastPresentationTimingGOOGLE: %s", vk_result_string(ret));
		return ret;
	}
	int64_t now_ns = os_monotonic_get_ns();
	for (uint32_t i = 0; i < count; i++) {
		u_pc_info(cts->upc,                       //
		          timings[i].presentID,           //
		          timings[i].desiredPresentTime,  //
		          timings[i].actualPresentTime,   //
		          timings[i].earliestPresentTime, //
		          timings[i].presentMargin,       //
		          now_ns);                        //
	}

	free(timings);
	return VK_SUCCESS;
}

static VkResult
do_update_timings_vblank_thread(struct comp_target_swapchain *cts)
{
	if (!cts->vblank.thread_running) {
		return VK_SUCCESS;
	}

	int64_t last_vblank_ns;

	os_thread_helper_lock(&cts->vblank.event_thread);
	VkResult result = cts->vblank.result;
	last_vblank_ns = cts->vblank.last_vblank_ns;
	cts->vblank.last_vblank_ns = 0;
	os_thread_helper_unlock(&cts->vblank.event_thread);

	if (last_vblank_ns) {
		u_pc_update_vblank_from_display_control(cts->upc, last_vblank_ns);
		if (debug_get_bool_option_a081_frame_timing()) {
			fprintf(stderr, "COMP_VBLANK_EVENT host_observed_ns=%" PRId64 "\n", last_vblank_ns);
		}
	}
	return result;
}

#if defined(VK_EXT_display_surface_counter) && defined(VK_EXT_display_control)
static VkResult
vblank_event_func(struct comp_target *ct, int64_t *out_timestamp_ns)
{
	struct comp_target_swapchain *cts = (struct comp_target_swapchain *)ct;

	struct vk_bundle *vk = get_vk(cts);
	VkResult ret;


	VkDisplayEventInfoEXT event_info = {
	    .sType = VK_STRUCTURE_TYPE_DISPLAY_EVENT_INFO_EXT,
	    .displayEvent = VK_DISPLAY_EVENT_TYPE_FIRST_PIXEL_OUT_EXT,
	};

	VkFence vblank_event_fence = VK_NULL_HANDLE;
	ret = vk->vkRegisterDisplayEventEXT(vk->device, cts->display, &event_info, NULL, &vblank_event_fence);
	if (ret != VK_SUCCESS) {
		COMP_ERROR(ct->c, "vkRegisterDisplayEventEXT: %s", vk_result_string(ret));
		return ret;
	}

	// Name for debugging.
	VK_NAME_FENCE(vk, vblank_event_fence, "Comp VBlank");

	// Not scoped to not effect timing.
	COMP_TRACE_IDENT(vblank);

	// Do the wait
	ret = vk->vkWaitForFences(vk->device, 1, &vblank_event_fence, true, time_s_to_ns(1));

	// As quickly as possible after the fence has fired.
	int64_t now_ns = os_monotonic_get_ns();

	if (ret == VK_SUCCESS) {
		*out_timestamp_ns = now_ns;
	} else {
		COMP_ERROR(ct->c, "First-pixel-out fence: %s", vk_result_string(ret));
	}
	vk->vkDestroyFence(vk->device, vblank_event_fence, NULL);
	return ret;
}

static void *
run_vblank_event_thread(void *ptr)
{
	struct comp_target *ct = (struct comp_target *)ptr;
	struct comp_target_swapchain *cts = (struct comp_target_swapchain *)ct;

	COMP_DEBUG(ct->c, "Surface thread starting");

	os_thread_helper_name(&cts->vblank.event_thread, "VBlank Events");
	U_TRACE_SET_THREAD_NAME("VBlank Events");
#ifdef XRT_OS_LINUX
	if (ct->c->direct_realtime) {
		struct sched_param param = {.sched_priority = 55};
		if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0 ||
		    sched_setscheduler(0, SCHED_FIFO | SCHED_RESET_ON_FORK, &param) != 0) {
			COMP_ERROR(ct->c, "VBlank realtime setup: %s", strerror(errno));
			os_thread_helper_lock(&cts->vblank.event_thread);
			cts->vblank.result = VK_ERROR_INITIALIZATION_FAILED;
			os_thread_helper_unlock(&cts->vblank.event_thread);
			return NULL;
		}
	}
#endif

	os_thread_helper_lock(&cts->vblank.event_thread);

	while (os_thread_helper_is_running_locked(&cts->vblank.event_thread)) {

		if (!cts->vblank.should_wait) {
			// Wait to be woken up.
			os_thread_helper_wait_locked(&cts->vblank.event_thread);

			/*
			 * Loop back to the top to check if we should stop,
			 * also handles spurious wakeups by re-checking the
			 * condition in the if case. Essentially two loops.
			 */
			continue;
		}

		// We should wait for a vblank event.
		cts->vblank.should_wait = false;

		if (!cts->vblank.event_active) {
			cts->vblank.event_active = true;
			continue;
		}

		// Unlock while waiting.
		os_thread_helper_unlock(&cts->vblank.event_thread);

		int64_t when_ns = 0;
		VkResult result = vblank_event_func(ct, &when_ns);

		// Just keep swimming.
		os_thread_helper_lock(&cts->vblank.event_thread);

		cts->vblank.result = result;
		if (result != VK_SUCCESS) {
			break;
		}
		cts->vblank.last_vblank_ns = when_ns;
	}

	os_thread_helper_unlock(&cts->vblank.event_thread);

	return NULL;
}

static bool
create_vblank_event_thread(struct comp_target *ct)
{
	struct comp_target_swapchain *cts = (struct comp_target_swapchain *)ct;
	if (cts->display == VK_NULL_HANDLE) {
		return true;
	}

	int thread_ret = os_thread_helper_start(&cts->vblank.event_thread, run_vblank_event_thread, ct);
	if (thread_ret != 0) {
		COMP_ERROR(ct->c, "Failed to start vblank (first pixel out) event thread");
		return false;
	}

	COMP_DEBUG(ct->c, "Started vblank (first pixel out) event thread.");

	// Set this here.
	cts->vblank.thread_running = true;

	return true;
}
#endif

static VkResult
comp_target_swapchain_create_images(struct comp_target *ct,
                                    const struct comp_target_create_images_info *create_info,
                                    struct vk_bundle_queue *present_queue)
{
	struct comp_target_swapchain *cts = (struct comp_target_swapchain *)ct;
	struct vk_bundle *vk = get_vk(cts);
	VkBool32 supported;
	VkResult ret;

	assert(present_queue != NULL);

	int64_t now_ns = os_monotonic_get_ns();
	// Some platforms really don't like the pacing_compositor code.
	bool use_display_timing_if_available = cts->timing_usage == COMP_TARGET_USE_DISPLAY_IF_AVAILABLE;
	if (cts->upc == NULL) {
		xrt_result_t result;
		if (use_display_timing_if_available && vk->has_GOOGLE_display_timing) {
			result = u_pc_display_timing_create(ct->c->frame_interval_ns, &U_PC_DISPLAY_TIMING_CONFIG_DEFAULT,
			                                    &cts->upc);
		} else {
			result = u_pc_phase_create(ct->c->frame_interval_ns, now_ns, &cts->upc);
			if (result == XRT_SUCCESS && ct->c->direct_atw) {
				u_pc_phase_scan_every_vblank(cts->upc);
			}
		}
		if (result != XRT_SUCCESS) {
			COMP_ERROR(ct->c, "Creating compositor pacer failed: %d", result);
			return VK_ERROR_INITIALIZATION_FAILED;
		}
	}

	// if we have the present wait extension, mark it as supported now
	ct->wait_for_present_supported = vk->features.present_wait;

	if (!vk->features.swapchain_maintenance1) {
		COMP_ERROR(ct->c, "Presentation fences require VK_EXT_swapchain_maintenance1 and swapchainMaintenance1");
		return VK_ERROR_FEATURE_NOT_PRESENT;
	}
	VkSwapchainKHR old_swapchain_handle = cts->swapchain.handle;
	cts->present_mode = create_info->present_mode;
	cts->preferred.color_space = create_info->color_space;


	/*
	 * Checking for support and selecting some properties.
	 */

	// Surface format/capability queries require this physical device to support the surface.
	ret = comp_target_queue_supports_present(ct, present_queue, &supported);
	VK_CHK_AND_RET(ret, "comp_target_queue_supports_present");
	if (!supported) {
		COMP_ERROR(ct->c, "Queue family %u does not support presentation to %s", present_queue->family_index, ct->name);
		return VK_ERROR_INITIALIZATION_FAILED;
	}

	// Get information.
	struct vk_surface_info info = {0};
	ret = vk_surface_info_fill_in(vk, &info, cts->surface.handle);
	if (ret != VK_SUCCESS) {
		VK_ERROR(vk, "vk_surface_info_fill_in: %s", vk_result_string(ret));
		return ret;
	}

	// Check that the present mode is supported.
	if (!check_surface_present_mode(cts, &info, cts->present_mode)) {
		goto error_print_and_free;
	}

	// Find the correct format.
	if (!find_surface_format(cts, create_info, &info, &cts->surface.format)) {
		goto error_print_and_free;
	}

	// Always print the first one.
	enum u_logging_level print_log_level = U_LOGGING_DEBUG;
	if (!cts->has_logged_info) {
		print_log_level = U_LOGGING_INFO;
		cts->has_logged_info = true;
	}

	// Print info about the surface.
	vk_print_surface_info(vk, &info, print_log_level);

	if ((info.caps.supportedUsageFlags & create_info->image_usage) != create_info->image_usage ||
	    (cts->display != VK_NULL_HANDLE && !ct->c->settings.use_compute &&
	     cts->surface.format.colorSpace != create_info->color_space)) {
		COMP_ERROR(ct->c, "Unsupported display format/usage: format=%s color_space=%s requested_usage=%#x supported_usage=%#x",
		           vk_format_string(cts->surface.format.format), vk_color_space_string(cts->surface.format.colorSpace),
		           create_info->image_usage, info.caps.supportedUsageFlags);
		goto error_print_and_free;
	}

	// Get the caps first.
	VkSurfaceCapabilitiesKHR surface_caps = info.caps;

	// Now we can free the info.
	vk_surface_info_destroy(&info);


	/*
	 * Non-failable selections.
	 */

	// Get the extents of the swapchain.
	VkExtent2D extent = select_extent(cts, surface_caps, create_info->extent);

	if (surface_caps.currentTransform & VK_SURFACE_TRANSFORM_ROTATE_90_BIT_KHR ||
	    surface_caps.currentTransform & VK_SURFACE_TRANSFORM_ROTATE_270_BIT_KHR) {
		COMP_DEBUG(ct->c, "Swapping width and height, since we are going to pre rotate");
		uint32_t w2 = extent.width;
		uint32_t h2 = extent.height;
		extent.width = h2;
		extent.height = w2;
	}

	uint32_t image_count = select_image_count(cts, surface_caps);

	/*
	 * VUID-VkSwapchainCreateInfoKHR-compositeAlpha-01280
	 * compositeAlpha must be one of the bits present in the supportedCompositeAlpha member of the
	 * VkSurfaceCapabilitiesKHR structure returned by vkGetPhysicalDeviceSurfaceCapabilitiesKHR for the surface.
	 */
	VkCompositeAlphaFlagsKHR composite_alpha = 0;
	if (surface_caps.supportedCompositeAlpha & VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR) {
		composite_alpha = VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR;
	} else if (!ct->c->direct_atw && (surface_caps.supportedCompositeAlpha & VK_COMPOSITE_ALPHA_INHERIT_BIT_KHR)) {
		composite_alpha = VK_COMPOSITE_ALPHA_INHERIT_BIT_KHR;
	} else {
		COMP_ERROR(ct->c, "Unsupported composite alpha");
		return VK_ERROR_INITIALIZATION_FAILED;
	}

	/*
	 * Do the creation.
	 */

	// Create the swapchain now.
	VkSwapchainCreateInfoKHR swapchain_info = {
	    .sType = VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR,
	    .surface = cts->surface.handle,
	    .minImageCount = image_count,
	    .imageFormat = cts->surface.format.format,
	    .imageColorSpace = cts->surface.format.colorSpace,
	    .imageExtent =
	        {
	            .width = extent.width,
	            .height = extent.height,
	        },
	    .imageArrayLayers = 1,
	    .imageUsage = create_info->image_usage,
	    .imageSharingMode = VK_SHARING_MODE_EXCLUSIVE,
	    .queueFamilyIndexCount = 0,
	    .preTransform = surface_caps.currentTransform,
	    .compositeAlpha = composite_alpha,
	    .presentMode = cts->present_mode,
	    .clipped = VK_TRUE,
	    .oldSwapchain = old_swapchain_handle,
	};

#if defined(VK_EXT_display_control) && defined(VK_EXT_display_surface_counter)
	VkSwapchainCounterCreateInfoEXT counters = {.sType = VK_STRUCTURE_TYPE_SWAPCHAIN_COUNTER_CREATE_INFO_EXT};
	if (vk->has_EXT_display_control && vk->has_EXT_display_surface_counter && cts->display != VK_NULL_HANDLE) {
		VkSurfaceCapabilities2EXT caps = {.sType = VK_STRUCTURE_TYPE_SURFACE_CAPABILITIES_2_EXT};
		ret = vk->vkGetPhysicalDeviceSurfaceCapabilities2EXT(vk->physical_device, cts->surface.handle, &caps);
		VK_CHK_AND_RET(ret, "vkGetPhysicalDeviceSurfaceCapabilities2EXT");
		counters.surfaceCounters = caps.supportedSurfaceCounters & VK_SURFACE_COUNTER_VBLANK_BIT_EXT;
		cts->surface.surface_counter_flags = counters.surfaceCounters;
		if (counters.surfaceCounters) {
			vk_append_to_pnext_chain((VkBaseInStructure *)&swapchain_info, (VkBaseInStructure *)&counters);
		}
		COMP_INFO(ct->c, "Display feedback: vblank_counter=%u present_wait=%u mode=%d",
		          counters.surfaceCounters, vk->features.present_wait, cts->present_mode);
	}
#endif

	// Print what we are creating.
	vk_print_swapchain_create_info(vk, &swapchain_info, print_log_level);

	// Wait for both renderer and presentation-engine use before retiring this generation.
	ret = wait_target_images(cts);
	VK_CHK_AND_RET(ret, "wait_target_images");
	destroy_target_images(cts);
	cts->swapchain.handle = VK_NULL_HANDLE;
	ret = vk->vkCreateSwapchainKHR(vk->device, &swapchain_info, NULL, &cts->swapchain.handle);
	vk->vkDestroySwapchainKHR(vk->device, old_swapchain_handle, NULL);
	if (ret != VK_SUCCESS) {
		COMP_ERROR(ct->c, "vkCreateSwapchainKHR: %s", vk_result_string(ret));
		return ret;
	}

	COMP_INFO(ct->c, "Display target: renderer=%s format=%s color_space=%s image_usage=%#x supported_usage=%#x extent=%ux%u",
	          ct->c->settings.use_compute ? "compute" : "graphics", vk_format_string(swapchain_info.imageFormat),
	          vk_color_space_string(swapchain_info.imageColorSpace), swapchain_info.imageUsage,
	          surface_caps.supportedUsageFlags, extent.width, extent.height);
	VK_NAME_SWAPCHAIN(vk, cts->swapchain.handle, "comp_target_swapchain swapchain");


	/*
	 * Set target info.
	 */

	cts->base.width = extent.width;
	cts->base.height = extent.height;
	cts->base.format = cts->surface.format.format;
	cts->base.final_layout = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR;
	cts->base.surface_transform = surface_caps.currentTransform;

	ret = create_image_views(cts);
	VK_CHK_AND_RET(ret, "create_image_views");

#ifdef VK_EXT_display_control
	if (vk->has_EXT_display_control && cts->display != VK_NULL_HANDLE) {
		if (cts->vblank.thread_running) {
			// Already running.
		} else if (create_vblank_event_thread(ct)) {
			COMP_INFO(ct->c, "Started vblank event thread!");
		} else {
			COMP_ERROR(ct->c, "Failed to start vblank event thread!");
			return VK_ERROR_INITIALIZATION_FAILED;
		}
	} else {
		COMP_INFO(ct->c, "Not using vblank event thread!");
	}
#endif

	// Done now.
	return VK_SUCCESS;

error_print_and_free:
	vk_print_surface_info(vk, &info, U_LOGGING_ERROR);
	vk_surface_info_destroy(&info);
	return ret != VK_SUCCESS ? ret : VK_ERROR_INITIALIZATION_FAILED;
}

static bool
comp_target_swapchain_has_images(struct comp_target *ct)
{
	struct comp_target_swapchain *cts = (struct comp_target_swapchain *)ct;
	return cts->surface.handle != VK_NULL_HANDLE && cts->swapchain.handle != VK_NULL_HANDLE;
}

static VkResult
comp_target_swapchain_acquire_next_image(struct comp_target *ct, uint32_t slot, uint32_t *out_index, uint64_t *wait_ns)
{
	struct comp_target_swapchain *cts = (struct comp_target_swapchain *)ct;
	struct vk_bundle *vk = get_vk(cts);

	if (!comp_target_swapchain_has_images(ct)) {
		//! @todo what error to return here?
		return VK_ERROR_INITIALIZATION_FAILED;
	}

	// The acquire fence tracks WSI's use of the synchronization objects, including a prefetched final image.
	struct comp_wsi_acquire *acquire = &cts->swapchain.acquires[slot];
	if (acquire->pending) {
		uint64_t before = os_monotonic_get_ns();
		VkResult ret = vk->vkWaitForFences(vk->device, 1, &acquire->fence, VK_TRUE, UINT64_MAX);
		*wait_ns += os_monotonic_get_ns() - before;
		VK_CHK_AND_RET(ret, "vkWaitForFences(acquire)");
		ret = vk->vkResetFences(vk->device, 1, &acquire->fence);
		VK_CHK_AND_RET(ret, "vkResetFences(acquire)");
		acquire->pending = false;
	}
	uint64_t before = os_monotonic_get_ns();
	VkResult ret = vk->vkAcquireNextImageKHR(vk->device, cts->swapchain.handle, UINT64_MAX,
	                                         acquire->semaphore, acquire->fence, out_index);
	*wait_ns += os_monotonic_get_ns() - before;
	if (ret == VK_SUCCESS || ret == VK_SUBOPTIMAL_KHR) {
		acquire->pending = true;
		ct->semaphores.present_complete = acquire->semaphore;
		ct->semaphores.render_complete = ct->images[*out_index].present_wait;
	}
	return ret;
}

VkResult
comp_target_swapchain_queue_present(struct comp_target_swapchain *cts,
                                    struct vk_bundle_queue *queue,
                                    uint32_t index,
                                    VkPresentInfoKHR *present)
{
	struct vk_bundle *vk = get_vk(cts);
	struct comp_target_image *image = &cts->base.images[index];
#ifdef VK_EXT_swapchain_maintenance1
	VkSwapchainPresentFenceInfoEXT fence = {
	    .sType = VK_STRUCTURE_TYPE_SWAPCHAIN_PRESENT_FENCE_INFO_EXT,
	    .swapchainCount = 1,
	    .pFences = &image->present_fence,
	};
	if (image->present_pending) {
		VkResult ret = vk->vkWaitForFences(vk->device, 1, &image->present_fence, VK_TRUE, UINT64_MAX);
		VK_CHK_AND_RET(ret, "vkWaitForFences(previous presentation)");
		ret = vk->vkResetFences(vk->device, 1, &image->present_fence);
		VK_CHK_AND_RET(ret, "vkResetFences(presentation)");
		image->present_pending = false;
	}
	vk_append_to_pnext_chain((VkBaseInStructure *)present, (VkBaseInStructure *)&fence);
#endif
	vk_queue_lock(queue);
	VkResult ret = vk->vkQueuePresentKHR(queue->queue, present);
	vk_queue_unlock(queue);
	if (ret == VK_SUCCESS || ret == VK_SUBOPTIMAL_KHR || ret == VK_ERROR_OUT_OF_DATE_KHR ||
	    ret == VK_ERROR_SURFACE_LOST_KHR
#ifdef VK_EXT_full_screen_exclusive
	    || ret == VK_ERROR_FULL_SCREEN_EXCLUSIVE_MODE_LOST_EXT
#endif
	) {
		image->present_pending = true;
	}
	return ret;
}

#ifdef VK_KHR_present_wait
static bool
uses_fifo_phase_feedback(struct comp_target_swapchain *cts)
{
	return cts->vblank.thread_running && cts->present_mode == VK_PRESENT_MODE_FIFO_KHR && cts->upc->present_bounds;
}
#endif

static VkResult
comp_target_swapchain_present(struct comp_target *ct,
                              struct vk_bundle_queue *present_queue,
                              uint32_t index,
                              uint64_t timeline_semaphore_value,
                              int64_t desired_present_time_ns,
                              int64_t present_slop_ns)
{
	struct comp_target_swapchain *cts = (struct comp_target_swapchain *)ct;
	struct vk_bundle *vk = get_vk(cts);

	assert(present_queue != NULL);
	assert(cts->current_frame_id > 0);
	assert(cts->current_frame_id <= UINT32_MAX);

	VkPresentInfoKHR present_info = {
	    .sType = VK_STRUCTURE_TYPE_PRESENT_INFO_KHR,
	    .pNext = NULL,
	    .waitSemaphoreCount = 1,
	    .pWaitSemaphores = &cts->base.semaphores.render_complete,
	    .swapchainCount = 1,
	    .pSwapchains = &cts->swapchain.handle,
	    .pImageIndices = &index,
	};

#ifdef VK_GOOGLE_display_timing
	VkPresentTimeGOOGLE times = {
	    .presentID = (uint32_t)cts->current_frame_id,
	    .desiredPresentTime = desired_present_time_ns - present_slop_ns,
	};

	VkPresentTimesInfoGOOGLE timings = {
	    .sType = VK_STRUCTURE_TYPE_PRESENT_TIMES_INFO_GOOGLE,
	    .swapchainCount = 1,
	    .pTimes = &times,
	};

	if (vk->has_GOOGLE_display_timing) {
		vk_append_to_pnext_chain((VkBaseInStructure *)&present_info, (VkBaseInStructure *)&timings);
	}
#endif

#ifdef VK_KHR_present_id
	uint64_t present_id = (uint64_t)cts->current_frame_id;

	VkPresentIdKHR vk_present_id = {
	    .sType = VK_STRUCTURE_TYPE_PRESENT_ID_KHR,
	    .swapchainCount = 1,
	    .pPresentIds = &present_id,
	};

	if (vk->features.present_wait) {
		vk_append_to_pnext_chain((VkBaseInStructure *)&present_info, (VkBaseInStructure *)&vk_present_id);
	}
#endif


#ifdef VK_KHR_present_wait
	bool observe_present = vk->features.present_wait &&
	                       (debug_get_bool_option_a081_frame_timing() || uses_fifo_phase_feedback(cts));
	int64_t before_present_ns = observe_present ? os_monotonic_get_ns() : 0;
#endif
	VkResult ret = comp_target_swapchain_queue_present(cts, present_queue, index, &present_info);
#ifdef VK_KHR_present_wait
	if ((ret == VK_SUCCESS || ret == VK_SUBOPTIMAL_KHR) && observe_present) {
		struct comp_target_image *image = &ct->images[index];
		if (image->observed_present_id && debug_get_bool_option_a081_frame_timing()) {
			fprintf(stderr, "COMP_PRESENT_UNOBSERVED id=%" PRIu64 " reason=image_reused\n",
			        image->observed_present_id);
		}
		image->observed_present_id = (uint64_t)cts->current_frame_id;
		image->present_lower_bound_ns = before_present_ns;
	}
#endif


#ifdef VK_EXT_display_control
	if (cts->vblank.thread_running) {
		os_thread_helper_lock(&cts->vblank.event_thread);
		if (!cts->vblank.should_wait) {
			cts->vblank.should_wait = true;
			os_thread_helper_signal_locked(&cts->vblank.event_thread);
		}
		os_thread_helper_unlock(&cts->vblank.event_thread);
	}
#endif

	return ret;
}

static VkResult
comp_target_swapchain_wait_for_present(struct comp_target *ct, time_duration_ns timeout_ns)
{
	struct comp_target_swapchain *cts = (struct comp_target_swapchain *)ct;
	struct vk_bundle *vk = get_vk(cts);

#ifdef VK_KHR_present_wait
	if (!vk->features.present_wait) {
		return VK_ERROR_EXTENSION_NOT_PRESENT;
	}

	// @note current frame ID is incremented by 1 to match the ID given to Vulkan, see comp_target_swapchain_present
	return vk->vkWaitForPresentKHR(vk->device, cts->swapchain.handle, (uint64_t)cts->current_frame_id, timeout_ns);
#else
	return VK_ERROR_EXTENSION_NOT_PRESENT;
#endif
}

static bool
comp_target_swapchain_check_ready(struct comp_target *ct)
{
	struct comp_target_swapchain *cts = (struct comp_target_swapchain *)ct;
	return cts->surface.handle != VK_NULL_HANDLE;
}


/*
 *
 * Timing member functions.
 *
 */

static void
comp_target_swapchain_calc_frame_pacing(struct comp_target *ct,
                                        int64_t *out_frame_id,
                                        int64_t *out_wake_up_time_ns,
                                        int64_t *out_desired_present_time_ns,
                                        int64_t *out_present_slop_ns,
                                        int64_t *out_predicted_display_time_ns,
                                        int64_t *out_predicted_display_period_ns)
{
	struct comp_target_swapchain *cts = (struct comp_target_swapchain *)ct;

	int64_t frame_id = -1;
	int64_t wake_up_time_ns = 0;
	int64_t desired_present_time_ns = 0;
	int64_t present_slop_ns = 0;
	int64_t predicted_display_time_ns = 0;
	int64_t min_display_period_ns = 0;
	int64_t now_ns = os_monotonic_get_ns();

	u_pc_predict(cts->upc,                     //
	             now_ns,                       //
	             &frame_id,                    //
	             &wake_up_time_ns,             //
	             &desired_present_time_ns,     //
	             &present_slop_ns,             //
	             &predicted_display_time_ns,   //
	             out_predicted_display_period_ns, //
	             &min_display_period_ns);      //

	cts->current_frame_id = frame_id;

	*out_frame_id = frame_id;
	*out_wake_up_time_ns = wake_up_time_ns;
	*out_desired_present_time_ns = desired_present_time_ns;
	*out_predicted_display_time_ns = predicted_display_time_ns;
	*out_present_slop_ns = present_slop_ns;
}

static void
comp_target_swapchain_mark_timing_point(struct comp_target *ct,
                                        enum comp_target_timing_point point,
                                        int64_t frame_id,
                                        int64_t when_ns,
                                        int64_t image_wait_ns)
{
	struct comp_target_swapchain *cts = (struct comp_target_swapchain *)ct;
	assert(frame_id == cts->current_frame_id);

	switch (point) {
	case COMP_TARGET_TIMING_POINT_WAKE_UP:
		u_pc_mark_point(cts->upc, U_TIMING_POINT_WAKE_UP, cts->current_frame_id, when_ns, image_wait_ns);
		break;
	case COMP_TARGET_TIMING_POINT_BEGIN:
		u_pc_mark_point(cts->upc, U_TIMING_POINT_BEGIN, cts->current_frame_id, when_ns, image_wait_ns);
		break;
	case COMP_TARGET_TIMING_POINT_SUBMIT_BEGIN:
		u_pc_mark_point(cts->upc, U_TIMING_POINT_SUBMIT_BEGIN, cts->current_frame_id, when_ns, image_wait_ns);
		break;
	case COMP_TARGET_TIMING_POINT_SUBMIT_END:
		u_pc_mark_point(cts->upc, U_TIMING_POINT_SUBMIT_END, cts->current_frame_id, when_ns, image_wait_ns);
		break;
	default: assert(false);
	}
}

static VkResult
comp_target_swapchain_update_timings(struct comp_target *ct)
{
	COMP_TRACE_MARKER();

	struct comp_target_swapchain *cts = (struct comp_target_swapchain *)ct;

	VkResult timing_result = do_update_timings_google_display_timing(cts);
	if (timing_result != VK_SUCCESS) {
		return timing_result;
	}
	timing_result = do_update_timings_vblank_thread(cts);
	if (timing_result != VK_SUCCESS || cts->swapchain.handle == VK_NULL_HANDLE) {
		return timing_result;
	}
	bool trace = debug_get_bool_option_a081_frame_timing();
#if defined(VK_EXT_display_control) && defined(VK_EXT_display_surface_counter)
	if (trace || ct->c->direct_atw) {
		if (cts->surface.surface_counter_flags & VK_SURFACE_COUNTER_VBLANK_BIT_EXT) {
			uint64_t counter;
			struct vk_bundle *vk = get_vk(cts);
			VkResult result = vk->vkGetSwapchainCounterEXT(vk->device, cts->swapchain.handle,
			                                               VK_SURFACE_COUNTER_VBLANK_BIT_EXT, &counter);
			VK_CHK_AND_RET(result, "vkGetSwapchainCounterEXT");
			ct->has_vblank_counter = true;
			ct->vblank_counter = counter;
			if (trace) fprintf(stderr, "COMP_DISPLAY_COUNTER count=%" PRIu64 " observed_ns=%" PRIu64 "\n",
			        counter, (uint64_t)os_monotonic_get_ns());
		}
	}
#endif
#ifdef VK_KHR_present_wait
	bool feedback = uses_fifo_phase_feedback(cts);
	if (trace || feedback) {
		for (uint32_t i = 0; i < ct->image_count; ++i) {
			struct comp_target_image *image = &ct->images[i];
			if (!image->observed_present_id) {
				continue;
			}
			struct vk_bundle *vk = get_vk(cts);
			int64_t before = os_monotonic_get_ns();
			VkResult result = vk->vkWaitForPresentKHR(vk->device, cts->swapchain.handle,
			                                         image->observed_present_id, 0);
			if (result == VK_TIMEOUT) {
				image->present_lower_bound_ns = before;
				continue;
			}
			if (result != VK_SUCCESS && result != VK_SUBOPTIMAL_KHR) {
				COMP_ERROR(ct->c, "Polling present ID %" PRIu64 ": %s", image->observed_present_id,
				           vk_result_string(result));
				return result;
			}
			int64_t upper_ns = os_monotonic_get_ns();
			if (feedback) {
				cts->upc->present_bounds(cts->upc, image->observed_present_id, image->present_lower_bound_ns,
				                         upper_ns);
			}
			if (trace) {
				fprintf(stderr, "COMP_PRESENT_OBSERVED id=%" PRIu64 " lower_ns=%" PRId64
				                " upper_ns=%" PRId64 "\n", image->observed_present_id, image->present_lower_bound_ns,
				        upper_ns);
			}
			image->observed_present_id = 0;
		}
	}
#endif
	return VK_SUCCESS;
}

static void
comp_target_swapchain_begin_session(struct comp_target *ct)
{
	struct comp_target_swapchain *cts = (struct comp_target_swapchain *)ct;
	// Deferred targets create their first pacer with their first swapchain.
	if (cts->upc && cts->upc->begin_session) {
		cts->upc->begin_session(cts->upc);
	}
}

static void
comp_target_swapchain_gpu_complete(struct comp_target *ct, int64_t frame_id, int64_t submit_ns, int64_t complete_ns)
{
	struct comp_target_swapchain *cts = (struct comp_target_swapchain *)ct;
	if (cts->upc->gpu_complete) {
		cts->upc->gpu_complete(cts->upc, frame_id, submit_ns, complete_ns);
	}
}

static void
comp_target_swapchain_info_gpu(
    struct comp_target *ct, int64_t frame_id, int64_t gpu_start_ns, int64_t gpu_end_ns, int64_t when_ns)
{
	COMP_TRACE_MARKER();

	struct comp_target_swapchain *cts = (struct comp_target_swapchain *)ct;

	u_pc_info_gpu(cts->upc, frame_id, gpu_start_ns, gpu_end_ns, when_ns);
}


/*
 *
 * 'Exported' functions.
 *
 */

void
comp_target_swapchain_override_extents(struct comp_target_swapchain *cts, VkExtent2D extent)
{
	VkExtent2D old = cts->override.extent;

	COMP_INFO(                                                                  //
	    cts->base.c,                                                            //
	    "Target '%s' overrides compositor extents with (%ux%u) was (%ux%u %s)", //
	    cts->base.name,                                                         //
	    extent.width,                                                           //
	    extent.height,                                                          //
	    old.width,                                                              //
	    old.height,                                                             //
	    cts->override.compositor_extent ? "true" : "false");                    //

	cts->override.compositor_extent = true;
	cts->override.extent = extent;
}

void
comp_target_swapchain_cleanup(struct comp_target_swapchain *cts)
{
	struct vk_bundle *vk = get_vk(cts);

	// Thread if it has been started must be stopped first.
	if (cts->vblank.thread_running) {
		// Destroy also stops the thread.
		os_thread_helper_destroy(&cts->vblank.event_thread);
		cts->vblank.thread_running = false;
	}

	VkResult ret = wait_target_images(cts);
	if (ret != VK_SUCCESS && ret != VK_ERROR_DEVICE_LOST) {
		// No caller can recover this target after the void destructor returns.
		COMP_ERROR(cts->base.c, "Cannot release pending WSI resources: %s", vk_result_string(ret));
		abort();
	}
	destroy_target_images(cts);
	if (cts->swapchain.handle != VK_NULL_HANDLE) {
		vk->vkDestroySwapchainKHR(vk->device, cts->swapchain.handle, NULL);
	}

	if (cts->surface.handle != VK_NULL_HANDLE) {
		vk->vkDestroySurfaceKHR( //
		    vk->instance,        // instance
		    cts->surface.handle, // surface
		    NULL);               //
		cts->surface.handle = VK_NULL_HANDLE;
	}


	u_pc_destroy(&cts->upc);
}

static VkResult
comp_target_swapchain_queue_supports_present(struct comp_target *ct,
                                             struct vk_bundle_queue *queue,
                                             VkBool32 *out_supported)
{
	COMP_TRACE_MARKER();

	struct comp_target_swapchain *cts = (struct comp_target_swapchain *)ct;
	struct vk_bundle *vk = get_vk(cts);

	VkResult ret = vk->vkGetPhysicalDeviceSurfaceSupportKHR( //
	    vk->physical_device,                                 // physicalDevice
	    queue->family_index,                                 // queueFamilyIndex
	    cts->surface.handle,                                 // surface
	    out_supported);                                      // pSupported

	VK_CHK_AND_RET(ret, "vkGetPhysicalDeviceSurfaceSupportKHR");
	return VK_SUCCESS;
}

void
comp_target_swapchain_init_and_set_fnptrs(struct comp_target_swapchain *cts,
                                          enum comp_target_display_timing_usage timing_usage)
{
	cts->timing_usage = timing_usage;
	cts->base.check_ready = comp_target_swapchain_check_ready;
	cts->base.create_images = comp_target_swapchain_create_images;
	cts->base.has_images = comp_target_swapchain_has_images;
	cts->base.acquire = comp_target_swapchain_acquire_next_image;
	cts->base.present = comp_target_swapchain_present;
	cts->base.wait_for_present = comp_target_swapchain_wait_for_present;
	cts->base.calc_frame_pacing = comp_target_swapchain_calc_frame_pacing;
	cts->base.mark_timing_point = comp_target_swapchain_mark_timing_point;
	cts->base.update_timings = comp_target_swapchain_update_timings;
	cts->base.begin_session = comp_target_swapchain_begin_session;
	cts->base.gpu_complete = comp_target_swapchain_gpu_complete;
	cts->base.info_gpu = comp_target_swapchain_info_gpu;
	cts->base.queue_supports_present = comp_target_swapchain_queue_supports_present;

	os_thread_helper_init(&cts->vblank.event_thread);
}
