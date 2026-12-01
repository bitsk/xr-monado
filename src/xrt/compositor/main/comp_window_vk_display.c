// Copyright 2019-2021, Collabora, Ltd.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Direct mode on PLATFORM_DISPLAY_KHR code.
 * @author Christoph Haag <christoph.haag@collabora.com>
 * @author Lubosz Sarnecki <lubosz.sarnecki@collabora.com>
 * @author Jakob Bornecrantz <jakob@collabora.com>
 * @ingroup comp_main
 */

#include "util/u_misc.h"

#include "main/comp_window_direct.h"

/*
 *
 * Forward declare functions
 *
 */

static void
comp_window_vk_display_destroy(struct comp_target *ct);

static bool
comp_window_vk_display_init(struct comp_target *ct);

static bool
comp_window_vk_display_init_swapchain(struct comp_target *ct, uint32_t width, uint32_t height);


/*
 *
 * Functions.
 *
 */

static inline struct vk_bundle *
get_vk(struct comp_target *ct)
{
	return &ct->c->base.vk;
}

static void
_flush(struct comp_target *ct)
{
	(void)ct;
}

static void
_update_window_title(struct comp_target *ct, const char *title)
{
	(void)ct;
	(void)title;
}

struct comp_target *
comp_window_vk_display_create(struct comp_compositor *c)
{
	struct comp_target_swapchain *w = U_TYPED_CALLOC(struct comp_target_swapchain);
	if (w == NULL) return NULL;

	comp_target_swapchain_init_and_set_fnptrs(w, COMP_TARGET_USE_DISPLAY_PHASE);

	w->base.name = "VkDisplayKHR";
	w->display = VK_NULL_HANDLE;
	w->base.destroy = comp_window_vk_display_destroy;
	w->base.flush = _flush;
	w->base.init_pre_vulkan = comp_window_vk_display_init;
	w->base.init_post_vulkan = comp_window_vk_display_init_swapchain;
	w->base.set_title = _update_window_title;
	w->base.c = c;

	return &w->base;
}

static void
comp_window_vk_display_destroy(struct comp_target *ct)
{
	comp_target_swapchain_cleanup((struct comp_target_swapchain *)ct);
	free(ct);
}

static void
print_found_displays(struct comp_compositor *c, struct VkDisplayPropertiesKHR *display_props, uint32_t display_count)
{
	COMP_ERROR(c, "== Found Displays ==");
	for (uint32_t i = 0; i < display_count; i++) {
		struct VkDisplayPropertiesKHR *p = &display_props[i];

		COMP_ERROR(c, "[%d] %s with resolution %dx%d, dims %dx%d", i, p->displayName,
		           p->physicalResolution.width, p->physicalResolution.height, p->physicalDimensions.width,
		           p->physicalDimensions.height);
	}
}

static bool
comp_window_vk_display_init(struct comp_target *ct)
{
	struct comp_target_swapchain *cts = (struct comp_target_swapchain *)ct;
	struct vk_bundle *vk = get_vk(ct);
	VkDisplayPropertiesKHR *display_props = NULL;
	uint32_t display_count = 0;
	VkResult ret;

	if (vk->instance == VK_NULL_HANDLE) {
		COMP_ERROR(ct->c, "Vulkan not initialized before vk display init!");
		return false;
	}

	// Get a list of attached displays.
	ret = vk_enumerate_physical_device_display_properties( //
	    vk,                                                //
	    vk->physical_device,                               //
	    &display_count,                                    //
	    &display_props);                                   //
	if (ret != VK_SUCCESS) {
		CVK_ERROR(ct->c, "vk_enumerate_physical_device_display_properties", "Failed to get display properties",
		          ret);
		return false;
	}

	if (display_count == 0) {
		COMP_ERROR(ct->c, "No Vulkan displays found.");
		return false;
	}

	int index = ct->c->settings.vk_display;
	if (index == -1 && display_count == 1) index = 0;
	if (index < 0 || (uint32_t)index >= display_count) {
		COMP_ERROR(ct->c, "Cannot select Vulkan display %d from %u displays", index, display_count);
		print_found_displays(ct->c, display_props, display_count);
		free(display_props);
		return false;
	}
	const VkDisplayPropertiesKHR *selected = &display_props[index];
	cts->display = selected->display;
	comp_target_swapchain_override_extents(cts, selected->physicalResolution);
	COMP_INFO(ct->c, "Using Vulkan display %d: %s", index, selected->displayName);
	free(display_props);
	return true;
}

static bool
init_swapchain(struct comp_target_swapchain *cts, VkDisplayKHR display, uint32_t width, uint32_t height)
{
	VkResult ret;

	ret = comp_window_direct_create_surface(cts, display, width, height);
	if (ret != VK_SUCCESS) {
		COMP_ERROR(cts->base.c, "Failed to create surface! '%s'", vk_result_string(ret));
		return false;
	}

	return true;
}

static bool
comp_window_vk_display_init_swapchain(struct comp_target *ct, uint32_t width, uint32_t height)
{
	struct comp_target_swapchain *cts = (struct comp_target_swapchain *)ct;

	return init_swapchain(cts, cts->display, width, height);
}


/*
 *
 * Factory
 *
 */

static const char *instance_extensions[] = {
    VK_KHR_DISPLAY_EXTENSION_NAME,
};

static bool
detect(const struct comp_target_factory *ctf, struct comp_compositor *c)
{
	return false;
}

static bool
create_target(const struct comp_target_factory *ctf, struct comp_compositor *c, struct comp_target **out_ct)
{
	struct comp_target *ct = comp_window_vk_display_create(c);
	if (ct == NULL) {
		return false;
	}

	*out_ct = ct;

	return true;
}

const struct comp_target_factory comp_target_factory_vk_display = {
    .name = "Vulkan Display Direct-Mode",
    .identifier = "vk_display",
    .requires_vulkan_for_create = true,
    .is_deferred = false,
    .required_instance_version = 0,
    .required_instance_extensions = instance_extensions,
    .required_instance_extension_count = ARRAY_SIZE(instance_extensions),
    .optional_device_extensions = NULL,
    .optional_device_extension_count = 0,
    .detect = detect,
    .create_target = create_target,
};
