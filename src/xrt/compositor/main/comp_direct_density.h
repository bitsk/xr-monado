// SPDX-License-Identifier: BSL-1.0
#pragma once

#include "xrt/vultra_direct.h"
#include "render/render_interface.h"

struct comp_direct_density
{
	VkImage image;
	VkDeviceMemory memory;
	VkImageView view;
	bool available;
};

VkResult
comp_direct_density_init(struct comp_direct_density *map, struct render_resources *r,
                         const struct vultra_direct_gpu *gpu, bool enabled);

void
comp_direct_density_fini(struct comp_direct_density *map, struct vk_bundle *vk);
