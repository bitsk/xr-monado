// SPDX-License-Identifier: BSL-1.0
#include "comp_direct_density.h"
#include "vk/vk_cmd_pool.h"

#include <float.h>
#include <math.h>
#include <string.h>

// Conservative per-triangle optical bound. Every fragment inside a calibrated
// mesh triangle interpolates between these tangent-space endpoints, for each
// colour independently. Promote the entire overlapping density texel whenever
// any part of the triangle might reach the higher resolution reading region.
static bool
fill_map(uint8_t *pixels, VkExtent2D extent, VkExtent2D texel, const struct vultra_direct_gpu *gpu)
{
	const float inner = tanf(22.0f * 0.01745329252f), outer = tanf(38.0f * 0.01745329252f);
	memset(pixels, 63, 2 * (size_t)extent.width * extent.height);
	for (size_t eye = 0; eye < 2; eye++) {
		const struct vultra_direct_eye *e = &gpu->eyes[eye];
		if (e->index_count < 3 || (uint64_t)e->first_index + e->index_count > gpu->index_count) return false;
		const uint32_t *strip = gpu->indices + e->first_index;
		for (size_t t = 2; t < e->index_count; t++) {
			const uint32_t *idx = strip + t - 2;
			if (idx[0] == idx[1] || idx[0] == idx[2] || idx[1] == idx[2]) continue;
			float low[2] = {FLT_MAX, FLT_MAX}, high[2] = {-FLT_MAX, -FLT_MAX};
			float uv_min[2] = {FLT_MAX, FLT_MAX}, uv_max[2] = {-FLT_MAX, -FLT_MAX};
			for (size_t k = 0; k < 3; k++) {
				if (idx[k] >= gpu->vertex_count) return false;
				const float *v = gpu->vertices + 8 * idx[k];
				for (size_t axis = 0; axis < 2; axis++) {
					float ndc = e->rotation[axis] * v[0] + e->rotation[2 + axis] * v[1];
					float screen = e->viewport[axis] + (ndc + 1.f) * .5f * e->viewport[2 + axis];
					low[axis] = fminf(low[axis], screen);
					high[axis] = fmaxf(high[axis], screen);
					for (size_t c = 0; c < 3; c++) {
						float tangent = e->tan_fov[2 * axis] + v[2 + 2*c + axis] *
						    (e->tan_fov[2 * axis + 1] - e->tan_fov[2 * axis]);
						if (!isfinite(tangent) || !isfinite(screen)) return false;
						uv_min[axis] = fminf(uv_min[axis], tangent);
						uv_max[axis] = fmaxf(uv_max[axis], tangent);
					}
				}
			}
			float dx = fmaxf(0, fmaxf(uv_min[0], -uv_max[0]));
			float dy = fmaxf(0, fmaxf(uv_min[1], -uv_max[1]));
			float rr = dx*dx + dy*dy;
			uint8_t density = rr <= inner*inner ? 255 : rr <= outer*outer ? 127 : 63;
			int x0 = fmaxf(0, floorf(low[0] / texel.width));
			int y0 = fmaxf(0, floorf(low[1] / texel.height));
			int x1 = fminf(extent.width - 1, floorf(high[0] / texel.width));
			int y1 = fminf(extent.height - 1, floorf(high[1] / texel.height));
			for (int y = y0; y <= y1; y++) {
				for (int x = x0; x <= x1; x++) {
					uint8_t *p = &pixels[2 * ((size_t)y * extent.width + x)];
					if (p[0] < density) p[0] = p[1] = density;
				}
			}
		}
	}
	return true;
}

VkResult
comp_direct_density_init(struct comp_direct_density *map, struct render_resources *r,
                         const struct vultra_direct_gpu *gpu, bool enabled)
{
	struct vk_bundle *vk = r->vk;
	if (!vk->features.direct_density_map) return VK_SUCCESS;
	const VkFormat format = VK_FORMAT_R8G8_UNORM;
	const VkImageUsageFlags usage = VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_FRAGMENT_DENSITY_MAP_BIT_EXT;
	VkPhysicalDeviceImageFormatInfo2 info = {.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_IMAGE_FORMAT_INFO_2,
	                                         .format = format, .type = VK_IMAGE_TYPE_2D,
	                                         .tiling = VK_IMAGE_TILING_OPTIMAL, .usage = usage};
	VkImageFormatProperties2 props = {.sType = VK_STRUCTURE_TYPE_IMAGE_FORMAT_PROPERTIES_2};
	if (vk->vkGetPhysicalDeviceImageFormatProperties2(vk->physical_device, &info, &props) != VK_SUCCESS)
		return VK_SUCCESS;
	VkPhysicalDeviceFragmentDensityMapPropertiesEXT density = {
	    .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FRAGMENT_DENSITY_MAP_PROPERTIES_EXT};
	VkPhysicalDeviceProperties2 properties = {.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2, .pNext = &density};
	vk->vkGetPhysicalDeviceProperties2(vk->physical_device, &properties);
	VkExtent2D texel = density.minFragmentDensityTexelSize;
	// Use the finest supported power-of-two texel. For ceil(framebuffer/min)
	// map dimensions the spec's rounded framebuffer/map ratio clamps to min.
	if (!texel.width || !texel.height || (texel.width & (texel.width - 1)) ||
	    (texel.height & (texel.height - 1))) return VK_SUCCESS;
	VkExtent2D extent = {(gpu->extent.width + texel.width - 1) / texel.width,
	                     (gpu->extent.height + texel.height - 1) / texel.height};
	if (extent.width > props.imageFormatProperties.maxExtent.width ||
	    extent.height > props.imageFormatProperties.maxExtent.height) return VK_SUCCESS;
	map->available = true;
	if (!enabled) return VK_SUCCESS;

	struct render_buffer staging = {0};
	VkDeviceSize bytes = (VkDeviceSize)extent.width * extent.height * 2;
	VkResult ret = render_buffer_init(vk, &staging, VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
	                                  VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, bytes);
	if (ret != VK_SUCCESS) return ret;
	ret = render_buffer_map(vk, &staging);
	if (ret != VK_SUCCESS) goto done;
	bool valid = fill_map(staging.mapped, extent, texel, gpu);
	render_buffer_unmap(vk, &staging);
	if (!valid) {
		ret = VK_ERROR_INITIALIZATION_FAILED;
		goto done;
	}
	ret = vk_create_image_simple(vk, extent, format, usage, &map->memory, &map->image);
	if (ret != VK_SUCCESS) goto done;
	VkImageSubresourceRange range = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
	ret = vk_create_view(vk, map->image, VK_IMAGE_VIEW_TYPE_2D, format, range, &map->view);
	if (ret != VK_SUCCESS) goto done;
	// Direct never initializes the generic distortion compositor. One
	// transient pool covers the upload, then its fence retires it at startup.
	struct vk_cmd_pool upload = {0};
	struct vk_cmd_pool *pool = &upload;
	ret = vk_cmd_pool_init(vk, pool, VK_COMMAND_POOL_CREATE_TRANSIENT_BIT);
	if (ret != VK_SUCCESS) goto done;
	VkCommandBuffer cmd;
	vk_cmd_pool_lock(pool);
	ret = vk_cmd_pool_create_and_begin_cmd_buffer_locked(vk, pool, VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT, &cmd);
	if (ret == VK_SUCCESS) {
		vk_cmd_image_barrier_locked(vk, cmd, map->image, 0, VK_ACCESS_TRANSFER_WRITE_BIT, VK_IMAGE_LAYOUT_UNDEFINED,
		                            VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
		                            VK_PIPELINE_STAGE_TRANSFER_BIT, range);
		VkBufferImageCopy copy = {
		    .imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1},
		    .imageExtent = {extent.width, extent.height, 1}};
		vk->vkCmdCopyBufferToImage(cmd, staging.buffer, map->image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &copy);
		vk_cmd_image_barrier_locked(vk, cmd, map->image, VK_ACCESS_TRANSFER_WRITE_BIT,
		                            VK_ACCESS_HOST_READ_BIT | VK_ACCESS_FRAGMENT_DENSITY_MAP_READ_BIT_EXT,
		                            VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_FRAGMENT_DENSITY_MAP_OPTIMAL_EXT,
		                            VK_PIPELINE_STAGE_TRANSFER_BIT,
		                            VK_PIPELINE_STAGE_HOST_BIT | VK_PIPELINE_STAGE_FRAGMENT_DENSITY_PROCESS_BIT_EXT, range);
		// Static maps may be read by the host at vkCmdBeginRenderPass.
		ret = vk_cmd_pool_end_submit_wait_and_free_cmd_buffer_locked(vk, pool, cmd);
	}
	vk_cmd_pool_unlock(pool);
	vk_cmd_pool_destroy(vk, pool);
done:
	render_buffer_fini(vk, &staging);
	return ret;
}

void
comp_direct_density_fini(struct comp_direct_density *map, struct vk_bundle *vk)
{
	vk->vkDestroyImageView(vk->device, map->view, NULL);
	vk->vkDestroyImage(vk->device, map->image, NULL);
	vk->vkFreeMemory(vk->device, map->memory, NULL);
	*map = (struct comp_direct_density){0};
}
