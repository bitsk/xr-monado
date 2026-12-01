// SPDX-License-Identifier: BSL-1.0
#pragma once

#include <stdint.h>
#include <vulkan/vulkan_core.h>

#ifdef __cplusplus
extern "C" {
#endif

struct vultra_direct;

enum vultra_direct_target { VULTRA_KMS = 0, VULTRA_XCB = 1 };

struct vultra_direct_eye
{
	uint32_t viewport[4]; // panel x, y, width, height
	float rotation[4];   // column-major mesh -> panel rotation
	float tan_fov[4];    // left, right, up, down
	uint32_t first_index, index_count;
};

struct vultra_direct_gpu
{
	VkInstance instance;
	VkPhysicalDevice physical_device;
	VkDevice device;
	VkQueue queue;
	uint32_t queue_family, image_count, slot_count;
	VkFormat format;
	VkExtent2D extent;
	VkRenderPass render_pass;
	const float *vertices; // borrowed until close, position.xy + R/G/B UV
	const uint32_t *indices;
	uint32_t vertex_count, index_count;
	struct vultra_direct_eye eyes[2];
	float anisotropy;
	uint32_t external_images;
	uint32_t position_tracking_supported;
};

struct vultra_direct_frame
{
	VkCommandBuffer cmd;
	VkFramebuffer framebuffer;
	uint32_t slot, image_index;
	int64_t frame_id, predicted_display_ns, display_period_ns;
};

struct vultra_direct_pose
{
	float orientation[4]; // x,y,z,w
	float position[3];
};

// All handles are borrowed. Use one render thread throughout. KMS requires the DMA-BUF
// import extensions. XCB is an explicitly selected host validation target.
int32_t
vultra_direct_open(enum vultra_direct_target target, const VkDebugUtilsMessengerCreateInfoEXT *validation,
                   struct vultra_direct **out, struct vultra_direct_gpu *gpu);

// The previous submission using frame.slot has completed when this returns.
int32_t
vultra_direct_begin(struct vultra_direct *d, struct vultra_direct_frame *frame);

// Report the head relation flags, including a stale/untracked pose. Eye transforms
// are written only when the driver provides a valid tracked orientation.
int32_t
vultra_direct_latch(struct vultra_direct *d, struct vultra_direct_pose eyes[2], uint32_t *relation_flags);

// cmd is recording outside of any render pass. The caller records one graphics pass
// into frame.framebuffer before present. Optional binary sync-file semaphores
// bracket external image sampling. Their lifetime extends through GPU slot retirement.
int32_t
vultra_direct_present(struct vultra_direct *d, uint32_t acquire_count, const VkSemaphore *acquires,
                      uint32_t release_count, const VkSemaphore *releases);

int32_t
vultra_direct_drain(struct vultra_direct *d);

void
vultra_direct_close(struct vultra_direct *d);

#ifdef __cplusplus
}
#endif
