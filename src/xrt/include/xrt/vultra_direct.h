// SPDX-License-Identifier: BSL-1.0
#pragma once

#include <stdint.h>
#include <vulkan/vulkan_core.h>

#ifdef __cplusplus
extern "C" {
#endif

struct vultra_direct;

enum vultra_direct_target { VULTRA_KMS = 0, VULTRA_XCB = 1, VULTRA_KMS_ATW = 2, VULTRA_XCB_ATW = 3, VULTRA_DISABLE_FFR = 4, VULTRA_REALTIME = 8, VULTRA_AR = 16 };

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
	// One graphics subpass: sRGB scanout colour at attachment 0 and transient
	// D16 at attachment 1. Start with colour and depth clear values (depth 1).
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

// One measured aim and trigger from the same authenticated controller packet.
struct vultra_direct_controller_ray
{
	uint64_t received_ns, expires_ns;
	float origin[3], direction[3], trigger;
	struct vultra_direct_pose grip;
	float aim_orientation[4];
	uint32_t controls_valid;
	float squeeze, stick[2];
	uint32_t secondary, thumb_click, back, stick_valid;
};

// A live optical sample in the same recentered space as the controller rays.
// Distances are normalized by palm width. The trigger is the learned pinch.
struct vultra_direct_hand
{
	struct vultra_direct_controller_ray ray;
	uint32_t producer_pid;
	float thumb_index, thumb_middle;
	// Tip in scene metres and MCP-to-tip displacement. Zero axis for a curled finger.
	float index_tip[3], index_axis[3];
};

// Read one observation for both hands. Returns a bit per valid hand, or a
// negative error for an incompatible caller or unconfigured hand source.
int32_t
vultra_direct_read_hands(struct vultra_direct *d, uint32_t bytes, struct vultra_direct_hand hands[2]);

// Bit 0: supported on the native scanout format. Bit 1: density map attached.
uint32_t
vultra_direct_ffr_state(struct vultra_direct *d);

// Returns one for a fresh physical sample. XCB and unsupported devices always return zero.
VkRenderPass
vultra_direct_controller_pass(struct vultra_direct *d);

VkFramebuffer
vultra_direct_controller_target(struct vultra_direct *d, uint32_t image);

int32_t
vultra_direct_read_controller_actions(struct vultra_direct *d, uint32_t hand, uint32_t bytes, struct vultra_direct_controller_ray *out);

// Fresh physical Mode 1 system button, independent of optical controller tracking.
int32_t
vultra_direct_read_home(struct vultra_direct *d, uint32_t hand, uint64_t *observed_ns, uint32_t *pressed);

// Align the desktop's horizontal origin to the last raw head latch. Zero means retry with fresh tracking.
int32_t
vultra_direct_recenter(struct vultra_direct *d);

// Submit one physical hand pulse through the runtime's standard Touch output.
int32_t
vultra_direct_haptic(struct vultra_direct *d, uint32_t hand, float amplitude, uint32_t milliseconds);

enum vultra_projection_flags {
	VULTRA_PROJECTION_SOURCE_ALPHA = 1u,
	VULTRA_PROJECTION_STRAIGHT_ALPHA = 2u,
	VULTRA_PROJECTION_VIEW_SPACE = 4u, // Submission space. Returned poses are always in desktop space.
};
struct vultra_projection_eye {
	struct vultra_direct_pose pose;
	float tan_fov[4]; // left, right, up, down
	VkImageView color, depth; // 2D slice in SHADER_READ_ONLY_OPTIMAL. Depth may be null.
	float color_rect[4], depth_rect[4]; // signed normalized x, y, width, height (including flip)
	float min_depth, max_depth, near_z, far_z;
};
struct vultra_direct_projection {
	int64_t display_ns;
	uint64_t session_id;
	uint32_t flags;
	struct vultra_projection_eye eyes[2];
};
// Start the normal OpenXR IPC endpoint on the existing physical device and graphics queue.
int32_t
vultra_direct_start_clients(struct vultra_direct *d);
int32_t
vultra_direct_start_replay_clients(struct vultra_direct *d);

int32_t
vultra_direct_replay_head(struct vultra_direct *d, const struct vultra_direct_pose *pose, int64_t stamp);

int32_t
vultra_direct_exit_session(struct vultra_direct *d, uint64_t session);

// Base session for the acquired frame, or zero if the desktop is visible.
uint64_t
vultra_direct_opaque_session(struct vultra_direct *d);

// CPU array valid throughout this acquired frame. Its VkImageViews remain alive through GPU completion.
int32_t
vultra_direct_projections(struct vultra_direct *d, const struct vultra_direct_projection **layers, uint32_t *count);

// All handles are borrowed. Use one render thread throughout. KMS requires the DMA-BUF
// import extensions. XCB is an explicitly selected host validation target.
int32_t
vultra_direct_open(enum vultra_direct_target target, const VkDebugUtilsMessengerCreateInfoEXT *validation,
                   struct vultra_direct **out, struct vultra_direct_gpu *gpu);

// AR DP returns a borrowed DRM lease and its exact Vulkan mode. The caller
// must duplicate the descriptor before retaining it beyond this call.
int32_t
vultra_direct_ar_lease(struct vultra_direct *d, uint32_t *connector, uint32_t *refresh_millihz);

// Available on the ATW targets only. The borrowed WSI image is valid between
// begin and present. After a transfer the caller must restore PRESENT_SRC_KHR.
struct vultra_direct_scanout {
	VkImage image;
	int64_t completed_frame, completed_ns;
	uint64_t completed_gpu_ns;
	uint64_t vblank_counter;
	uint32_t has_gpu_time, has_vblank_counter;
	int64_t sensor_sample_ns;
	uint64_t tracker_packets;
	int64_t physical_period_ns;
};
int32_t
vultra_direct_scanout(struct vultra_direct *d, struct vultra_direct_scanout *out);

// Freeze the current acquired OpenXR image leases during a segmented scene
// render. Prediction feedback continues for clients on every physical scan.
void
vultra_direct_hold_inputs(struct vultra_direct *d, uint32_t hold);

// Colour-only DONT_CARE target. The caller must write every pixel of this swapchain image.
int32_t
vultra_direct_overwrite_target(struct vultra_direct *d, uint32_t image, VkRenderPass *pass, VkFramebuffer *fb);

// The host-owned X11 window ID remains valid until close. Only available on XCB.
int32_t
vultra_direct_xcb_window(struct vultra_direct *d, uint32_t *out_window);

// The previous submission using frame.slot has completed when this returns.
int32_t
vultra_direct_begin(struct vultra_direct *d, struct vultra_direct_frame *frame);

// Wait for this acquired frame's late pose latch, once, without sampling any pose.
int32_t
vultra_direct_prepare_latch(struct vultra_direct *d);

// Report the head relation flags, including a stale/untracked pose. Eye transforms
// are written only when the driver provides a valid tracked orientation.
int32_t
vultra_direct_latch(struct vultra_direct *d, struct vultra_direct_pose eyes[2], uint32_t *relation_flags);

// Camera capture time in CLOCK_MONOTONIC. Only exact or interpolated recorded samples
// supply tracking flags. Unsupported devices return an error; insufficient history gives flags=0.
int32_t
vultra_direct_views_at(struct vultra_direct *d, int64_t monotonic_ns, struct vultra_direct_pose eyes[2],
                       uint32_t *relation_flags);

// cmd is recording outside of any render pass. The caller records one graphics pass
// into the selected framebuffer for frame.image_index before present. Optional binary sync-file semaphores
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
