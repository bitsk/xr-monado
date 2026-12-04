/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef XROS_QSP1_H
#define XROS_QSP1_H

#include <stdbool.h>
#include <stdint.h>
#include <vulkan/vulkan.h>

#ifdef __cplusplus
extern "C" {
#endif

struct xros_qsp1_frame
{
    uint64_t view, sampler;
    uint64_t received_ns[2];
    uint32_t image_extent[2];
    float intrinsics[2][4];
    float distortion[2][4];
    float camera_from_view[2][3][3];
    float gains[3];
};

/* Image handles belong to the supplied device. When fresh, the image is a
 * SHADER_READ_ONLY_OPTIMAL linear RGBA8 picture with left/right eyes side by side.
 * Only a local trusted compositor can read the root-owned calibration and tap. */
void *xros_qsp1_create(PFN_vkGetInstanceProcAddr gpa, uint64_t instance, uint64_t physical,
                       uint64_t device, uint32_t family, const char *config_path);
void xros_qsp1_visible(void *camera, bool visible);
bool xros_qsp1_requested(void *camera);
/* Classified from the last decoded stereo pair, before UI composition. */
bool xros_qsp1_dim(const void *camera);

/* Record camera decode before the display pass. The previous use of slot must
 * have completed. Returns 1 for a fresh pair, 0 for closed or stale, -1 on error. */
int32_t xros_qsp1_prepare(void *camera, uint64_t command, uint32_t slot, struct xros_qsp1_frame *frame);

/* The compositor must retire both in-flight slots before destroying the source. */
void xros_qsp1_destroy(void *camera);

#ifdef __cplusplus
}
#endif
#endif
