// SPDX-License-Identifier: GPL-3.0-or-later
#include "qsp1.h"

extern "C" {
void *xros_direct_camera_create(PFN_vkGetInstanceProcAddr, uint64_t, uint64_t, uint64_t, uint32_t, const char *);
void xros_direct_camera_visible(void *, bool);
bool xros_direct_camera_requested(void *);
bool xros_direct_camera_dim(const void *);
int32_t xros_direct_camera_prepare(void *, uint64_t, uint32_t, struct xros_qsp1_frame *);
void xros_direct_camera_destroy(void *);
}

extern "C" __attribute__((visibility("default"))) void *
xros_qsp1_create(PFN_vkGetInstanceProcAddr gpa, uint64_t instance, uint64_t physical,
                  uint64_t device, uint32_t family, const char *config_path)
{
    return xros_direct_camera_create(gpa, instance, physical, device, family, config_path);
}

extern "C" __attribute__((visibility("default"))) void
xros_qsp1_visible(void *camera, bool visible)
{
    xros_direct_camera_visible(camera, visible);
}

extern "C" __attribute__((visibility("default"))) bool
xros_qsp1_requested(void *camera)
{
    return xros_direct_camera_requested(camera);
}

extern "C" __attribute__((visibility("default"))) bool
xros_qsp1_dim(const void *camera)
{
    return xros_direct_camera_dim(camera);
}

extern "C" __attribute__((visibility("default"))) int32_t
xros_qsp1_prepare(void *camera, uint64_t command, uint32_t slot, struct xros_qsp1_frame *frame)
{
    return xros_direct_camera_prepare(camera, command, slot, frame);
}

extern "C" __attribute__((visibility("default"))) void
xros_qsp1_destroy(void *camera)
{
    xros_direct_camera_destroy(camera);
}
