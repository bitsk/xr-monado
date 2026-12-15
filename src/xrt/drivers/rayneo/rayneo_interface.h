// SPDX-License-Identifier: BSL-1.0
#pragma once
#include "xrt/xrt_prober.h"

#define RAYNEO_VID 0x1bbb
#define RAYNEO_PID 0xaf50

int
rayneo_found(struct xrt_prober *xp, struct xrt_prober_device **devices, size_t count, size_t index,
             cJSON *config, struct xrt_device **out);
