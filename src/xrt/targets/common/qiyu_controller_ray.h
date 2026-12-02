// SPDX-License-Identifier: BSL-1.0
#pragma once
#include "xrt/xrt_device.h"

#ifdef __cplusplus
extern "C" {
#endif
struct qiyu_controller_ray {
	uint64_t received_ns, expires_ns;
	struct xrt_vec3 origin, direction;
	float trigger;
	struct xrt_pose grip, aim;
	bool controls_valid, secondary, thumb_click, back, stick_valid;
	float squeeze, stick[2];
};
bool
qiyu_read_physical_ray(struct xrt_device *dev, uint32_t side, uint64_t now, struct qiyu_controller_ray *out);
#ifdef __cplusplus
}
#endif
