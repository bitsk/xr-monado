// SPDX-License-Identifier: BSL-1.0
#pragma once
#include "xrt/xrt_device.h"

// Sample identity, prediction and calibrated eye offsets from one tracker snapshot.
bool
a081_get_atw_views(struct xrt_device *xdev, int64_t target_ns, struct xrt_space_relation *head,
                   struct xrt_pose eyes[2], int64_t *sample_ns, uint64_t *packets);
