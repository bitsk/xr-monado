// SPDX-License-Identifier: BSL-1.0
#pragma once
#include "xrt/vultra_direct.h"

#ifdef __cplusplus
extern "C" {
#endif
struct optical_reader;
struct xrt_pose;

struct optical_reader *
optical_reader_create(const char *socket_path);

int32_t
optical_reader_sample(struct optical_reader *reader, const struct xrt_pose *scene, struct vultra_direct_hand hands[2]);

void
optical_reader_destroy(struct optical_reader *reader);
#ifdef __cplusplus
}
#endif
