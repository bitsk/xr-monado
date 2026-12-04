// SPDX-License-Identifier: BSL-1.0
// A read-only subscriber to the existing hardware producer.
#include "xrt/xrt_device.h"
#include "os/os_time.h"

#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>

extern struct xrt_device *a081_create(void);
extern bool a081_qvr_latest_pose(struct xrt_device *, struct xrt_space_relation *, int64_t *);

int
main(int argc, char **argv)
{
	char *end;
	if (argc != 2) {
		fprintf(stderr, "usage: qiyu-pose-observe active-display-interval-ns\n");
		return 2;
	}
	errno = 0;
	int64_t period = strtoimax(argv[1], &end, 10);
	if (errno || *end || period <= 0 || period > INT64_C(1000000000)) {
		fprintf(stderr, "invalid display interval: %s\n", argv[1]);
		return 2;
	}
	struct xrt_device *device = a081_create();
	if (device == NULL) {
		return 1;
	}
	device->set_display_interval(device, period);
	const int64_t finish = os_monotonic_get_ns() + INT64_C(30000000000);
	unsigned paired = 0, changed = 0, invalid = 0;
	puts("query_ns,target_ns,sample_ns,body_flags,head_flags,bqx,bqy,bqz,bqw,wx,wy,wz,hqx,hqy,hqz,hqw");
	while ((int64_t)os_monotonic_get_ns() < finish) {
		struct xrt_space_relation body, head, after;
		int64_t sample_ns, after_ns;
		bool have_body = a081_qvr_latest_pose(device, &body, &sample_ns);
		int64_t query = os_monotonic_get_ns();
		int64_t target = query + period;
		xrt_result_t result = xrt_device_get_tracked_pose(device, XRT_INPUT_GENERIC_HEAD_POSE, target, &head);
		bool have_after = a081_qvr_latest_pose(device, &after, &after_ns);
		if (result != XRT_SUCCESS) {
			fprintf(stderr, "native head query: %d\n", result);
			xrt_device_destroy(&device);
			return 1;
		}
		if (!have_body || !have_after || !(body.relation_flags & XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT)) {
			++invalid;
		} else if (sample_ns != after_ns) {
			++changed;
		} else {
			const struct xrt_quat b = body.pose.orientation, h = head.pose.orientation;
			const struct xrt_vec3 w = body.angular_velocity;
			printf("%" PRId64 ",%" PRId64 ",%" PRId64 ",%u,%u,"
			       "%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n",
			       query, target, sample_ns, (unsigned)body.relation_flags, (unsigned)head.relation_flags,
			       b.x, b.y, b.z, b.w, w.x, w.y, w.z, h.x, h.y, h.z, h.w);
			++paired;
		}
		os_nanosleep(INT64_C(4000000));
	}
	xrt_device_destroy(&device);
	fprintf(stderr, "paired=%u changed_during_query=%u invalid=%u\n", paired, changed, invalid);
	return paired && fflush(stdout) == 0 ? 0 : 1;
}
