// SPDX-License-Identifier: BSL-1.0
#include "rayneo_interface.h"
#include "../glasses/glasses.h"
#include "os/os_threading.h"
#include "util/u_logging.h"
#include <hidapi.h>
#include <string.h>

struct rayneo
{
	struct xrt_device base;
	hid_device *hid;
	struct os_thread_helper reader;
	struct glasses_tracking tracking;
	bool started_imu;
};

// USB HID output reports are unnumbered. HIDAPI needs the leading zero.
static bool
command(struct rayneo *r, uint8_t id)
{
	uint8_t report[65] = {0, 0x66, id};
	return hid_write(r->hid, report, sizeof(report)) == sizeof(report);
}

static uint32_t
word(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static float
scalar(const uint8_t *p)
{
	uint32_t bits = word(p);
	float v;
	memcpy(&v, &bits, sizeof(v));
	return v;
}

static void *
read_imu(void *ptr)
{
	struct rayneo *r = ptr;
	uint32_t last = 0;
	uint64_t ticks = 0;
	while (os_thread_helper_is_running(&r->reader)) {
		uint8_t report[64];
		int n = hid_read_timeout(r->hid, report, sizeof(report), 20);
		if (n < 0) {
			U_LOG_E("RayNeo HID reader disconnected");
			break;
		}
		if (n != 64 || report[0] != 0x99 || report[1] != 0x65) continue;
		// 100 us ticks, including wrap. Repeated timestamps are not new poses.
		uint32_t now = word(report + 40);
		uint32_t delta = now - last;
		if (ticks && (delta == 0 || delta > INT32_MAX)) continue;
		ticks += delta;
		last = now;
		struct xrt_vec3 acc = {scalar(report + 4), scalar(report + 8), scalar(report + 12)};
		struct xrt_vec3 gyro = {scalar(report + 16), scalar(report + 20), scalar(report + 24)};
		math_vec3_scalar_mul((float)M_PI / 180.f, &gyro);
		glasses_push(&r->tracking, ticks * 100000, 500.f, acc, gyro);
	}
	return NULL;
}

static xrt_result_t
pose(struct xrt_device *dev, enum xrt_input_name name, int64_t at, struct xrt_space_relation *out)
{
	return glasses_pose(&((struct rayneo *)dev)->tracking, name, at, out);
}

static void
destroy(struct xrt_device *dev)
{
	struct rayneo *r = (struct rayneo *)dev;
	os_thread_helper_destroy(&r->reader);
	if (r->started_imu && !command(r, 2)) U_LOG_E("RayNeo IMU stop failed");
	hid_close(r->hid);
	glasses_close(&r->tracking);
	u_device_free(dev);
}

static bool
configure(struct rayneo *r)
{
	if (!command(r, 0)) return false;
	int64_t end = os_monotonic_get_ns() + U_TIME_1S_IN_NS;
	while (os_monotonic_get_ns() < end) {
		uint8_t info[64];
		int n = hid_read_timeout(r->hid, info, sizeof(info), 50);
		if (n < 0) return false;
		if (n != 64 || info[0] != 0x99 || info[1] != 0xc8 || info[8] != 0) continue;
		unsigned hz = info[40];
		if (!hz || info[43] > 1 || info[22] > 1) return false;
		if (!glasses_display(&r->base, info[43] == 1, 47.f, hz)) return false;
		if (!info[22]) {
			if (!command(r, 1)) return false;
			r->started_imu = true;
		}
		return true;
	}
	return false;
}

int
rayneo_found(struct xrt_prober *xp, struct xrt_prober_device **devices, size_t count, size_t index,
             cJSON *config, struct xrt_device **out)
{
	for (size_t i = 0; i < count; i++) {
		if (i != index && devices[i]->vendor_id == RAYNEO_VID && devices[i]->product_id == RAYNEO_PID) {
			U_LOG_E("Multiple RayNeo glasses connected");
			return 0;
		}
	}
	hid_device *hid = hid_open(RAYNEO_VID, RAYNEO_PID, NULL);
	if (!hid) {
		U_LOG_E("Cannot open RayNeo USB HID");
		return 0;
	}
	struct rayneo *r = U_DEVICE_ALLOCATE(struct rayneo, U_DEVICE_ALLOC_HMD | U_DEVICE_ALLOC_TRACKING_NONE, 1, 0);
	r->hid = hid;
	r->base.name = XRT_DEVICE_GENERIC_HMD;
	r->base.device_type = XRT_DEVICE_TYPE_HMD;
	r->base.inputs[0].name = XRT_INPUT_GENERIC_HEAD_POSE;
	r->base.supported.orientation_tracking = true;
	r->base.get_tracked_pose = pose;
	r->base.get_view_poses = u_device_get_view_poses;
	r->base.update_inputs = u_device_noop_update_inputs;
	r->base.destroy = destroy;
	snprintf(r->base.str, sizeof(r->base.str), "TCL RayNeo Smart Glasses");
	snprintf(r->base.serial, sizeof(r->base.serial), "RayNeo");
	glasses_init(&r->tracking);
	os_thread_helper_init(&r->reader);
	if (!configure(r) || os_thread_helper_start(&r->reader, read_imu, r) != 0) {
		U_LOG_E("RayNeo status or sensor startup failed");
		destroy(&r->base);
		return 0;
	}
	out[0] = &r->base;
	return 1;
}
