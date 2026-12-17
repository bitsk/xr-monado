// SPDX-License-Identifier: BSL-1.0
#include "hands.h"
#include "math/m_api.h"
#include "os/os_time.h"
#include <xr/hand/client.hpp>
#include <new>

struct optical_reader
{
	xr::hand::Client client;
};

optical_reader *
optical_reader_create(const char *path)
{
	auto *reader = new (std::nothrow) optical_reader;
	if (reader && !reader->client.configure(path)) {
		delete reader;
		return nullptr;
	}
	return reader;
}

void
optical_reader_destroy(optical_reader *reader)
{
	delete reader;
}

static xrt_pose
to_scene(const xrt_pose *scene, const float p[7])
{
	const xrt_pose raw = {{p[3], p[4], p[5], p[6]}, {p[0], p[1], p[2]}};
	xrt_pose pose;
	math_pose_transform(scene, &raw, &pose);
	return pose;
}

static float
distance(const float a[3], const float b[3])
{
	return std::hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

int32_t
optical_reader_sample(optical_reader *reader, const xrt_pose *scene, vultra_direct_hand hands[2])
{
	// Only the display owner advances the nonblocking SDK client. Both hands
	// therefore see the same packet, even when a new exposure arrives mid-read.
	auto &client = reader->client;
	client.update();
	const uint64_t now = os_monotonic_get_ns();
	const uint64_t boot = client.now();
	int32_t mask = 0;
	for (unsigned i = 0; i < 2; ++i) {
		xr_hand_packet packet;
		auto state = client.get(i, &packet);
		if (!state || boot < packet.decoded_boottime_ns || boot - packet.decoded_boottime_ns > now) continue;
		const auto &lm = state->landmarks;
		const float width = distance(lm[8], lm[17]);
		if (!(width > 0.025f && width < 0.15f)) continue;

		const auto grip = to_scene(scene, state->grip);
		const auto aim = to_scene(scene, state->aim);
		const xrt_vec3 forward{0, 0, -1};
		xrt_vec3 dir;
		math_quat_rotate_vec3(&aim.orientation, &forward, &dir);
		auto &hand = hands[i];
		hand = {};
		hand.producer_pid = packet.producer_pid;
		hand.thumb_index = distance(lm[0], lm[1]) / width;
		hand.thumb_middle = distance(lm[0], lm[2]) / width;
		const float chain = distance(lm[8], lm[9]) + distance(lm[9], lm[10]) + distance(lm[10], lm[1]);
		if (chain > 0.025f && chain < 0.15f && distance(lm[8], lm[1]) >= 0.88f * chain) {
			const xrt_vec3 from{lm[1][0], lm[1][1], lm[1][2]};
			const xrt_vec3 axis{lm[1][0] - lm[8][0], lm[1][1] - lm[8][1], lm[1][2] - lm[8][2]};
			xrt_vec3 tip, pointing;
			math_pose_transform_point(scene, &from, &tip);
			math_quat_rotate_vec3(&scene->orientation, &axis, &pointing);
			const float position[] = {tip.x, tip.y, tip.z};
			const float delta[] = {pointing.x, pointing.y, pointing.z};
			std::memcpy(hand.index_tip, position, sizeof(position));
			std::memcpy(hand.index_axis, delta, sizeof(delta));
		}
		auto &ray = hand.ray;
		ray.received_ns = now - (boot - packet.decoded_boottime_ns);
		ray.expires_ns = now + (packet.valid_until_boottime_ns - boot);
		ray.controls_valid = 1;
		ray.trigger = (state->flags & XR_HAND_PINCH) ? 1.f : 0.f;
		ray.squeeze = (state->flags & XR_HAND_GRAB) ? 1.f : 0.f;
		ray.grip = {{grip.orientation.x, grip.orientation.y, grip.orientation.z, grip.orientation.w},
		            {grip.position.x, grip.position.y, grip.position.z}};
		const float direction[] = {dir.x, dir.y, dir.z};
		const float origin[] = {aim.position.x, aim.position.y, aim.position.z};
		const float rotation[] = {aim.orientation.x, aim.orientation.y, aim.orientation.z, aim.orientation.w};
		std::memcpy(ray.direction, direction, sizeof(direction));
		std::memcpy(ray.origin, origin, sizeof(origin));
		std::memcpy(ray.aim_orientation, rotation, sizeof(rotation));
		mask |= 1 << i;
	}
	return mask;
}
