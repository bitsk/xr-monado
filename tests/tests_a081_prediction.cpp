// SPDX-License-Identifier: BSL-1.0
#include "catch_amalgamated.hpp"
#include "a081_pose_prediction.h"
#include <cmath>

TEST_CASE("Native head prediction rotates the factory eye arm at the requested time")
{
	constexpr int64_t sample = 1000000000, frame = 10000000;
	xrt_space_relation body = XRT_SPACE_RELATION_ZERO;
	body.relation_flags = XRT_SPACE_RELATION_BITMASK_ALL;
	body.pose.position.x = 1;
	body.linear_velocity.x = 2;
	body.angular_velocity.y = 8;
	for (auto profile : {&qiyu_a081_profile, &qiyu_vr700_profile}) {
		auto expected = [&](int64_t at, double dt) {
			xrt_space_relation head;
			a081_head_at(profile, &body, sample, sample + frame, at, frame, &head);
			double a = body.angular_velocity.y * dt;
			const float *h = profile->body_to_eye_m;
			double x = std::cos(a) * h[0] + std::sin(a) * h[2];
			double z = -std::sin(a) * h[0] + std::cos(a) * h[2];
			CHECK(head.pose.orientation.y == Catch::Approx(std::sin(a / 2)).margin(1e-6));
			CHECK(head.pose.position.x == Catch::Approx(1 + 2 * dt + x).margin(1e-6));
			CHECK(head.pose.position.z == Catch::Approx(z).margin(1e-6));
			CHECK(head.linear_velocity.x == Catch::Approx(2 + 8 * z).margin(1e-6));
			CHECK(head.linear_velocity.z == Catch::Approx(-8 * x).margin(1e-6));
		};
		expected(sample - frame, 0);
		expected(sample + frame, 0.010);
		expected(sample + 4 * frame, 0.020);
	}

	xrt_space_relation lost;
	a081_head_at(&qiyu_vr700_profile, &body, sample, sample + 2 * frame + 1, sample + 3 * frame, frame, &lost);
	CHECK(lost.relation_flags == XRT_SPACE_RELATION_BITMASK_NONE);

	body.relation_flags = static_cast<xrt_space_relation_flags>(
	    body.relation_flags & ~(XRT_SPACE_RELATION_POSITION_TRACKED_BIT | XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT));
	a081_head_at(&qiyu_vr700_profile, &body, sample, sample + frame, sample + frame, frame, &lost);
	CHECK(lost.pose.orientation.y == 0);
	CHECK(lost.pose.position.x == Catch::Approx(1 + qiyu_vr700_profile.body_to_eye_m[0]));
	CHECK_FALSE(lost.relation_flags & XRT_SPACE_RELATION_ANGULAR_VELOCITY_VALID_BIT);
	CHECK_FALSE(lost.relation_flags & XRT_SPACE_RELATION_LINEAR_VELOCITY_VALID_BIT);
}

TEST_CASE("Freshness expires after two intervals of the selected display")
{
	constexpr int64_t sample = 1000000000;
	xrt_space_relation body = XRT_SPACE_RELATION_ZERO;
	body.relation_flags = XRT_SPACE_RELATION_BITMASK_ALL;
	const int64_t mix = sample / qiyu_a081_profile.nominal_refresh_hz;
	const int64_t vr = sample / qiyu_vr700_profile.nominal_refresh_hz;
	CHECK(mix == sample / 72);
	CHECK(vr == sample / 90);
	// The KHR_display mode is in millihertz and can differ from the model nominal.
	for (const int64_t period : {mix, vr, int64_t{11112963}}) {
		xrt_space_relation head;
		a081_head_at(&qiyu_vr700_profile, &body, sample, sample + 2 * period, sample + 2 * period, period, &head);
		CHECK(head.relation_flags == body.relation_flags);
		a081_head_at(&qiyu_vr700_profile, &body, sample, sample + 2 * period + 1, sample + 3 * period, period, &head);
		CHECK(head.relation_flags == XRT_SPACE_RELATION_BITMASK_NONE);
		a081_head_at(&qiyu_vr700_profile, &body, sample, sample - 1, sample + period, period, &head);
		CHECK(head.relation_flags == XRT_SPACE_RELATION_BITMASK_NONE);
	}
}
