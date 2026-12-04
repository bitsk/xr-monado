// SPDX-License-Identifier: BSL-1.0
#include "xrt/vultra_direct.h"
#include "../src/xrt/targets/vultra-direct/direct_origin.h"
#include "b_space_overseer.h"
#include "xrt/xrt_device.h"
#include "xrt/xrt_tracking.h"
#include "xrt/xrt_session.h"

#include "catch_amalgamated.hpp"
#include <atomic>
#include <cstdio>
#include <memory>

namespace {
struct Validation
{
	std::atomic<unsigned> messages{0};

	static VKAPI_ATTR VkBool32 VKAPI_CALL
	report(VkDebugUtilsMessageSeverityFlagBitsEXT, VkDebugUtilsMessageTypeFlagsEXT,
	       const VkDebugUtilsMessengerCallbackDataEXT *data, void *ptr)
	{
		static_cast<Validation *>(ptr)->messages++;
		std::fprintf(stderr, "%s\n", data->pMessage);
		return VK_FALSE;
	}
};
} // namespace

TEST_CASE("Home preserves app launch and floor heights across shared horizontal recenter")
{
	struct Head {
		xrt_device device{};
		xrt_pose raw = XRT_POSE_IDENTITY;
	} head;
	xrt_tracking_origin tracking{};
	tracking.initial_offset = XRT_POSE_IDENTITY;
	head.device.tracking_origin = &tracking;
	head.device.get_tracked_pose = [](xrt_device *dev, xrt_input_name, int64_t, xrt_space_relation *out) {
		*out = XRT_SPACE_RELATION_ZERO;
		out->relation_flags = static_cast<xrt_space_relation_flags>(
		    XRT_SPACE_RELATION_ORIENTATION_VALID_BIT | XRT_SPACE_RELATION_POSITION_VALID_BIT);
		out->pose = reinterpret_cast<Head *>(dev)->raw;
		return XRT_SUCCESS;
	};
	xrt_device *devices[] = {&head.device};
	xrt_session_event_sink events{};
	events.push_event = [](xrt_session_event_sink *, const xrt_session_event *) { return XRT_SUCCESS; };
	auto *base = b_space_overseer_create(&events);
	auto *spaces = reinterpret_cast<xrt_space_overseer *>(base);
	const xrt_pose identity = XRT_POSE_IDENTITY;
	b_space_overseer_legacy_setup(base, devices, 1, &head.device, &identity, true, true);
	auto locate = [&](xrt_space *from, xrt_space *to) {
		xrt_space_relation relation{};
		REQUIRE(xrt_space_overseer_locate_space(spaces, from, &identity, 1, to, &identity, &relation) == XRT_SUCCESS);
		return relation.pose;
	};
	const xrt_vec3 up = XRT_VEC3_UNIT_Y;
	head.raw.position = {3, .82f, -2};
	math_quat_from_angle_vector(.7f, &up, &head.raw.orientation);
	xrt_space *app = nullptr, *floor = nullptr, *other = nullptr, *other_floor = nullptr;
	REQUIRE(xrt_space_overseer_create_local_space(spaces, &app, &floor) == XRT_SUCCESS);
	auto launch = locate(spaces->semantic.root, app);
	CHECK(launch.position.x == Catch::Approx(3));
	CHECK(launch.position.y == Catch::Approx(.82));
	CHECK(launch.position.z == Catch::Approx(-2));
	CHECK(launch.orientation.y == Catch::Approx(head.raw.orientation.y));
	CHECK(locate(spaces->semantic.root, floor).position.y == Catch::Approx(0));
	xrt_pose home = XRT_POSE_IDENTITY;
	for (float heading : {-1.1f, .5f}) {
		math_quat_from_angle_vector(heading, &up, &home.orientation);
		home.position = {heading, 1.6f, 4.f};
		REQUIRE(b_space_overseer_set_local_home(spaces, &home) == XRT_SUCCESS);
		auto centred = locate(spaces->semantic.root, app);
		CHECK(centred.position.x == Catch::Approx(heading));
		CHECK(centred.position.y == Catch::Approx(.82));
		CHECK(centred.position.z == Catch::Approx(4));
		CHECK(centred.orientation.y == Catch::Approx(home.orientation.y));
		CHECK(locate(app, floor).position.y == Catch::Approx(-.82));
	}
	head.raw.position.y = 1.24f;
	REQUIRE(xrt_space_overseer_create_local_space(spaces, &other, &other_floor) == XRT_SUCCESS);
	auto later = locate(spaces->semantic.root, other);
	CHECK(later.position.x == Catch::Approx(home.position.x));
	CHECK(later.position.y == Catch::Approx(1.24));
	CHECK(later.orientation.y == Catch::Approx(home.orientation.y));
	CHECK(locate(other, other_floor).position.y == Catch::Approx(-1.24));
	CHECK(locate(spaces->semantic.root, spaces->semantic.stage).position.x == 0);
	xrt_space_reference(&other, nullptr);
	xrt_space_reference(&other_floor, nullptr);
	xrt_space_reference(&app, nullptr);
	xrt_space_reference(&floor, nullptr);
	xrt_space_overseer_destroy(&spaces);
}

TEST_CASE("Home uses the raw horizontal heading and leaves the floor and gaze elevation intact")
{
	struct xrt_space_relation head = XRT_SPACE_RELATION_ZERO;
	head.relation_flags = static_cast<xrt_space_relation_flags>(
	    XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT | XRT_SPACE_RELATION_ORIENTATION_VALID_BIT |
	    XRT_SPACE_RELATION_POSITION_VALID_BIT);
	const xrt_vec3 up = XRT_VEC3_UNIT_Y, right = XRT_VEC3_UNIT_X;
	xrt_quat yaw, pitch;
	math_quat_from_angle_vector(1.1f, &up, &yaw);
	math_quat_from_angle_vector(-0.4f, &right, &pitch);
	math_quat_rotate(&yaw, &pitch, &head.pose.orientation);
	head.pose.position = {1.2f, 1.65f, -2.4f};
	xrt_pose inverse = XRT_POSE_IDENTITY, origin, result;
	for (unsigned click = 0; click < 2; ++click) {
		REQUIRE(direct_home_origin(&head, &inverse, &origin));
		math_pose_invert(&origin, &inverse);
		math_pose_transform(&inverse, &head.pose, &result);
		CHECK(result.position.x == Catch::Approx(0.f).margin(0.00001f));
		CHECK(result.position.y == Catch::Approx(1.65f));
		CHECK(result.position.z == Catch::Approx(0.f).margin(0.00001f));
		CHECK(result.orientation.x == Catch::Approx(pitch.x));
		CHECK(result.orientation.y == Catch::Approx(0.f).margin(0.00001f));
		CHECK(result.orientation.z == Catch::Approx(0.f).margin(0.00001f));
		CHECK(result.orientation.w == Catch::Approx(pitch.w));
	}
	head.relation_flags = static_cast<xrt_space_relation_flags>(head.relation_flags & ~XRT_SPACE_RELATION_POSITION_VALID_BIT);
	head.pose.orientation = XRT_QUAT_IDENTITY;
	head.pose.position = {};
	REQUIRE(direct_home_origin(&head, &inverse, &origin));
	CHECK(origin.position.x == Catch::Approx(1.2f));
	CHECK(origin.position.z == Catch::Approx(-2.4f));
	math_quat_from_angle_vector(1.5707963f, &right, &head.pose.orientation);
	CHECK_FALSE(direct_home_origin(&head, &inverse, &origin));
	head.relation_flags = XRT_SPACE_RELATION_BITMASK_NONE;
	CHECK_FALSE(direct_home_origin(&head, &inverse, &origin));
}

TEST_CASE("Direct target retires submitted and acquired-only frames", "[.][needgpu]")
{
	Validation counts;
	VkDebugUtilsMessengerCreateInfoEXT debug{};
	debug.sType = VK_STRUCTURE_TYPE_DEBUG_UTILS_MESSENGER_CREATE_INFO_EXT;
	debug.messageSeverity =
	    VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT | VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT;
	debug.messageType = VK_DEBUG_UTILS_MESSAGE_TYPE_GENERAL_BIT_EXT | VK_DEBUG_UTILS_MESSAGE_TYPE_VALIDATION_BIT_EXT |
	                    VK_DEBUG_UTILS_MESSAGE_TYPE_PERFORMANCE_BIT_EXT;
	debug.pfnUserCallback = Validation::report;
	debug.pUserData = &counts;
	for (unsigned run = 0; run < 5; ++run) {
		vultra_direct *raw = nullptr;
		vultra_direct_gpu gpu{};
		REQUIRE(vultra_direct_open(VULTRA_XCB, &debug, &raw, &gpu) == 0);
		std::unique_ptr<vultra_direct, decltype(&vultra_direct_close)> display(raw, vultra_direct_close);
		REQUIRE(gpu.slot_count == 2);
		REQUIRE(gpu.image_count >= gpu.slot_count);
		REQUIRE(gpu.vertex_count > 0);
		REQUIRE(gpu.eyes[0].index_count > 0);
		REQUIRE(gpu.eyes[1].index_count > 0);
		for (unsigned i = 0; i < 12; ++i) {
			vultra_direct_frame f;
			REQUIRE(vultra_direct_begin(display.get(), &f) == 0);
			REQUIRE(f.slot == i % gpu.slot_count);
			REQUIRE(f.image_index < gpu.image_count);
			REQUIRE(f.predicted_display_ns > 0);
			vultra_direct_pose eyes[2];
			uint32_t flags;
			REQUIRE(vultra_direct_latch(display.get(), eyes, &flags) == 0);
			REQUIRE((flags & 17) == 17); // simulated HMD orientation valid and tracked
			REQUIRE(eyes[0].position[0] < eyes[1].position[0]);
			if (run % 2 && i == 11) break; // A scene error after acquire must permit immediate teardown.
			VkClearValue clear[2]{};
			clear[0].color.float32[2] = clear[0].color.float32[3] = 1.0f;
			clear[1].depthStencil.depth = 1.0f;
			VkRenderPassBeginInfo pass{};
			pass.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
			pass.renderPass = gpu.render_pass;
			pass.framebuffer = f.framebuffer;
			pass.renderArea.extent = gpu.extent;
			pass.clearValueCount = 2;
			pass.pClearValues = clear;
			vkCmdBeginRenderPass(f.cmd, &pass, VK_SUBPASS_CONTENTS_INLINE);
			vkCmdEndRenderPass(f.cmd);
			REQUIRE(vultra_direct_present(display.get(), 0, nullptr, 0, nullptr) == 0);
		}
		REQUIRE(vultra_direct_drain(display.get()) == 0);
	}
	REQUIRE(counts.messages == 0);
}
