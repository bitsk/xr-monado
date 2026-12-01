// SPDX-License-Identifier: BSL-1.0
#include "xrt/vultra_direct.h"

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
			VkClearValue clear{};
			clear.color.float32[2] = clear.color.float32[3] = 1.0f;
			VkRenderPassBeginInfo pass{};
			pass.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
			pass.renderPass = gpu.render_pass;
			pass.framebuffer = f.framebuffer;
			pass.renderArea.extent = gpu.extent;
			pass.clearValueCount = 1;
			pass.pClearValues = &clear;
			vkCmdBeginRenderPass(f.cmd, &pass, VK_SUBPASS_CONTENTS_INLINE);
			vkCmdEndRenderPass(f.cmd);
			REQUIRE(vultra_direct_present(display.get(), 0, nullptr, 0, nullptr) == 0);
		}
		REQUIRE(vultra_direct_drain(display.get()) == 0);
	}
	REQUIRE(counts.messages == 0);
}
