// SPDX-License-Identifier: BSL-1.0

#include <vulkan/vulkan_core.h>
#include "vk/vk_cmd_pool.h"
#include "vktest_init_bundle.hpp"
#include "catch_amalgamated.hpp"

static thread_local VkSemaphore release_timeline;

static VKAPI_ATTR VkResult VKAPI_CALL
wait_at_deadline(VkDevice device, uint32_t count, const VkFence *fences, VkBool32 all, uint64_t timeout)
{
	if (timeout != UINT64_MAX) {
		// Expire the finite deadline while the real submission is blocked on the host.
		return vkWaitForFences(device, count, fences, all, 0);
	}
	CHECK(vkGetFenceStatus(device, fences[0]) == VK_NOT_READY);
	VkSemaphoreSignalInfo signal{};
	signal.sType = VK_STRUCTURE_TYPE_SEMAPHORE_SIGNAL_INFO;
	signal.semaphore = release_timeline;
	signal.value = 1;
	auto signal_semaphore =
	    reinterpret_cast<PFN_vkSignalSemaphoreKHR>(vkGetDeviceProcAddr(device, "vkSignalSemaphoreKHR"));
	REQUIRE(signal_semaphore(device, &signal) == VK_SUCCESS);
	return vkWaitForFences(device, count, fences, all, timeout);
}

TEST_CASE("A timed-out immediate submission retires before its caller can release resources")
{
	auto vk = makeVkBundle();
	REQUIRE(vktest_init_bundle(vk.get()));
	vk_cmd_pool pool{};
	REQUIRE(vk_cmd_pool_init(vk.get(), &pool, 0) == VK_SUCCESS);
	VkEventCreateInfo info{};
	info.sType = VK_STRUCTURE_TYPE_EVENT_CREATE_INFO;
	VkEvent completed;
	REQUIRE(vk->features.timeline_semaphore);
	VkSemaphoreTypeCreateInfo type{};
	type.sType = VK_STRUCTURE_TYPE_SEMAPHORE_TYPE_CREATE_INFO;
	type.semaphoreType = VK_SEMAPHORE_TYPE_TIMELINE;
	VkSemaphoreCreateInfo semaphore{};
	semaphore.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
	semaphore.pNext = &type;
	REQUIRE(vkCreateSemaphore(vk->device, &semaphore, nullptr, &release_timeline) == VK_SUCCESS);
	REQUIRE(vkCreateEvent(vk->device, &info, nullptr, &completed) == VK_SUCCESS);

	VkCommandBuffer cmd;
	REQUIRE(vk_cmd_pool_create_and_begin_cmd_buffer(vk.get(), &pool, VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT,
	                                               &cmd) == VK_SUCCESS);
	// Hold all subsequent work on the same queue until the host signals the timeline.
	const uint64_t point = 1;
	VkTimelineSemaphoreSubmitInfo timeline{};
	timeline.sType = VK_STRUCTURE_TYPE_TIMELINE_SEMAPHORE_SUBMIT_INFO;
	timeline.waitSemaphoreValueCount = 1;
	timeline.pWaitSemaphoreValues = &point;
	const VkPipelineStageFlags stage = VK_PIPELINE_STAGE_ALL_COMMANDS_BIT;
	VkSubmitInfo wait{};
	wait.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
	wait.pNext = &timeline;
	wait.waitSemaphoreCount = 1;
	wait.pWaitSemaphores = &release_timeline;
	wait.pWaitDstStageMask = &stage;
	REQUIRE(vk_cmd_submit_locked(vk.get(), pool.queue, 1, &wait, VK_NULL_HANDLE) == VK_SUCCESS);
	vkCmdSetEvent(cmd, completed, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT);
	vk->vkWaitForFences = wait_at_deadline;
	CHECK(vk_cmd_pool_end_submit_wait_and_free_cmd_buffer(vk.get(), &pool, cmd) == VK_TIMEOUT);
	CHECK(vkGetEventStatus(vk->device, completed) == VK_EVENT_SET);

	vkDestroyEvent(vk->device, completed, nullptr);
	vkDestroySemaphore(vk->device, release_timeline, nullptr);
	vk_cmd_pool_destroy(vk.get(), &pool);
}
