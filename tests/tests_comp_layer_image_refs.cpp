// SPDX-License-Identifier: BSL-1.0

#include "util/comp_layer_accum.h"
#include "util/comp_swapchain.h"
#include "vktest_init_bundle.hpp"
#include "catch_amalgamated.hpp"

#include <chrono>
#include <future>

TEST_CASE("Static swapchain images remain busy across slot transfer and asynchronous completion")
{
	auto vk = makeVkBundle();
	REQUIRE(vktest_init_bundle(vk.get()));
	comp_swapchain_shared shared{};
	u_threading_stack_init(&shared.destroy_swapchains);
	REQUIRE(comp_swapchain_shared_init(&shared, vk.get()) == XRT_SUCCESS);
	xrt_swapchain_create_info info{};
	info.create = XRT_SWAPCHAIN_CREATE_STATIC_IMAGE;
	info.bits = static_cast<xrt_swapchain_usage_bits>(XRT_SWAPCHAIN_USAGE_COLOR | XRT_SWAPCHAIN_USAGE_SAMPLED);
	info.format = VK_FORMAT_R8G8B8A8_UNORM;
	info.sample_count = info.face_count = info.array_size = info.mip_count = 1;
	info.width = info.height = 32;
	xrt_swapchain_create_properties props{};
	REQUIRE(comp_swapchain_get_create_properties(&info, &props) == XRT_SUCCESS);
	REQUIRE(props.image_count == 1);
	xrt_swapchain *sc = nullptr;
	REQUIRE(comp_swapchain_create(vk.get(), &shared, &info, &props, &sc) == XRT_SUCCESS);

	comp_layer_accum layers{};
	xrt_layer_data quad{};
	quad.type = XRT_LAYER_QUAD;
	REQUIRE(comp_layer_accum_quad(&layers, sc, &quad) == XRT_SUCCESS);
	comp_layer_image_refs delivered{}, gpu{};
	REQUIRE(comp_layer_image_refs_hold(&delivered, &layers) == XRT_SUCCESS);
	REQUIRE(comp_layer_image_refs_hold(&gpu, &layers) == XRT_SUCCESS);
	CHECK(xrt_swapchain_wait_image(sc, 0, 0) == XRT_TIMEOUT);
	auto before = std::chrono::steady_clock::now();
	CHECK(xrt_swapchain_wait_image(sc, 3000000, 0) == XRT_TIMEOUT);
	CHECK(std::chrono::steady_clock::now() - before >= std::chrono::milliseconds(3));

	REQUIRE(comp_layer_image_refs_release(&delivered) == XRT_SUCCESS);
	REQUIRE(xrt_swapchain_wait_image(sc, 0, 0) == XRT_TIMEOUT);
	auto waiter = std::async(std::launch::async, [sc]() { return xrt_swapchain_wait_image(sc, 2000000000, 0); });
	CHECK(waiter.wait_for(std::chrono::milliseconds(2)) == std::future_status::timeout);
	REQUIRE(comp_layer_image_refs_release(&gpu) == XRT_SUCCESS);
	REQUIRE(waiter.wait_for(std::chrono::seconds(2)) == std::future_status::ready);
	CHECK(waiter.get() == XRT_SUCCESS);

	// The first view holds a valid color and depth. The second view rejects its depth image.
	// The failed hold must unwind the partial projection and the preceding valid quad.
	xrt_layer_data projection{};
	projection.type = XRT_LAYER_PROJECTION_DEPTH;
	projection.view_count = 2;
	projection.depth.d[1].sub.image_index = 1;
	xrt_swapchain *eyes[XRT_MAX_VIEWS] = {sc, sc};
	REQUIRE(comp_layer_accum_projection_depth(&layers, eyes, eyes, &projection) == XRT_SUCCESS);
	CHECK(comp_layer_image_refs_hold(&gpu, &layers) == XRT_ERROR_INVALID_ARGUMENT);
	CHECK(gpu.count == 0);
	CHECK(xrt_swapchain_wait_image(sc, 0, 0) == XRT_SUCCESS);

	layers.layers[1].data.depth.d[1].sub.image_index = 0;
	REQUIRE(comp_layer_image_refs_hold(&gpu, &layers) == XRT_SUCCESS);
	// The client drops its last reference while multiple frame views still name the image.
	xrt_swapchain_reference(&sc, nullptr);
	comp_swapchain_shared_garbage_collect(&shared);
	REQUIRE(comp_layer_image_refs_release(&gpu) == XRT_SUCCESS);
	comp_swapchain_shared_garbage_collect(&shared);
	comp_swapchain_shared_destroy(&shared, vk.get());
	u_threading_stack_fini(&shared.destroy_swapchains);
}
