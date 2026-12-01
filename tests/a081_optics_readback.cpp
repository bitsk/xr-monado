// SPDX-License-Identifier: BSL-1.0
// Compare the shipping compute and graphics pipelines using the device mesh and LUT.
#include <vulkan/vulkan.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>
#include <vector>
#include <stdexcept>

using namespace vk;
using namespace std;
struct ImageRes
{
	UniqueDeviceMemory memory;
	UniqueImage image;
	UniqueImageView view;
	uint32_t w, h;
	DeviceSize offset;
};
struct HostBuffer
{
	UniqueDeviceMemory memory;
	UniqueBuffer buf;
	void *map;
};
struct Ubo
{
	int32_t views[2][4];
	float pre[2][4], post[2][4], beg[2][16], end[2][16];
};
struct GfxUbo
{
	float rotation[4], post[4], pre[4], begin[16], end[16];
};
static uint32_t warnings, errors;
static VKAPI_ATTR VkBool32 VKAPI_CALL
diagnostic(VkDebugUtilsMessageSeverityFlagBitsEXT severity,
           VkDebugUtilsMessageTypeFlagsEXT,
           const VkDebugUtilsMessengerCallbackDataEXT *event,
           void *)
{
	if (severity & VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT)
		++errors;
	else
		++warnings;
	std::cerr << event->pMessage << '\n';
	return VK_FALSE;
}
vector<uint32_t>
load(const char *file)
{
	ifstream in(file, ios::binary | ios::ate);
	auto n = in.tellg();
	if (n <= 0 || int64_t(n) % 4)
		throw runtime_error(string("Invalid binary input: ") + file);
	vector<uint32_t> s(size_t(n) / 4);
	in.seekg(0);
	if (!in.read(reinterpret_cast<char *>(s.data()), n))
		throw runtime_error("Incomplete binary input");
	return s;
}
int
main(int argc, char **argv)
try {
	if (argc != 10) {
		cerr << "usage: a081-optics-readback compute.spv mesh.vert.spv mesh.frag.spv sample-prefix out-prefix "
		        "source-width source-height full|atlas static|rolling\n";
		return 2;
	}
	const string fixture = argv[4], output = argv[5], mode = argv[8], warp = argv[9];
	if ((mode != "full" && mode != "atlas") || (warp != "static" && warp != "rolling"))
		return 2;
	const bool atlas = mode == "atlas", rolling = warp == "rolling";
	const uint32_t sw = stoul(argv[6]), sh = stoul(argv[7]), w = 1920, h = 1832;
	ApplicationInfo ai("a081-optics-readback", 1, "", 1, VK_API_VERSION_1_2);
	const char *layer = "VK_LAYER_KHRONOS_validation", *debug = VK_EXT_DEBUG_UTILS_EXTENSION_NAME;
	auto inst = createInstanceUnique(InstanceCreateInfo({}, &ai, 1, &layer, 1, &debug));
	VkDebugUtilsMessengerCreateInfoEXT di{};
	di.sType = VK_STRUCTURE_TYPE_DEBUG_UTILS_MESSENGER_CREATE_INFO_EXT;
	di.messageSeverity =
	    VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT | VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT;
	di.messageType = VK_DEBUG_UTILS_MESSAGE_TYPE_GENERAL_BIT_EXT | VK_DEBUG_UTILS_MESSAGE_TYPE_VALIDATION_BIT_EXT |
	                 VK_DEBUG_UTILS_MESSAGE_TYPE_PERFORMANCE_BIT_EXT;
	di.pfnUserCallback = diagnostic;
	struct Messenger
	{
		VkInstance instance;
		VkDebugUtilsMessengerEXT handle;
		~Messenger()
		{
			if (handle)
				reinterpret_cast<PFN_vkDestroyDebugUtilsMessengerEXT>(vkGetInstanceProcAddr(
				    instance, "vkDestroyDebugUtilsMessengerEXT"))(instance, handle, nullptr);
		}
	} messenger{*inst, {}};
	auto create_debug = reinterpret_cast<PFN_vkCreateDebugUtilsMessengerEXT>(
	    vkGetInstanceProcAddr(*inst, "vkCreateDebugUtilsMessengerEXT"));
	if (!create_debug || create_debug(*inst, &di, nullptr, &messenger.handle) != VK_SUCCESS)
		throw runtime_error("validation messenger creation failed");
	{
		auto phys = inst->enumeratePhysicalDevices().at(0);
		auto prop = phys.getProperties();
		cerr << "gpu=" << prop.deviceName << '\n';
		auto allq = phys.getQueueFamilyProperties();
		uint32_t qf = 0;
		QueueFlags required = QueueFlagBits::eCompute | QueueFlagBits::eGraphics;
		while (qf < allq.size() && (allq[qf].queueFlags & required) != required)
			++qf;
		if (qf == allq.size())
			throw runtime_error("No graphics and compute queue");
		float priority = 1;
		DeviceQueueCreateInfo qc({}, qf, 1, &priority);
		auto feat = phys.getFeatures();
		if (!feat.shaderStorageImageWriteWithoutFormat)
			throw runtime_error("No storage write without format");
		auto dev = phys.createDeviceUnique(DeviceCreateInfo({}, qc, {}, {}, &feat));
		auto q = dev->getQueue(qf, 0);
		auto mems = phys.getMemoryProperties();
		auto alloc = [&](MemoryRequirements req, MemoryPropertyFlags flags) {
			for (uint32_t i = 0; i < mems.memoryTypeCount; ++i)
				if ((req.memoryTypeBits & (1u << i)) &&
				    (mems.memoryTypes[i].propertyFlags & flags) == flags)
					return dev->allocateMemoryUnique(MemoryAllocateInfo(req.size, i));
			throw runtime_error("No matching memory");
		};
		auto buffer = [&](DeviceSize size, BufferUsageFlags usage) {
			HostBuffer b;
			b.buf = dev->createBufferUnique(BufferCreateInfo({}, size, usage));
			b.memory = alloc(dev->getBufferMemoryRequirements(*b.buf),
			                 MemoryPropertyFlagBits::eHostVisible | MemoryPropertyFlagBits::eHostCoherent);
			dev->bindBufferMemory(*b.buf, *b.memory, 0);
			b.map = dev->mapMemory(*b.memory, 0, size);
			return b;
		};
		auto make_image = [&](uint32_t width, uint32_t height, Format format, ImageUsageFlags usage) {
			ImageRes r;
			r.w = width;
			r.h = height;
			ImageCreateInfo ci({}, ImageType::e2D, format, Extent3D(width, height, 1), 1, 1,
			                   SampleCountFlagBits::e1, ImageTiling::eOptimal, usage);
			r.image = dev->createImageUnique(ci);
			r.memory =
			    alloc(dev->getImageMemoryRequirements(*r.image), MemoryPropertyFlagBits::eDeviceLocal);
			dev->bindImageMemory(*r.image, *r.memory, 0);
			r.view = dev->createImageViewUnique(
			    ImageViewCreateInfo({}, *r.image, ImageViewType::e2D, format, {},
			                        ImageSubresourceRange(ImageAspectFlagBits::eColor, 0, 1, 0, 1)));
			return r;
		};
		vector<ImageRes> images;
		for (int i = 0; i < 8; ++i)
			images.push_back(make_image(i < 2 ? (atlas ? 2 * sw : sw) : 128, i < 2 ? sh : 128,
			                            i < 2 ? Format::eR8G8B8A8Unorm : Format::eR32G32Sfloat,
			                            ImageUsageFlagBits::eSampled | ImageUsageFlagBits::eTransferDst));
		auto gfxTarget = make_image(w, 2 * h, Format::eR8G8B8A8Srgb,
		                            ImageUsageFlagBits::eColorAttachment | ImageUsageFlagBits::eTransferSrc);
		auto target = make_image(w, 2 * h, Format::eR8G8B8A8Unorm,
		                         ImageUsageFlagBits::eStorage | ImageUsageFlagBits::eTransferSrc);
		size_t bytes = 0;
		for (int i = 0; i < 8; ++i) {
			images[i].offset = bytes;
			bytes += images[i].w * images[i].h * (i < 2 ? 4 : 8);
		}
		auto upload = buffer(bytes, BufferUsageFlagBits::eTransferSrc);
		auto readback = buffer(w * size_t(h) * 2 * 4, BufferUsageFlagBits::eTransferDst);
		auto ub = buffer(sizeof(Ubo), BufferUsageFlagBits::eUniformBuffer);
		auto lut = load((fixture + ".lut").c_str());
		if (lut.size() != 2u * 128 * 128 * 6)
			throw runtime_error("invalid RGB compute LUT");
		for (int i = 0; i < 8; ++i) {
			const auto &im = images[i];
			auto *dest = static_cast<uint8_t *>(upload.map) + im.offset;
			for (uint32_t y = 0; y < im.h; ++y)
				for (uint32_t x = 0; x < im.w; ++x) {
					unsigned pos = y * im.w + x;
					if (i < 2) {
						if (atlas) {
							dest[4 * pos] = x < sw ? 255 : 0;
							dest[4 * pos + 1] = 0;
							dest[4 * pos + 2] = x >= sw ? 255 : 0;
						} else {
							dest[4 * pos] = (x * 73 + y * 13 + i * 41) & 255;
							dest[4 * pos + 1] = ((x / 3 + y / 7 + i) * 99) & 255;
							dest[4 * pos + 2] = (x * 19 ^ y * 43 ^ i * 29) & 255;
						}
						dest[4 * pos + 3] = 255;
					} else {
						unsigned plane = (i - 2) / 2, eye = (i - 2) % 2;
						memcpy(dest + 8 * pos, &lut[(eye * 128 * 128 + pos) * 6 + 2 * plane],
						       8);
					}
				}
		}
		auto cp = dev->createCommandPoolUnique(
		    CommandPoolCreateInfo(CommandPoolCreateFlagBits::eResetCommandBuffer, qf));
		auto cmd =
		    dev->allocateCommandBuffersUnique(CommandBufferAllocateInfo(*cp, CommandBufferLevel::ePrimary, 1));
		auto c = *cmd[0];
		auto fence = dev->createFenceUnique({});
		auto begin = [&]() {
			c.reset({});
			c.begin(CommandBufferBeginInfo{});
		};
		auto finish = [&]() {
			c.end();
			q.submit(SubmitInfo({}, {}, c, {}), *fence);
			if (dev->waitForFences(*fence, true, UINT64_MAX) != Result::eSuccess)
				throw runtime_error("GPU fence did not signal");
			dev->resetFences(*fence);
		};
		auto barrier = [&](Image im, ImageLayout oldl, ImageLayout newl, AccessFlags src, AccessFlags dst,
		                   PipelineStageFlags a, PipelineStageFlags b) {
			ImageMemoryBarrier m(src, dst, oldl, newl, VK_QUEUE_FAMILY_IGNORED, VK_QUEUE_FAMILY_IGNORED, im,
			                     ImageSubresourceRange(ImageAspectFlagBits::eColor, 0, 1, 0, 1));
			c.pipelineBarrier(a, b, {}, {}, {}, m);
		};
		auto region = [](const ImageRes &im, DeviceSize offset) {
			return BufferImageCopy(offset, 0, 0,
			                       ImageSubresourceLayers(ImageAspectFlagBits::eColor, 0, 0, 1), {},
			                       Extent3D(im.w, im.h, 1));
		};
		begin();
		for (auto &im : images) {
			barrier(*im.image, ImageLayout::eUndefined, ImageLayout::eTransferDstOptimal, {},
			        AccessFlagBits::eTransferWrite, PipelineStageFlagBits::eTopOfPipe,
			        PipelineStageFlagBits::eTransfer);
			c.copyBufferToImage(*upload.buf, *im.image, ImageLayout::eTransferDstOptimal,
			                    region(im, im.offset));
			barrier(*im.image, ImageLayout::eTransferDstOptimal, ImageLayout::eShaderReadOnlyOptimal,
			        AccessFlagBits::eTransferWrite, AccessFlagBits::eShaderRead,
			        PipelineStageFlagBits::eTransfer,
			        PipelineStageFlagBits::eComputeShader | PipelineStageFlagBits::eFragmentShader);
		}
		barrier(*target.image, ImageLayout::eUndefined, ImageLayout::eGeneral, {}, AccessFlagBits::eShaderWrite,
		        PipelineStageFlagBits::eTopOfPipe, PipelineStageFlagBits::eComputeShader);
		finish();
		SamplerCreateInfo si({}, Filter::eLinear, Filter::eLinear, SamplerMipmapMode::eNearest,
		                     SamplerAddressMode::eClampToBorder, SamplerAddressMode::eClampToBorder,
		                     SamplerAddressMode::eClampToBorder);
		si.borderColor = BorderColor::eFloatOpaqueBlack;
		auto srcSampler = dev->createSamplerUnique(si);
		si.addressModeU = si.addressModeV = si.addressModeW = SamplerAddressMode::eClampToEdge;
		auto lutSampler = dev->createSamplerUnique(si);
		vector<DescriptorSetLayoutBinding> bindings;
		for (uint32_t i = 0; i < 4; ++i)
			bindings.emplace_back(
			    i,
			    i < 2 ? DescriptorType::eCombinedImageSampler
			          : (i == 2 ? DescriptorType::eStorageImage : DescriptorType::eUniformBuffer),
			    i == 0 ? 2 : (i == 1 ? 6 : 1), ShaderStageFlagBits::eCompute);
		auto dl = dev->createDescriptorSetLayoutUnique(DescriptorSetLayoutCreateInfo({}, bindings));
		auto pl = dev->createPipelineLayoutUnique(PipelineLayoutCreateInfo({}, *dl));
		vector<DescriptorPoolSize> sizes = {{DescriptorType::eCombinedImageSampler, 8},
		                                    {DescriptorType::eStorageImage, 1},
		                                    {DescriptorType::eUniformBuffer, 1}};
		auto pool = dev->createDescriptorPoolUnique(DescriptorPoolCreateInfo({}, 1, sizes));
		auto ds = dev->allocateDescriptorSets(DescriptorSetAllocateInfo(*pool, *dl))[0];
		vector<DescriptorImageInfo> views;
		for (int n = 0; n < 8; ++n)
			views.emplace_back(n < 2 ? *srcSampler : *lutSampler, *images[n].view,
			                   ImageLayout::eShaderReadOnlyOptimal);
		DescriptorImageInfo outImage({}, *target.view, ImageLayout::eGeneral);
		DescriptorBufferInfo uniform(*ub.buf, 0, sizeof(Ubo));
		vector<WriteDescriptorSet> writes = {
		    {ds, 0, 0, 2, DescriptorType::eCombinedImageSampler, views.data()},
		    {ds, 1, 0, 6, DescriptorType::eCombinedImageSampler, views.data() + 2},
		    {ds, 2, 0, 1, DescriptorType::eStorageImage, &outImage},
		    {ds, 3, 0, 1, DescriptorType::eUniformBuffer, nullptr, &uniform}};
		dev->updateDescriptorSets(writes, {});
		uint32_t spec[] = {128, 1, 2};
		array<SpecializationMapEntry, 3> sm = {SpecializationMapEntry(0, 0, 4), SpecializationMapEntry(1, 4, 4),
		                                       SpecializationMapEntry(2, 8, 4)};
		SpecializationInfo sp(sm.size(), sm.data(), sizeof(spec), spec);
		auto computeCode = load(argv[1]);
		auto computeMod = dev->createShaderModuleUnique(ShaderModuleCreateInfo({}, computeCode));
		auto compute =
		    dev->createComputePipelineUnique(
		           {},
		           ComputePipelineCreateInfo({},
		                                     PipelineShaderStageCreateInfo({}, ShaderStageFlagBits::eCompute,
		                                                                   *computeMod, "main", &sp),
		                                     *pl))
		        .value;
		auto vertCode = load(argv[2]), fragCode = load(argv[3]);
		auto vertMod = dev->createShaderModuleUnique(ShaderModuleCreateInfo({}, vertCode)),
		     fragMod = dev->createShaderModuleUnique(ShaderModuleCreateInfo({}, fragCode));
		const uint32_t timewarp = 1;
		SpecializationMapEntry twMap{0, 0, 4};
		SpecializationInfo tw(1, &twMap, 4, &timewarp);
		array<PipelineShaderStageCreateInfo, 2> stages = {
		    PipelineShaderStageCreateInfo({}, ShaderStageFlagBits::eVertex, *vertMod, "main", &tw),
		    PipelineShaderStageCreateInfo({}, ShaderStageFlagBits::eFragment, *fragMod, "main")};
		array<DescriptorSetLayoutBinding, 2> gfxBindings = {
		    DescriptorSetLayoutBinding(0, DescriptorType::eCombinedImageSampler, 1,
		                               ShaderStageFlagBits::eFragment),
		    DescriptorSetLayoutBinding(1, DescriptorType::eUniformBuffer, 1, ShaderStageFlagBits::eVertex)};
		auto gfxLayout = dev->createDescriptorSetLayoutUnique(DescriptorSetLayoutCreateInfo({}, gfxBindings));
		auto gfxPl = dev->createPipelineLayoutUnique(PipelineLayoutCreateInfo({}, *gfxLayout));
		array<DescriptorPoolSize, 2> gfxSizes = {DescriptorPoolSize(DescriptorType::eCombinedImageSampler, 2),
		                                         DescriptorPoolSize(DescriptorType::eUniformBuffer, 2)};
		auto gfxPool = dev->createDescriptorPoolUnique(DescriptorPoolCreateInfo({}, 2, gfxSizes));
		array<DescriptorSetLayout, 2> sets = {*gfxLayout, *gfxLayout};
		auto dsG = dev->allocateDescriptorSets(DescriptorSetAllocateInfo(*gfxPool, sets));
		AttachmentDescription ad({}, Format::eR8G8B8A8Srgb, SampleCountFlagBits::e1, AttachmentLoadOp::eClear,
		                         AttachmentStoreOp::eStore, AttachmentLoadOp::eDontCare,
		                         AttachmentStoreOp::eDontCare, ImageLayout::eUndefined,
		                         ImageLayout::eColorAttachmentOptimal);
		AttachmentReference ar(0, ImageLayout::eColorAttachmentOptimal);
		SubpassDescription sub({}, PipelineBindPoint::eGraphics, {}, ar);
		auto rp = dev->createRenderPassUnique(RenderPassCreateInfo({}, ad, sub));
		auto fb = dev->createFramebufferUnique(FramebufferCreateInfo({}, *rp, *gfxTarget.view, w, 2 * h, 1));
		VertexInputBindingDescription vb(0, 32, VertexInputRate::eVertex);
		array<VertexInputAttributeDescription, 2> va = {
		    VertexInputAttributeDescription(0, 0, Format::eR32G32B32A32Sfloat, 0),
		    VertexInputAttributeDescription(1, 0, Format::eR32G32B32A32Sfloat, 16)};
		PipelineVertexInputStateCreateInfo vi({}, vb, va);
		PipelineInputAssemblyStateCreateInfo ia({}, PrimitiveTopology::eTriangleStrip);
		PipelineViewportStateCreateInfo vp({}, 1, nullptr, 1, nullptr);
		PipelineRasterizationStateCreateInfo rs({}, false, false, PolygonMode::eFill, CullModeFlagBits::eNone,
		                                        FrontFace::eCounterClockwise, false, 0, 0, 0, 1);
		PipelineMultisampleStateCreateInfo ms({}, SampleCountFlagBits::e1);
		PipelineColorBlendAttachmentState ba{};
		ba.colorWriteMask = ColorComponentFlagBits::eR | ColorComponentFlagBits::eG |
		                    ColorComponentFlagBits::eB | ColorComponentFlagBits::eA;
		PipelineColorBlendStateCreateInfo bs({}, false, LogicOp::eCopy, ba);
		array<DynamicState, 2> dy = {DynamicState::eViewport, DynamicState::eScissor};
		PipelineDynamicStateCreateInfo dsi({}, dy);
		auto graphics = dev->createGraphicsPipelineUnique(
		                       {}, GraphicsPipelineCreateInfo({}, stages, &vi, &ia, nullptr, &vp, &rs, &ms,
		                                                      nullptr, &bs, &dsi, *gfxPl, *rp))
		                    .value;
		auto vertexData = load((fixture + ".vertices").c_str()),
		     indexData = load((fixture + ".indices").c_str());
		auto vbuf = buffer(vertexData.size() * 4, BufferUsageFlagBits::eVertexBuffer);
		auto ibuf = buffer(indexData.size() * 4, BufferUsageFlagBits::eIndexBuffer);
		memcpy(vbuf.map, vertexData.data(), vertexData.size() * 4);
		memcpy(ibuf.map, indexData.data(), indexData.size() * 4);
		auto gu0 = buffer(sizeof(GfxUbo), BufferUsageFlagBits::eUniformBuffer),
		     gu1 = buffer(sizeof(GfxUbo), BufferUsageFlagBits::eUniformBuffer);
		std::array<HostBuffer *, 2> gu = {&gu0, &gu1};
		Ubo u{};
		for (unsigned eye = 0; eye < 2; ++eye) {
			u.views[eye][1] = eye * h;
			u.views[eye][2] = w;
			u.views[eye][3] = h;
			u.pre[eye][0] = u.pre[eye][1] = -1;
			u.pre[eye][2] = u.pre[eye][3] = 2;
			u.post[eye][0] = atlas ? eye * .5f : 0.f;
			u.post[eye][2] = atlas ? .5f : 1.f;
			u.post[eye][3] = 1.f;
			for (unsigned end = 0; end < 2; ++end) {
				float a = (rolling && end) ? 0.035f : 0.f, ca = cosf(a), sa = sinf(a);
				float m[16] = {ca, 0, 0, -sa, 0, -1, 0, 0, sa, 0, 1, -ca, 0, 0, 0, 0};
				memcpy(end ? u.end[eye] : u.beg[eye], m, sizeof(m));
			}
			GfxUbo data{};
			data.rotation[1] = 1;
			data.rotation[2] = -1;
			memcpy(data.post, u.post[eye], 16);
			memcpy(data.pre, u.pre[eye], 16);
			memcpy(data.begin, u.beg[eye], 64);
			memcpy(data.end, u.end[eye], 64);
			memcpy(gu[eye]->map, &data, sizeof(data));
			DescriptorBufferInfo ui(*gu[eye]->buf, 0, sizeof(GfxUbo));
			array<WriteDescriptorSet, 2> wr = {
			    WriteDescriptorSet(dsG[eye], 0, 0, 1, DescriptorType::eCombinedImageSampler, &views[eye]),
			    WriteDescriptorSet(dsG[eye], 1, 0, 1, DescriptorType::eUniformBuffer, nullptr, &ui)};
			dev->updateDescriptorSets(wr, {});
		}
		memcpy(ub.map, &u, sizeof(u));
		auto save = [&](std::string name) {
			std::ofstream out;
			out.exceptions(std::ios::failbit | std::ios::badbit);
			out.open(output + "-" + name + ".rgba", std::ios::binary);
			out.write(static_cast<const char *>(readback.map), size_t(w) * h * 8);
		};
		begin();
		c.bindPipeline(PipelineBindPoint::eCompute, *compute);
		c.bindDescriptorSets(PipelineBindPoint::eCompute, *pl, 0, ds, {});
		c.dispatch((w + 7) / 8, (h + 7) / 8, 2);
		barrier(*target.image, ImageLayout::eGeneral, ImageLayout::eTransferSrcOptimal,
		        AccessFlagBits::eShaderWrite, AccessFlagBits::eTransferRead,
		        PipelineStageFlagBits::eComputeShader, PipelineStageFlagBits::eTransfer);
		c.copyImageToBuffer(*target.image, ImageLayout::eTransferSrcOptimal, *readback.buf, region(target, 0));
		finish();
		save("compute");
		begin();
		ClearValue clear(ClearColorValue(array<float, 4>{0, 0, 0, 1}));
		c.beginRenderPass(RenderPassBeginInfo(*rp, *fb, Rect2D({0, 0}, {w, 2 * h}), clear),
		                  SubpassContents::eInline);
		c.bindPipeline(PipelineBindPoint::eGraphics, *graphics);
		c.bindVertexBuffers(0, *vbuf.buf, DeviceSize(0));
		c.bindIndexBuffer(*ibuf.buf, 0, IndexType::eUint32);
		for (unsigned eye = 0; eye < 2; ++eye) {
			c.setViewport(0, Viewport(0, float(eye * h), float(w), float(h), 0, 1));
			c.setScissor(0, Rect2D({0, int32_t(eye * h)}, {w, h}));
			c.bindDescriptorSets(PipelineBindPoint::eGraphics, *gfxPl, 0, dsG[eye], {});
			c.drawIndexed(uint32_t(indexData.size() / 2), 1, uint32_t(eye * indexData.size() / 2), 0, 0);
		}
		c.endRenderPass();
		barrier(*gfxTarget.image, ImageLayout::eColorAttachmentOptimal, ImageLayout::eTransferSrcOptimal,
		        AccessFlagBits::eColorAttachmentWrite, AccessFlagBits::eTransferRead,
		        PipelineStageFlagBits::eColorAttachmentOutput, PipelineStageFlagBits::eTransfer);
		c.copyImageToBuffer(*gfxTarget.image, ImageLayout::eTransferSrcOptimal, *readback.buf,
		                    region(gfxTarget, 0));
		finish();
		save("mesh");
		for (auto *hb : {&upload, &readback, &ub, &vbuf, &ibuf, &gu0, &gu1})
			dev->unmapMemory(*hb->memory);
	}
	cout << "validation_errors=" << errors << " validation_warnings=" << warnings << '\n';
	return warnings || errors ? 1 : 0;
} catch (const std::exception &e) {
	cerr << e.what() << '\n';
	return 1;
}
