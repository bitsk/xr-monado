// SPDX-License-Identifier: BSL-1.0
// Export actual panel pixel centres, compute LUT knots and indexed strip geometry.
#include "a081_optics.h"
#include "math/m_matrix_2x2.h"
#include "util/u_device.h"
#include "render/render_interface.h"

#include <charconv>
#include <iostream>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

static xrt_uv_triplet
panel_sample(xrt_device &dev, unsigned eye, float u, float v)
{
	xrt_vec2 uv = {u - 0.5f, v - 0.5f};
	m_mat2x2_transform_vec2(&u_device_rotation_right, &uv, &uv);
	xrt_uv_triplet result;
	if (dev.compute_distortion(&dev, eye, uv.x + 0.5f, uv.y + 0.5f, &result) != XRT_SUCCESS)
		throw std::runtime_error("panel distortion calculation failed");
	return result;
}

static std::ofstream
binary_output(const std::string &name)
{
	std::ofstream out;
	out.exceptions(std::ios::failbit | std::ios::badbit);
	out.open(name, std::ios::binary);
	return out;
}

static void
dump(const char *model, unsigned cells, const std::string &prefix, bool edge_grid)
{
	xrt_device dev{};
	xrt_hmd_parts hmd{};
	dev.hmd = &hmd;
	const qiyu_hmd_profile *profile = strcmp(model, "vr700") == 0 ? &qiyu_vr700_profile : &qiyu_a081_profile;
	std::snprintf(dev.serial, sizeof(dev.serial), "%s", profile->serial);
	hmd.view_count = 2;
	dev.compute_distortion = a081_compute_distortion;
	std::vector<float> axis;
	if (edge_grid) {
		for (unsigned i = 0; i <= cells; ++i)
			axis.push_back(a081_mesh_knot(i, cells));
	}
	const u_distortion_mesh_grid grid{cells, edge_grid ? axis.data() : nullptr};
	xrt_result_t ret = cells ? u_distortion_mesh_fill_in_compute(&dev, &grid) : a081_setup_optics(&dev);
	if (ret != XRT_SUCCESS)
		throw std::runtime_error("driver mesh generation failed");
	if (!cells && hmd.distortion.preferred != XRT_DISTORTION_MODEL_MESHUV)
		throw std::runtime_error("driver did not prefer the mesh");
	auto &mesh = hmd.distortion.mesh;
	auto vertices = binary_output(prefix + ".vertices");
	vertices.write(reinterpret_cast<const char *>(mesh.vertices), size_t(mesh.vertex_count) * mesh.stride);
	auto indices = binary_output(prefix + ".indices");
	indices.write(reinterpret_cast<const char *>(mesh.indices), size_t(mesh.index_count_total) * sizeof(int));
	printf("{\"vertices\":%u,\"stride\":%u,\"index_counts\":[%u,%u],\"index_offsets\":[%u,%u],\"lut_dim\":%u}\n",
	       mesh.vertex_count, mesh.stride, mesh.index_counts[0], mesh.index_counts[1], mesh.index_offsets[0],
	       mesh.index_offsets[1], unsigned(RENDER_DISTORTION_IMAGE_DIMENSIONS));
	free(mesh.vertices);
	free(mesh.indices);
	// Alternative tessellations share the same physical polynomial and compute LUT.
	if (cells)
		return;
	auto lut = binary_output(prefix + ".lut");
	auto exact = binary_output(prefix + ".exact");
	const unsigned dim = RENDER_DISTORTION_IMAGE_DIMENSIONS;
	for (unsigned eye = 0; eye < hmd.view_count; ++eye) {
		for (unsigned j = 0; j < dim; ++j) {
			for (unsigned i = 0; i < dim; ++i) {
				auto p = panel_sample(dev, eye, float(i) / (dim - 1), float(j) / (dim - 1));
				lut.write(reinterpret_cast<const char *>(&p), sizeof(p));
			}
		}
		std::vector<xrt_uv_triplet> row(1920);
		for (unsigned y = 0; y < 1832; ++y) {
			for (unsigned x = 0; x < row.size(); ++x)
				row[x] = panel_sample(dev, eye, (x + .5f) / 1920, (y + .5f) / 1832);
			exact.write(reinterpret_cast<const char *>(row.data()), row.size() * sizeof(row[0]));
		}
	}
}

int
main(int argc, char **argv)
try {
	if ((argc != 4 && argc != 5) || (strcmp(argv[1], "vr700") && strcmp(argv[1], "a081"))) {
		std::fprintf(stderr, "usage: a081-optics-samples MODEL CELLS PREFIX (cells=0 uses driver grid)\n");
		return 2;
	}
	unsigned cells;
	auto end = argv[2] + strlen(argv[2]);
	auto parsed = std::from_chars(argv[2], end, cells);
	if (parsed.ec != std::errc{} || parsed.ptr != end)
		return 2;
	if (argc == 5 && (!cells || strcmp(argv[4], "edge") != 0))
		return 2;
	dump(argv[1], cells, argv[3], argc == 5);
	return 0;
} catch (const std::exception &error) {
	std::cerr << error.what() << '\n';
	return 1;
}
