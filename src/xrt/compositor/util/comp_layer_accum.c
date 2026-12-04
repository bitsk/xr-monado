// Copyright 2019-2024, Collabora, Ltd.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Re-assemble a collection of composition layers submitted for a frame.
 *
 * @author Rylie Pavlik <rylie.pavlik@collabora.com>
 * @author Jakob Bornecrantz <jakob@collabora.com>
 * @author Lubosz Sarnecki <lubosz.sarnecki@collabora.com>
 * @ingroup comp_util
 */

#include "comp_layer_accum.h"
#include "util/u_misc.h"
#include "xrt/xrt_compositor.h"
#include "xrt/xrt_limits.h"

// Shared implementation of accumulating a layer with only a single swapchain image.
static xrt_result_t
push_single_swapchain_layer(struct comp_layer_accum *cla, struct xrt_swapchain *xsc, const struct xrt_layer_data *data)
{
	uint32_t layer_id = cla->layer_count;

	struct comp_layer *layer = &cla->layers[layer_id];
	U_ZERO_ARRAY(layer->sc_array);
	layer->sc_array[0] = xsc;
	layer->data = *data;

	cla->layer_count++;

	return XRT_SUCCESS;
}

struct xrt_swapchain *
comp_layer_get_swapchain(const struct comp_layer *cl, uint32_t swapchain_index)
{

	return cl->sc_array[swapchain_index];
}

struct xrt_swapchain *
comp_layer_get_depth_swapchain(const struct comp_layer *cl, uint32_t swapchain_index)
{

	assert(cl->data.type == XRT_LAYER_PROJECTION_DEPTH);
	return cl->sc_array[XRT_MAX_VIEWS + swapchain_index];
}

xrt_result_t
comp_layer_accum_begin(struct comp_layer_accum *cla, const struct xrt_layer_frame_data *data)
{
	cla->data = *data;
	cla->layer_count = 0;

	return XRT_SUCCESS;
}

xrt_result_t
comp_layer_accum_projection(struct comp_layer_accum *cla,
                            struct xrt_swapchain *xsc[XRT_MAX_VIEWS],
                            const struct xrt_layer_data *data)
{

	uint32_t layer_id = cla->layer_count;

	struct comp_layer *layer = &cla->layers[layer_id];
	assert(ARRAY_SIZE(layer->sc_array) >= data->view_count);
	U_ZERO_ARRAY(layer->sc_array);
	for (uint32_t i = 0; i < data->view_count; ++i) {
		layer->sc_array[i] = xsc[i];
	}
	layer->data = *data;

	cla->layer_count++;

	return XRT_SUCCESS;
}

xrt_result_t
comp_layer_accum_projection_depth(struct comp_layer_accum *cla,
                                  struct xrt_swapchain *xsc[XRT_MAX_VIEWS],
                                  struct xrt_swapchain *d_xsc[XRT_MAX_VIEWS],
                                  const struct xrt_layer_data *data)
{

	uint32_t layer_id = cla->layer_count;

	struct comp_layer *layer = &cla->layers[layer_id];
	U_ZERO_ARRAY(layer->sc_array);
	for (uint32_t i = 0; i < data->view_count; ++i) {
		layer->sc_array[i] = xsc[i];
		layer->sc_array[XRT_MAX_VIEWS + i] = d_xsc[i];
	}
	layer->data = *data;

	cla->layer_count++;

	return XRT_SUCCESS;
}

xrt_result_t
comp_layer_accum_quad(struct comp_layer_accum *cla, struct xrt_swapchain *xsc, const struct xrt_layer_data *data)
{
	return push_single_swapchain_layer(cla, xsc, data);
}

xrt_result_t
comp_layer_accum_cube(struct comp_layer_accum *cla, struct xrt_swapchain *xsc, const struct xrt_layer_data *data)
{
	return push_single_swapchain_layer(cla, xsc, data);
}

xrt_result_t
comp_layer_accum_cylinder(struct comp_layer_accum *cla, struct xrt_swapchain *xsc, const struct xrt_layer_data *data)
{
	return push_single_swapchain_layer(cla, xsc, data);
}

xrt_result_t
comp_layer_accum_equirect1(struct comp_layer_accum *cla, struct xrt_swapchain *xsc, const struct xrt_layer_data *data)
{
	return push_single_swapchain_layer(cla, xsc, data);
}

xrt_result_t
comp_layer_accum_equirect2(struct comp_layer_accum *cla, struct xrt_swapchain *xsc, const struct xrt_layer_data *data)
{
	return push_single_swapchain_layer(cla, xsc, data);
}


static xrt_result_t
hold_image(struct comp_layer_image_refs *refs, struct xrt_swapchain *xsc, uint32_t index)
{
	if (xsc == NULL || index >= xsc->image_count || refs->count == ARRAY_SIZE(refs->images)) {
		return XRT_ERROR_INVALID_ARGUMENT;
	}
	xrt_result_t ret = xrt_swapchain_inc_image_use(xsc, index);
	if (ret != XRT_SUCCESS) {
		return ret;
	}
	xrt_swapchain_reference(&refs->images[refs->count].xsc, xsc);
	refs->images[refs->count++].index = index;
	return XRT_SUCCESS;
}

static xrt_result_t
release_to(struct comp_layer_image_refs *refs, uint32_t count)
{
	while (refs->count > count) {
		uint32_t i = refs->count - 1;
		xrt_result_t ret = xrt_swapchain_dec_image_use(refs->images[i].xsc, refs->images[i].index);
		if (ret != XRT_SUCCESS) {
			return ret;
		}
		xrt_swapchain_reference(&refs->images[i].xsc, NULL);
		refs->count = i;
	}
	return XRT_SUCCESS;
}

xrt_result_t
comp_layer_image_refs_add(struct comp_layer_image_refs *refs,
                          const struct xrt_layer_data *data,
                          struct xrt_swapchain *const *color,
                          struct xrt_swapchain *const *depth)
{
	uint32_t start = refs->count;
	switch (data->type) {
	case XRT_LAYER_PROJECTION:
	case XRT_LAYER_PROJECTION_DEPTH: {
		if (data->view_count > XRT_MAX_VIEWS) {
			return XRT_ERROR_INVALID_ARGUMENT;
		}
		bool has_depth = data->type == XRT_LAYER_PROJECTION_DEPTH;
		for (uint32_t v = 0; v < data->view_count; ++v) {
			const struct xrt_sub_image *sub = has_depth ? &data->depth.v[v].sub : &data->proj.v[v].sub;
			xrt_result_t ret = hold_image(refs, color[v], sub->image_index);
			if (ret == XRT_SUCCESS && has_depth) {
				ret = hold_image(refs, depth[v], data->depth.d[v].sub.image_index);
			}
			if (ret != XRT_SUCCESS) {
				xrt_result_t cleanup = release_to(refs, start);
				return cleanup == XRT_SUCCESS ? ret : cleanup;
			}
		}
		return XRT_SUCCESS;
	}
	case XRT_LAYER_QUAD: return hold_image(refs, color[0], data->quad.sub.image_index);
	case XRT_LAYER_CUBE: return hold_image(refs, color[0], data->cube.sub.image_index);
	case XRT_LAYER_CYLINDER: return hold_image(refs, color[0], data->cylinder.sub.image_index);
	case XRT_LAYER_EQUIRECT1: return hold_image(refs, color[0], data->equirect1.sub.image_index);
	case XRT_LAYER_EQUIRECT2: return hold_image(refs, color[0], data->equirect2.sub.image_index);
	case XRT_LAYER_PASSTHROUGH: return XRT_SUCCESS; // No swapchain owned by the application.
	default: return XRT_ERROR_INVALID_ARGUMENT;
	}
}

xrt_result_t
comp_layer_image_refs_hold(struct comp_layer_image_refs *refs, const struct comp_layer_accum *layers)
{
	assert(refs->count == 0);
	for (uint32_t i = 0; i < layers->layer_count; ++i) {
		const struct comp_layer *l = &layers->layers[i];
		xrt_result_t ret = comp_layer_image_refs_add(refs, &l->data, l->sc_array, l->sc_array + XRT_MAX_VIEWS);
		if (ret != XRT_SUCCESS) {
			xrt_result_t cleanup = release_to(refs, 0);
			return cleanup == XRT_SUCCESS ? ret : cleanup;
		}
	}
	return XRT_SUCCESS;
}

xrt_result_t
comp_layer_image_refs_release(struct comp_layer_image_refs *refs)
{
	return release_to(refs, 0);
}
