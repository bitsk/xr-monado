// Copyright 2020-2024, Collabora, Ltd.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Display-phase and GPU-completion pacing.
 * @author Jakob Bornecrantz <jakob@collabora.com>
 * @ingroup aux_util
 */

#include "math/m_api.h"
#include "os/os_time.h"
#include "os/os_threading.h"

#include "util/u_var.h"
#include "util/u_time.h"
#include "util/u_misc.h"
#include "util/u_debug.h"
#include "util/u_pacing.h"
#include "util/u_metrics.h"
#include "util/u_logging.h"
#include "util/u_live_stats.h"
#include "util/u_trace_marker.h"

#include <stdio.h>
#include <assert.h>
#include <stdatomic.h>

/*
 *
 * Structs and defines.
 *
 */

DEBUG_GET_ONCE_FLOAT_OPTION(present_to_display_offset_ms, "U_PACING_COMP_PRESENT_TO_DISPLAY_OFFSET_MS", 4.0f)
DEBUG_GET_ONCE_BOOL_OPTION(live_stats, "U_PACING_LIVE_STATS", false)

// We keep track of this number of frames.
#define FRAME_COUNT 8

/*
 * Internal helper for keeping track of frame data.
 */
struct frame
{
	//! An arbitrary id that identifies this frame. Set in `pc_predict`.
	int64_t frame_id;

	//! When should the compositor wake up. Set in `pc_predict`.
	int64_t predicted_wake_up_time_ns;

	//! When should the compositor present the frame.
	int64_t predicted_present_time_ns;

	//! When should the frame be displayed.
	int64_t predicted_display_time_ns;

	//! The period that the pacer used for this frame.
	int64_t predicted_display_period_ns;

	//! When this frame was last used for a prediction. Set in `pc_predict`.
	int64_t when_predict_ns;

	/*!
	 * When the compositor woke up after its equivalent of wait_frame.
	 * Set in `pc_mark_point` with `U_TIMING_POINT_WAKE_UP`.
	 */
	int64_t when_woke_ns;

	/*!
	 * When the compositor began rendering a frame. Set in `pc_mark_point`
	 * with `U_TIMING_POINT_BEGIN`.
	 */
	int64_t when_began_ns;

	/*!
	 * When the compositor began submitting the work to the GPU, after
	 * it completed building the command buffers. Set in `pc_mark_point`
	 * with `U_TIMING_POINT_SUBMIT_BEGIN`.
	 */
	int64_t when_submit_began_ns;

	/*!
	 * When the compositor completed submitting the work to the GPU. Set in
	 * `pc_mark_point` with `U_TIMING_POINT_SUBMIT_END`.
	 */
	int64_t when_submit_end_ns;
};

/*!
 * A very simple pacer that tries it best to pace a compositor. Used when the
 * compositor can't get any good or limited feedback from the presentation
 * engine about timing.
 */
struct phase_timing
{
	struct u_pacing_compositor base;

	/*!
	 * The periodicity of the display.
	 */
	int64_t frame_period_ns;

	/*!
	 * When the last frame was presented, not displayed.
	 */
	int64_t last_present_time_ns;

	/*!
	 * Very often the present time that we get from the system is only when
	 * the display engine starts scanning out from the buffers we provided,
	 * and not when the pixels turned into photons that the user sees.
	 */
	struct u_var_draggable_f32 present_to_display_offset_ms;

	//! Session changes and fence completions serialize here. Prediction reads the budgets lock-free.
	struct os_mutex completion_lock;
	int64_t first_session_frame_id;
	atomic_int_fast64_t gpu_budget_ns;
	atomic_int_fast64_t completion_interval_ns;
	int64_t last_completion_ns;
	int64_t cpu_budget_ns;
	int64_t last_target_ns;
	bool scan_every_vblank;
	int64_t last_vblank_ns;
	//! Recent FIRST_PIXEL_OUT wake times. These are upper bounds on scan start.
	int64_t scan_observations[32];
	unsigned next_scan_observation;
	int64_t last_observed_id;
	int64_t last_observed_edge_ns;
	int64_t fifo_delay_ns;

	//! This won't run out, trust me.
	int64_t frame_id_generator;

	//! Frames we keep track off.
	struct frame frames[FRAME_COUNT];

	//! Live stats we keep track off.
	struct u_live_stats_ns cpu, draw, submit, gpu, gpu_delay, total_frame;
};


/*
 *
 * Helper functions.
 *
 */

static inline struct phase_timing *
phase_timing(struct u_pacing_compositor *upc)
{
	return (struct phase_timing *)upc;
}

static struct frame *
get_frame_or_null(struct phase_timing *ft, int64_t frame_id)
{
	uint64_t index = (uint64_t)frame_id % FRAME_COUNT;
	struct frame *f = &ft->frames[index];

	if (f->frame_id == frame_id) {
		return f;
	}
	// Just drop it, doesn't happen during normal operation.
	return NULL;
}

static struct frame *
get_new_frame(struct phase_timing *ft)
{
	int64_t frame_id = ++ft->frame_id_generator;

	uint64_t index = (uint64_t)frame_id % FRAME_COUNT;
	struct frame *f = &ft->frames[index];

	// We don't care if it has been fully finished.
	U_ZERO(f);
	f->frame_id = frame_id;

	return f;
}

// Limit one delayed observation to two periods. Attack faster than decay so
// sustained changes move the wake time, while a single stall cannot wind it up.
static int64_t
update_budget(int64_t previous, int64_t measured, int64_t period)
{
	int64_t sample = MIN(measured, 2 * period);
	return previous + (sample - previous) / (sample > previous ? 2 : 8);
}

static void
pc_begin_session(struct u_pacing_compositor *upc)
{
	struct phase_timing *ft = phase_timing(upc);
	ft->last_target_ns = 0;
	ft->last_vblank_ns = 0;
	U_ZERO_ARRAY(ft->scan_observations);
	ft->fifo_delay_ns = 0;
	ft->last_observed_id = ft->frame_id_generator;
	ft->last_observed_edge_ns = 0;
	ft->cpu_budget_ns = 0;
	os_mutex_lock(&ft->completion_lock);
	ft->first_session_frame_id = ft->frame_id_generator + 1;
	ft->last_completion_ns = 0;
	atomic_store_explicit(&ft->gpu_budget_ns, ft->frame_period_ns / 2, memory_order_relaxed);
	atomic_store_explicit(&ft->completion_interval_ns, ft->frame_period_ns, memory_order_relaxed);
	os_mutex_unlock(&ft->completion_lock);
}

static void
pc_gpu_complete(struct u_pacing_compositor *upc, int64_t frame_id, int64_t submit_ns, int64_t complete_ns)
{
	struct phase_timing *ft = phase_timing(upc);
	os_mutex_lock(&ft->completion_lock);
	if (frame_id < ft->first_session_frame_id) {
		os_mutex_unlock(&ft->completion_lock);
		return;
	}
	int64_t period = ft->frame_period_ns;
	int64_t budget = atomic_load_explicit(&ft->gpu_budget_ns, memory_order_relaxed);
	atomic_store_explicit(&ft->gpu_budget_ns, update_budget(budget, complete_ns - submit_ns, period),
	                      memory_order_relaxed);
	if (ft->last_completion_ns != 0) {
		int64_t interval = MIN(complete_ns - ft->last_completion_ns, 4 * period);
		int64_t average = atomic_load_explicit(&ft->completion_interval_ns, memory_order_relaxed);
		atomic_store_explicit(&ft->completion_interval_ns, average + (interval - average) / 4,
		                      memory_order_relaxed);
	}
	ft->last_completion_ns = complete_ns;
	os_mutex_unlock(&ft->completion_lock);
}

static int64_t
calc_display_time(struct phase_timing *ft, int64_t present_time_ns)
{
	double offset_ms = ft->present_to_display_offset_ms.val;
	int64_t offset_ns = time_ms_f_to_ns(offset_ms);
	return present_time_ns + offset_ns;
}

static void
print_and_reset(struct phase_timing *ft)
{
	struct u_pp_sink_stack_only sink;
	u_pp_delegate_t dg = u_pp_sink_stack_only_init(&sink);

	u_pp(dg, "Compositor frame timing:\n");
	u_ls_ns_print_header(dg);
	u_pp(dg, "\n");
	u_ls_ns_print_and_reset(&ft->cpu, dg);
	u_pp(dg, "\n");
	u_ls_ns_print_and_reset(&ft->draw, dg);
	u_pp(dg, "\n");
	u_ls_ns_print_and_reset(&ft->submit, dg);
	u_pp(dg, "\n");
	u_ls_ns_print_and_reset(&ft->gpu, dg);
	u_pp(dg, "\n");
	u_ls_ns_print_and_reset(&ft->gpu_delay, dg);
	u_pp(dg, "\n");
	u_ls_ns_print_and_reset(&ft->total_frame, dg);

	U_LOG_I("%s", sink.buffer);
}

static void
calc_frame_stats(struct phase_timing *ft, struct frame *f)
{
	if (!debug_get_bool_option_live_stats()) {
		return;
	}

	int64_t cpu_ns = f->when_began_ns - f->when_woke_ns;
	int64_t draw_ns = f->when_submit_began_ns - f->when_began_ns;
	int64_t submit_ns = f->when_submit_end_ns - f->when_submit_began_ns;

	bool full = false;
	full |= u_ls_ns_add(&ft->cpu, cpu_ns);
	full |= u_ls_ns_add(&ft->draw, draw_ns);
	full |= u_ls_ns_add(&ft->submit, submit_ns);

	if (full) {
		print_and_reset(ft);
	}
}

static void
calc_gpu_stats(struct phase_timing *ft, struct frame *f, int64_t gpu_start_ns, int64_t gpu_end_ns)
{
	if (!debug_get_bool_option_live_stats()) {
		return;
	}

	int64_t then_ns = f->when_submit_began_ns;
	int64_t delay_ns = gpu_start_ns > then_ns ? gpu_start_ns - then_ns : 0;
	int64_t gpu_ns = gpu_end_ns - gpu_start_ns;
	int64_t frame_ns = gpu_end_ns - f->when_woke_ns;

	bool full = false;
	full |= u_ls_ns_add(&ft->gpu, gpu_ns);
	full |= u_ls_ns_add(&ft->gpu_delay, delay_ns);
	full |= u_ls_ns_add(&ft->total_frame, frame_ns);

	if (full) {
		print_and_reset(ft);
	}
}


/*
 *
 * Member functions.
 *
 */

static void
pc_predict(struct u_pacing_compositor *upc,
           int64_t now_ns,
           int64_t *out_frame_id,
           int64_t *out_wake_up_time_ns,
           int64_t *out_desired_present_time_ns,
           int64_t *out_present_slop_ns,
           int64_t *out_predicted_display_time_ns,
           int64_t *out_predicted_display_period_ns,
           int64_t *out_min_display_period_ns)
{
	struct phase_timing *ft = phase_timing(upc);

	struct frame *f = get_new_frame(ft);

	int64_t frame_id = f->frame_id;
	int64_t period = ft->frame_period_ns;
	int64_t gpu_budget = atomic_load_explicit(&ft->gpu_budget_ns, memory_order_relaxed);
	int64_t lead = MIN(2 * period, gpu_budget + ft->cpu_budget_ns + U_TIME_HALF_MS_IN_NS);
	// An independent warp can still meet the next scan after a heavy source
	// frame. Its queue/fence budget controls wake-up lead. Counting that lead
	// again when choosing a scan would deliberately skip a display interval.
	// With queued FIFO frames, a late CPU wake can still submit for the next
	// free scan. Skipping a work slot here puts a bubble in that queue.
	int64_t margin = lead;
	if (ft->scan_every_vblank && ft->last_target_ns) {
		margin = ft->last_observed_edge_ns ? -period + 1 : U_TIME_HALF_MS_IN_NS;
	}
	int64_t earliest = MAX(now_ns + margin, ft->last_target_ns + period / 2);
	int64_t phase = ft->last_present_time_ns;
	int64_t steps = MAX(INT64_C(0), (earliest - phase + period - 1) / period);
	int64_t desired_present_time_ns = phase + steps * period;
	int64_t scan_ns = desired_present_time_ns + ft->fifo_delay_ns;
	if (ft->scan_every_vblank && ft->last_observed_edge_ns) {
		// FIFO can display only one ID per scan. A delay measured for one
		// older frame is not an offset to add to every future work slot.
		int64_t fifo_edge = ft->last_observed_edge_ns + (frame_id - ft->last_observed_id) * period;
		int64_t ready_steps = MAX(INT64_C(0), (now_ns + lead - phase + period - 1) / period);
		scan_ns = MAX(phase + ready_steps * period, fifo_edge);
	}
	int64_t predicted_display_time_ns = calc_display_time(ft, scan_ns);

	int64_t wake_up_time_ns = MAX(now_ns, desired_present_time_ns - lead);
	int64_t present_slop_ns = U_TIME_HALF_MS_IN_NS;
	int64_t observed = atomic_load_explicit(&ft->completion_interval_ns, memory_order_relaxed);
	int64_t target_interval = ft->last_target_ns ? desired_present_time_ns - ft->last_target_ns : period;
	int64_t predicted_display_period_ns = MAX(INT64_C(1), (MAX(observed, target_interval) + period / 2) / period) * period;
	ft->last_target_ns = desired_present_time_ns;
	int64_t min_display_period_ns = ft->frame_period_ns;

	// Set the frame info.
	f->predicted_wake_up_time_ns = wake_up_time_ns;
	f->predicted_present_time_ns = desired_present_time_ns;
	f->predicted_display_time_ns = predicted_display_time_ns;
	f->predicted_display_period_ns = predicted_display_period_ns;

	*out_frame_id = frame_id;
	*out_wake_up_time_ns = wake_up_time_ns;
	*out_desired_present_time_ns = desired_present_time_ns;
	*out_present_slop_ns = present_slop_ns;
	*out_predicted_display_time_ns = predicted_display_time_ns;
	*out_predicted_display_period_ns = predicted_display_period_ns;
	*out_min_display_period_ns = min_display_period_ns;

	if (!u_metrics_is_active()) {
		return;
	}

	struct u_metrics_system_frame umsf = {
	    .frame_id = frame_id,
	    .predicted_display_time_ns = predicted_display_time_ns,
	    .predicted_display_period_ns = predicted_display_period_ns,
	    .desired_present_time_ns = desired_present_time_ns,
	    .wake_up_time_ns = wake_up_time_ns,
	    .present_slop_ns = present_slop_ns,
	};

	u_metrics_write_system_frame(&umsf);
}

static void
pc_mark_point(struct u_pacing_compositor *upc, enum u_timing_point point, int64_t frame_id, int64_t when_ns,
              int64_t image_wait_ns)
{
	struct phase_timing *ft = phase_timing(upc);
	struct frame *f = get_frame_or_null(ft, frame_id);

	// Just drop info if no frame found.
	if (f == NULL) {
		return;
	}

	// To help validate calling code.
	switch (point) {
	case U_TIMING_POINT_WAKE_UP: f->when_woke_ns = when_ns; break;
	case U_TIMING_POINT_BEGIN: f->when_began_ns = when_ns; break;
	case U_TIMING_POINT_SUBMIT_BEGIN:
		f->when_submit_began_ns = when_ns;
		// Swapchain availability is backpressure from past frames, not CPU work for the next frame.
		int64_t cpu_work_ns = when_ns - f->when_woke_ns - image_wait_ns;
		assert(cpu_work_ns >= 0);
		ft->cpu_budget_ns = update_budget(ft->cpu_budget_ns, cpu_work_ns, ft->frame_period_ns);
		break;
	case U_TIMING_POINT_SUBMIT_END:
		f->when_submit_end_ns = when_ns;
		calc_frame_stats(ft, f);
		break;
	default: assert(false);
	}
}

static void
pc_info(struct u_pacing_compositor *upc,
        int64_t frame_id,
        int64_t desired_present_time_ns,
        int64_t actual_present_time_ns,
        int64_t earliest_present_time_ns,
        int64_t present_margin_ns,
        int64_t when_ns)
{
	struct phase_timing *ft = phase_timing(upc);
	ft->last_present_time_ns = MAX(ft->last_present_time_ns, actual_present_time_ns);
}

static void
pc_info_gpu(
    struct u_pacing_compositor *upc, int64_t frame_id, int64_t gpu_start_ns, int64_t gpu_end_ns, int64_t when_ns)
{
	struct phase_timing *ft = phase_timing(upc);

	struct frame *f = get_frame_or_null(ft, frame_id);
	if (f != NULL) {
		calc_gpu_stats(ft, f, gpu_start_ns, gpu_end_ns);
	}

	if (u_metrics_is_active()) {
		struct u_metrics_system_gpu_info umgi = {
		    .frame_id = frame_id,
		    .gpu_start_ns = gpu_start_ns,
		    .gpu_end_ns = gpu_end_ns,
		    .when_ns = when_ns,
		};

		u_metrics_write_system_gpu_info(&umgi);
	}

#ifdef U_TRACE_PERCETTO // Uses Percetto specific things.
	if (U_TRACE_CATEGORY_IS_ENABLED(timing)) {
#define TE_BEG(TRACK, TIME, NAME) U_TRACE_EVENT_BEGIN_ON_TRACK_DATA(timing, TRACK, TIME, NAME, PERCETTO_I(frame_id))
#define TE_END(TRACK, TIME) U_TRACE_EVENT_END_ON_TRACK(timing, TRACK, TIME)

		TE_BEG(pc_gpu, gpu_start_ns, "gpu");
		TE_END(pc_gpu, gpu_end_ns);

#undef TE_BEG
#undef TE_END
	}
#endif

#ifdef U_TRACE_TRACY
	int64_t diff_ns = gpu_end_ns - gpu_start_ns;
	TracyCPlot("Compositor GPU(ms)", time_ns_to_ms_f(diff_ns));
#endif
}

static void
pc_update_vblank_from_display_control(struct u_pacing_compositor *upc, int64_t last_vblank_ns)
{
	struct phase_timing *ft = phase_timing(upc);

	// This time is the host observation of FIRST_PIXEL_OUT, not an optical measurement.
	ft->last_vblank_ns = last_vblank_ns;
	// A late fence waiter cannot move the display clock. Project recent real
	// observations by whole refresh periods and keep the tightest upper bound.
	const int64_t period = ft->frame_period_ns;
	const unsigned history = ARRAY_SIZE(ft->scan_observations);
	ft->scan_observations[ft->next_scan_observation++ % history] = last_vblank_ns;
	int64_t edge = last_vblank_ns;
	for (unsigned i = 0; i < history; ++i) {
		int64_t observed = ft->scan_observations[i];
		int64_t age = last_vblank_ns - observed;
		if (observed && age < history * period) {
			int64_t scans = (age + period / 2) / period;
			edge = MIN(edge, observed + scans * period);
		}
	}
	ft->last_present_time_ns = MAX(ft->last_present_time_ns, edge);
}

static void
pc_present_bounds(struct u_pacing_compositor *upc, int64_t frame_id, int64_t lower_ns, int64_t upper_ns)
{
	struct phase_timing *ft = phase_timing(upc);
	const int64_t period = ft->frame_period_ns;
	const int64_t edge = ft->last_vblank_ns;
	// A timeout followed by success must bracket a single observed scan event.
	// A wide interval, missing event or out-of-order image cannot identify this frame's scan.
	if (frame_id <= ft->last_observed_id || upper_ns - lower_ns >= period || edge < lower_ns || edge > upper_ns) {
		return;
	}
	struct frame *f = get_frame_or_null(ft, frame_id);
	if (f == NULL) {
		return;
	}
	if (ft->scan_every_vblank && ft->last_observed_edge_ns) {
		const int64_t earliest = ft->last_observed_edge_ns + (frame_id - ft->last_observed_id) * period;
		// FIRST_PIXEL_OUT is observed by a host waiter. Two present IDs
		// assigned to one refresh cannot establish a new scanout anchor.
		if (edge < earliest - period / 2) {
			return;
		}
	}
	ft->last_observed_id = frame_id;
	ft->last_observed_edge_ns = edge;
	int64_t cycles = (edge - f->predicted_present_time_ns + period / 2) / period;
	ft->fifo_delay_ns = MAX(INT64_C(0), cycles) * period;
}

static void
pc_update_present_offset(struct u_pacing_compositor *upc, int64_t frame_id, int64_t present_to_display_offset_ns)
{
	struct phase_timing *ft = phase_timing(upc);

	// not associating with frame IDs right now.
	(void)frame_id;

	double offset_ms = time_ns_to_ms_f(present_to_display_offset_ns);

	ft->present_to_display_offset_ms.val = offset_ms;
}

static void
pc_destroy(struct u_pacing_compositor *upc)
{
	struct phase_timing *ft = phase_timing(upc);

	u_var_remove_root(ft);
	os_mutex_destroy(&ft->completion_lock);
	free(ft);
}


/*
 *
 * 'Exported' functions.
 *
 */

void
u_pc_phase_scan_every_vblank(struct u_pacing_compositor *upc)
{
	phase_timing(upc)->scan_every_vblank = true;
}

xrt_result_t
u_pc_phase_create(int64_t estimated_frame_period_ns, int64_t now_ns, struct u_pacing_compositor **out_upc)
{
	struct phase_timing *ft = U_TYPED_CALLOC(struct phase_timing);
	if (ft == NULL) {
		return XRT_ERROR_ALLOCATION;
	}
	if (os_mutex_init(&ft->completion_lock) != 0) {
		free(ft);
		return XRT_ERROR_THREADING_INIT_FAILURE;
	}
	ft->base.begin_session = pc_begin_session;
	ft->base.predict = pc_predict;
	ft->base.gpu_complete = pc_gpu_complete;
	ft->base.present_bounds = pc_present_bounds;
	ft->base.mark_point = pc_mark_point;
	ft->base.info = pc_info;
	ft->base.info_gpu = pc_info_gpu;
	ft->base.update_vblank_from_display_control = pc_update_vblank_from_display_control;
	ft->base.update_present_offset = pc_update_present_offset;
	ft->base.destroy = pc_destroy;
	ft->frame_period_ns = estimated_frame_period_ns;

	snprintf(ft->cpu.name, ARRAY_SIZE(ft->cpu.name), "cpu");
	snprintf(ft->draw.name, ARRAY_SIZE(ft->draw.name), "draw");
	snprintf(ft->submit.name, ARRAY_SIZE(ft->submit.name), "submit");
	snprintf(ft->gpu.name, ARRAY_SIZE(ft->gpu.name), "gpu");
	snprintf(ft->gpu_delay.name, ARRAY_SIZE(ft->gpu_delay.name), "gpu_delay");
	snprintf(ft->total_frame.name, ARRAY_SIZE(ft->total_frame.name), "total_frame");

	// An arbitrary guess, that happens to be based on Index.
	float present_to_display_offset_ms = debug_get_float_option_present_to_display_offset_ms();

	// Present to display offset, aka vblank to pixel turning into photons.
	ft->present_to_display_offset_ms = (struct u_var_draggable_f32){
	    .val = present_to_display_offset_ms,
	    .min = 1.0, // A lot of things assumes this is not negative.
	    .step = 0.1,
	    .max = +40.0,
	};

	atomic_init(&ft->gpu_budget_ns, estimated_frame_period_ns / 2);
	atomic_init(&ft->completion_interval_ns, estimated_frame_period_ns);
	ft->last_present_time_ns = now_ns;

	// U variable tracking.
	u_var_add_root(ft, "Compositor timing info", true);
	u_var_add_draggable_f32(ft, &ft->present_to_display_offset_ms, "Present to display offset(ms)");
	u_var_add_ro_i64(ft, &ft->frame_period_ns, "Frame period(ns)");
	u_var_add_ro_i64(ft, &ft->last_present_time_ns, "Last present time(ns)");

	// Return value.
	*out_upc = &ft->base;

	U_LOG_I("Display phase pacer, scanout period %.4f ms", time_ns_to_ms_f(estimated_frame_period_ns));

	return XRT_SUCCESS;
}
