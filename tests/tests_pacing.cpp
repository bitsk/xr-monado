// Copyright 2022, Collabora, Ltd.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief Frame pacing tests.
 * @author Rylie Pavlik <rylie.pavlik@collabora.com>
 */

#include <util/u_pacing.h>

#include "catch_amalgamated.hpp"

#include "time_utils.hpp"

#include <iostream>
#include <chrono>
#include <sstream>
#include <iomanip>
#include <queue>

using namespace std::chrono_literals;
using namespace std::chrono;

static constexpr unanoseconds frame_interval_ns(16ms);

namespace {

int64_t
getNextPresentAfterTimestampAndKnownPresent(int64_t timestamp_ns, int64_t known_present_ns)
{

	while (known_present_ns < timestamp_ns) {
		known_present_ns += frame_interval_ns.count();
	}
	return known_present_ns;
}
int64_t
getPresentBefore(int64_t timestamp_ns, int64_t known_present_ns)
{

	while (known_present_ns >= timestamp_ns && known_present_ns > frame_interval_ns.count()) {
		known_present_ns -= frame_interval_ns.count();
	}
	return known_present_ns;
}
int64_t
getNextPresentAfterTimestamp(int64_t timestamp_ns, int64_t known_present_ns)
{
	auto present_before_ns = getPresentBefore(timestamp_ns, known_present_ns);
	return getNextPresentAfterTimestampAndKnownPresent(timestamp_ns, present_before_ns);
}

struct CompositorPredictions
{
	int64_t frame_id{0};
	int64_t wake_up_time_ns{0};
	int64_t desired_present_time_ns{0};
	int64_t present_slop_ns{0};
	int64_t predicted_display_time_ns{0};
	int64_t predicted_display_period_ns{0};
	int64_t min_display_period_ns{0};
};
} // namespace

static void
basicPredictionConsistencyChecks(int64_t now_ns, CompositorPredictions const &predictions)
{
	INFO(predictions.frame_id);
	INFO(now_ns);
	CHECK(predictions.wake_up_time_ns >= now_ns);
	CHECK(predictions.desired_present_time_ns > now_ns);
	CHECK(predictions.desired_present_time_ns > predictions.wake_up_time_ns);
	CHECK(predictions.predicted_display_time_ns > now_ns);
	CHECK(predictions.predicted_display_time_ns > predictions.desired_present_time_ns);
	// display period predicted to be +- 2ms (arbitrary)
	CHECK(unanoseconds(predictions.predicted_display_period_ns) < (frame_interval_ns + unanoseconds(2ms)));
	CHECK(unanoseconds(predictions.predicted_display_period_ns) > (frame_interval_ns - unanoseconds(2ms)));
}

struct SimulatedDisplayTimingData
{
	SimulatedDisplayTimingData(int64_t id, int64_t desired_present_time, int64_t gpu_finish, int64_t now)
	    : frame_id(id), desired_present_time_ns(desired_present_time),
	      actual_present_time_ns(getNextPresentAfterTimestampAndKnownPresent(gpu_finish, desired_present_time)),
	      earliest_present_time_ns(getNextPresentAfterTimestamp(gpu_finish, desired_present_time)),
	      present_margin_ns(earliest_present_time_ns - gpu_finish), now_ns(now)
	{}

	int64_t frame_id;
	int64_t desired_present_time_ns;
	int64_t actual_present_time_ns;
	int64_t earliest_present_time_ns;
	int64_t present_margin_ns;
	int64_t now_ns;
	void
	call_u_pc_info(u_pacing_compositor *upc) const
	{
		std::cout << "frame_id:                 " << frame_id << '\n';
		std::cout << "desired_present_time_ns:  " << desired_present_time_ns << '\n';
		std::cout << "actual_present_time_ns:   " << actual_present_time_ns << '\n';
		std::cout << "earliest_present_time_ns: " << earliest_present_time_ns << '\n';
		std::cout << "present_margin_ns:        " << present_margin_ns << '\n';
		std::cout << "now_ns:                   " << now_ns << "\n" << '\n';
		u_pc_info(upc, frame_id, desired_present_time_ns, actual_present_time_ns, earliest_present_time_ns,
		          present_margin_ns, now_ns);
	}
};
static inline bool
operator>(SimulatedDisplayTimingData const &lhs, SimulatedDisplayTimingData const &rhs)
{
	return lhs.now_ns > rhs.now_ns;
}
using SimulatedDisplayTimingQueue = std::priority_queue<SimulatedDisplayTimingData,
                                                        std::vector<SimulatedDisplayTimingData>,
                                                        std::greater<SimulatedDisplayTimingData>>;

//! Process all simulated timing data in the queue that should be processed by now.
static void
processDisplayTimingQueue(SimulatedDisplayTimingQueue &display_timing_queue, int64_t now_ns, u_pacing_compositor *upc)
{
	while (!display_timing_queue.empty() && display_timing_queue.top().now_ns <= now_ns) {
		display_timing_queue.top().call_u_pc_info(upc);
		display_timing_queue.pop();
	}
}
//! Process all remaining simulated timing data in the queue and return the timestamp of the last one.
static int64_t
drainDisplayTimingQueue(SimulatedDisplayTimingQueue &display_timing_queue, int64_t now_ns, u_pacing_compositor *upc)
{
	while (!display_timing_queue.empty()) {
		now_ns = display_timing_queue.top().now_ns;
		display_timing_queue.top().call_u_pc_info(upc);
		display_timing_queue.pop();
	}
	return now_ns;
}

static void
doFrame(SimulatedDisplayTimingQueue &display_timing_queue,
        u_pacing_compositor *upc,
        MockClock &clock,
        int64_t wake_time_ns,
        int64_t desired_present_time_ns,
        int64_t frame_id,
        unanoseconds wake_delay,
        unanoseconds begin_delay,
        unanoseconds draw_delay,
        unanoseconds submit_delay,
        unanoseconds gpu_time_after_submit)
{
	REQUIRE(clock.now() <= wake_time_ns);
	// wake up (after delay)
	clock.advance_to(wake_time_ns);
	clock.advance(wake_delay);
	processDisplayTimingQueue(display_timing_queue, clock.now(), upc);
	u_pc_mark_point(upc, U_TIMING_POINT_WAKE_UP, frame_id, clock.now(), 0);

	// begin (after delay)
	clock.advance(begin_delay);
	processDisplayTimingQueue(display_timing_queue, clock.now(), upc);
	u_pc_mark_point(upc, U_TIMING_POINT_BEGIN, frame_id, clock.now(), 0);

	// spend cpu time drawing
	clock.advance(draw_delay);
	u_pc_mark_point(upc, U_TIMING_POINT_SUBMIT_BEGIN, frame_id, clock.now(), 0);

	// spend cpu time before submit
	clock.advance(submit_delay);
	processDisplayTimingQueue(display_timing_queue, clock.now(), upc);
	u_pc_mark_point(upc, U_TIMING_POINT_SUBMIT_END, frame_id, clock.now(), 0);

	// spend gpu time before present
	clock.advance(gpu_time_after_submit);
	auto gpu_finish = clock.now();
	auto next_scanout_timepoint = getNextPresentAfterTimestampAndKnownPresent(gpu_finish, desired_present_time_ns);

	REQUIRE(next_scanout_timepoint >= gpu_finish);

	// our wisdom arrives after scanout
	MockClock infoClock;
	infoClock.advance_to(next_scanout_timepoint);
	infoClock.advance(1ms);
	display_timing_queue.push({frame_id, desired_present_time_ns, gpu_finish, infoClock.now()});
}

// u_pc is for the compositor, we should take way less than a frame to do our job.
static constexpr auto wakeDelay = microseconds(20);

static constexpr auto shortBeginDelay = microseconds(20);
static constexpr auto shortDrawDelay = 150us;
static constexpr auto shortSubmitDelay = 50us;
static constexpr auto shortGpuTime = 1ms;


static constexpr auto longBeginDelay = 1ms;
static constexpr auto longDrawDelay = 2ms;
static constexpr auto longGpuTime = 2ms;

TEST_CASE("u_pacing_compositor_display_timing")
{
	u_pacing_compositor *upc = nullptr;
	MockClock clock;
	REQUIRE(XRT_SUCCESS ==
	        u_pc_display_timing_create(frame_interval_ns.count(), &U_PC_DISPLAY_TIMING_CONFIG_DEFAULT, &upc));
	REQUIRE(upc != nullptr);

	clock.advance(1ms);

	CompositorPredictions predictions;
	u_pc_predict(upc, clock.now(), &predictions.frame_id, &predictions.wake_up_time_ns,
	             &predictions.desired_present_time_ns, &predictions.present_slop_ns,
	             &predictions.predicted_display_time_ns, &predictions.predicted_display_period_ns,
	             &predictions.min_display_period_ns);
	basicPredictionConsistencyChecks(clock.now(), predictions);

	auto frame_id = predictions.frame_id;
	SimulatedDisplayTimingQueue queue;


	SECTION("faster than expected")
	{
		// We have a 16ms period
		// wake promptly
		clock.advance(wakeDelay);
		u_pc_mark_point(upc, U_TIMING_POINT_WAKE_UP, frame_id, clock.now(), 0);

		// start promptly
		clock.advance(shortBeginDelay);
		u_pc_mark_point(upc, U_TIMING_POINT_BEGIN, frame_id, clock.now(), 0);

		// spend cpu time drawing
		clock.advance(shortDrawDelay);
		u_pc_mark_point(upc, U_TIMING_POINT_SUBMIT_BEGIN, frame_id, clock.now(), 0);

		// spend a little cpu time submitting the work to the GPU
		clock.advance(shortSubmitDelay);
		u_pc_mark_point(upc, U_TIMING_POINT_SUBMIT_END, frame_id, clock.now(), 0);

		// spend time in gpu rendering until present
		clock.advance(shortGpuTime);
		auto gpu_finish = clock.now();

		auto next_scanout_timepoint =
		    getNextPresentAfterTimestampAndKnownPresent(gpu_finish, predictions.desired_present_time_ns);

		// our wisdom arrives after scanout
		MockClock infoClock;
		infoClock.advance_to(next_scanout_timepoint);
		infoClock.advance(1ms);
		queue.push({frame_id, predictions.desired_present_time_ns, gpu_finish, infoClock.now()});

		// Do basically the same thing a few more frames.
		for (int i = 0; i < 20; ++i) {
			CompositorPredictions loopPred;
			u_pc_predict(upc, clock.now(), &loopPred.frame_id, &loopPred.wake_up_time_ns,
			             &loopPred.desired_present_time_ns, &loopPred.present_slop_ns,
			             &loopPred.predicted_display_time_ns, &loopPred.predicted_display_period_ns,
			             &loopPred.min_display_period_ns);
			CHECK(loopPred.frame_id > i);
			INFO("frame id" << loopPred.frame_id);
			INFO(clock.now());
			basicPredictionConsistencyChecks(clock.now(), loopPred);
			doFrame(queue, upc, clock, loopPred.wake_up_time_ns, loopPred.desired_present_time_ns,
			        loopPred.frame_id, wakeDelay, shortBeginDelay, shortDrawDelay, shortSubmitDelay,
			        shortGpuTime);
		}
		// we should now get a shorter time before present to wake up.
		CompositorPredictions newPred;
		u_pc_predict(upc, clock.now(), &newPred.frame_id, &newPred.wake_up_time_ns,
		             &newPred.desired_present_time_ns, &newPred.present_slop_ns,
		             &newPred.predicted_display_time_ns, &newPred.predicted_display_period_ns,
		             &newPred.min_display_period_ns);
		basicPredictionConsistencyChecks(clock.now(), newPred);
		CHECK(unanoseconds(newPred.desired_present_time_ns - newPred.wake_up_time_ns) <
		      unanoseconds(predictions.desired_present_time_ns - predictions.wake_up_time_ns));
		CHECK(unanoseconds(newPred.desired_present_time_ns - newPred.wake_up_time_ns) >
		      unanoseconds(shortDrawDelay + shortSubmitDelay + shortGpuTime));
	}

	SECTION("slower than desired")
	{
		// We have a 16ms period
		// wake promptly
		clock.advance(wakeDelay);
		u_pc_mark_point(upc, U_TIMING_POINT_WAKE_UP, frame_id, clock.now(), 0);

		// waste time before beginframe
		clock.advance(longBeginDelay);
		u_pc_mark_point(upc, U_TIMING_POINT_BEGIN, frame_id, clock.now(), 0);

		// spend cpu time drawing
		clock.advance(longDrawDelay);
		u_pc_mark_point(upc, U_TIMING_POINT_SUBMIT_BEGIN, frame_id, clock.now(), 0);

		// spend a little cpu time submitting the work to the GPU
		clock.advance(shortSubmitDelay);
		u_pc_mark_point(upc, U_TIMING_POINT_SUBMIT_END, frame_id, clock.now(), 0);

		// spend time in gpu rendering until present
		clock.advance(longGpuTime);
		auto gpu_finish = clock.now();

		auto next_scanout_timepoint =
		    getNextPresentAfterTimestampAndKnownPresent(gpu_finish, predictions.desired_present_time_ns);

		REQUIRE(next_scanout_timepoint > gpu_finish);


		// our wisdom arrives after scanout
		MockClock infoClock;
		infoClock.advance_to(next_scanout_timepoint);
		infoClock.advance(1ms);
		queue.push({frame_id, predictions.desired_present_time_ns, gpu_finish, infoClock.now()});

		// Do basically the same thing a few more frames.
		for (int i = 0; i < 50; ++i) {
			CompositorPredictions loopPred;
			u_pc_predict(upc, clock.now(), &loopPred.frame_id, &loopPred.wake_up_time_ns,
			             &loopPred.desired_present_time_ns, &loopPred.present_slop_ns,
			             &loopPred.predicted_display_time_ns, &loopPred.predicted_display_period_ns,
			             &loopPred.min_display_period_ns);
			INFO(loopPred.frame_id);
			INFO(clock.now());
			basicPredictionConsistencyChecks(clock.now(), loopPred);
			doFrame(queue, upc, clock, loopPred.wake_up_time_ns, loopPred.desired_present_time_ns,
			        loopPred.frame_id, wakeDelay, longBeginDelay, longDrawDelay, shortSubmitDelay,
			        longGpuTime);
		}

		// we should now get a bigger time before present to wake up.
		CompositorPredictions newPred;
		u_pc_predict(upc, clock.now(), &newPred.frame_id, &newPred.wake_up_time_ns,
		             &newPred.desired_present_time_ns, &newPred.present_slop_ns,
		             &newPred.predicted_display_time_ns, &newPred.predicted_display_period_ns,
		             &newPred.min_display_period_ns);
		basicPredictionConsistencyChecks(clock.now(), newPred);
		CHECK(unanoseconds(newPred.desired_present_time_ns - newPred.wake_up_time_ns) >
		      unanoseconds(longBeginDelay + longDrawDelay + shortSubmitDelay + longGpuTime));
	}

	u_pc_destroy(&upc);
}

TEST_CASE("u_pacing_compositor_phase")
{
	MockClock clock;
	u_pacing_compositor *upc = nullptr;
	REQUIRE(XRT_SUCCESS == u_pc_phase_create(frame_interval_ns.count(), clock.now(), &upc));
	REQUIRE(upc != nullptr);

	clock.advance(1ms);

	SECTION("Standalone predictions")
	{
		CompositorPredictions predictions;
		u_pc_predict(upc, clock.now(), &predictions.frame_id, &predictions.wake_up_time_ns,
		             &predictions.desired_present_time_ns, &predictions.present_slop_ns,
		             &predictions.predicted_display_time_ns, &predictions.predicted_display_period_ns,
		             &predictions.min_display_period_ns);
		basicPredictionConsistencyChecks(clock.now(), predictions);
	}
	SECTION("Consistency in loop")
	{
		SimulatedDisplayTimingQueue queue;
		SECTION("Fast")
		{

			for (int i = 0; i < 10; ++i) {
				CompositorPredictions predictions;
				u_pc_predict(upc, clock.now(), &predictions.frame_id, &predictions.wake_up_time_ns,
				             &predictions.desired_present_time_ns, &predictions.present_slop_ns,
				             &predictions.predicted_display_time_ns,
				             &predictions.predicted_display_period_ns,
				             &predictions.min_display_period_ns);
				INFO(predictions.frame_id);
				INFO(clock.now());
				basicPredictionConsistencyChecks(clock.now(), predictions);
				doFrame(queue, upc, clock, predictions.wake_up_time_ns,
				        predictions.desired_present_time_ns, predictions.frame_id, wakeDelay,
				        shortBeginDelay, shortDrawDelay, shortSubmitDelay, shortGpuTime);
			}
			drainDisplayTimingQueue(queue, clock.now(), upc);
		}
		SECTION("Slow")
		{
			for (int i = 0; i < 10; ++i) {
				CompositorPredictions predictions;
				u_pc_predict(upc, clock.now(), &predictions.frame_id, &predictions.wake_up_time_ns,
				             &predictions.desired_present_time_ns, &predictions.present_slop_ns,
				             &predictions.predicted_display_time_ns,
				             &predictions.predicted_display_period_ns,
				             &predictions.min_display_period_ns);
				INFO(predictions.frame_id);
				INFO(clock.now());
				basicPredictionConsistencyChecks(clock.now(), predictions);
				doFrame(queue, upc, clock, predictions.wake_up_time_ns,
				        predictions.desired_present_time_ns, predictions.frame_id, wakeDelay,
				        longBeginDelay, longDrawDelay, shortSubmitDelay, longGpuTime);
			}
			drainDisplayTimingQueue(queue, clock.now(), upc);
		}
	}
	u_pc_destroy(&upc);
}

TEST_CASE("Display phase pacer follows completed GPU work and reports missed refreshes")
{
	const int64_t period = 11112963;
	const int64_t start = period * 100;
	u_pacing_compositor *upc = nullptr;
	REQUIRE(u_pc_phase_create(period, start, &upc) == XRT_SUCCESS);
	auto predict = [&](int64_t now) {
		CompositorPredictions p;
		u_pc_predict(upc, now, &p.frame_id, &p.wake_up_time_ns, &p.desired_present_time_ns,
		             &p.present_slop_ns, &p.predicted_display_time_ns, &p.predicted_display_period_ns,
		             &p.min_display_period_ns);
		return p;
	};
	auto p = predict(start);
	int64_t cold = p.desired_present_time_ns - p.wake_up_time_ns;
	int64_t completed = start;
	for (int i = 0; i < 20; ++i) {
		completed += 2 * period;
		upc->gpu_complete(upc, p.frame_id, completed - 8 * period, completed);
		p = predict(completed);
	}
	CHECK(p.predicted_display_period_ns == 2 * period);
	CHECK(p.desired_present_time_ns - p.wake_up_time_ns > cold);
	CHECK(p.desired_present_time_ns - p.wake_up_time_ns <= 2 * period);
	for (int i = 0; i < 80; ++i) {
		completed += period;
		upc->gpu_complete(upc, p.frame_id, completed - period / 3 + (i % 2 ? 100000 : -100000), completed);
		p = predict(completed);
	}
	CHECK(p.predicted_display_period_ns == period);
	CHECK(p.desired_present_time_ns - p.wake_up_time_ns < cold);
	auto next = predict(completed);
	CHECK(next.desired_present_time_ns == p.desired_present_time_ns + period);
	u_pc_update_vblank_from_display_control(upc, next.desired_present_time_ns + period / 32);
	auto missed = predict(next.desired_present_time_ns + 2 * period);
	CHECK(missed.predicted_display_period_ns == 3 * period);
	CHECK(missed.wake_up_time_ns >= next.desired_present_time_ns + 2 * period);

	// A warm-up session stopped. Its final GPU submission can complete after the next session begins.
	int64_t resumed = missed.desired_present_time_ns + 403 * period;
	upc->begin_session(upc);
	upc->gpu_complete(upc, missed.frame_id, resumed - 5 * period, resumed);
	auto first = predict(resumed);
	CHECK(first.frame_id == missed.frame_id + 1);
	CHECK(first.predicted_display_period_ns == period);
	CHECK(first.desired_present_time_ns - first.wake_up_time_ns == cold);
	upc->gpu_complete(upc, first.frame_id, first.desired_present_time_ns - period / 2,
	                  first.desired_present_time_ns);
	auto second = predict(first.wake_up_time_ns + period);
	CHECK(second.predicted_display_period_ns == period);
	CHECK(second.desired_present_time_ns - first.desired_present_time_ns == period);

	// Returning from a blocked acquisition changes wall time but does not make CPU recording slower.
	auto lead_after_acquiring = [&](int64_t blocked) {
		upc->begin_session(upc);
		auto frame = predict(resumed);
		const int64_t cpu_work_ns = period / 8;
		u_pc_mark_point(upc, U_TIMING_POINT_WAKE_UP, frame.frame_id, resumed, 0);
		u_pc_mark_point(upc, U_TIMING_POINT_SUBMIT_BEGIN, frame.frame_id,
		                resumed + blocked + cpu_work_ns, blocked);
		auto next = predict(resumed + blocked + cpu_work_ns);
		return next.desired_present_time_ns - next.wake_up_time_ns;
	};
	auto busy_lead = lead_after_acquiring(0);
	CHECK(busy_lead > cold);
	CHECK(lead_after_acquiring(period) == busy_lead);
	CHECK(lead_after_acquiring(2 * period) == busy_lead);
	u_pc_destroy(&upc);
}

TEST_CASE("Late warp targets the next physical scan when the scene budget exceeds its remaining time")
{
	const int64_t period = 11112963;
	const int64_t start = period * 100;
	u_pacing_compositor *upc = nullptr;
	REQUIRE(u_pc_phase_create(period, start, &upc) == XRT_SUCCESS);
	u_pc_phase_scan_every_vblank(upc);
	auto predict = [&](int64_t now) {
		CompositorPredictions p;
		u_pc_predict(upc, now, &p.frame_id, &p.wake_up_time_ns, &p.desired_present_time_ns,
		             &p.present_slop_ns, &p.predicted_display_time_ns, &p.predicted_display_period_ns,
		             &p.min_display_period_ns);
		return p;
	};
	auto first = predict(start);
	auto next_scan = first.desired_present_time_ns + period;
	auto late = predict(next_scan - 1000000);
	CHECK(late.desired_present_time_ns == next_scan);
	CHECK(late.wake_up_time_ns >= next_scan - 1000000);
	auto missed = predict(next_scan + 2 * period);
	CHECK(missed.desired_present_time_ns == next_scan + 3 * period);
	CHECK(missed.predicted_display_period_ns == 3 * period);
	u_pc_destroy(&upc);
}

TEST_CASE("FIFO scan feedback corrects display prediction independently of render scheduling")
{
	const int64_t period = 11112963;
	const int64_t start = period * 100;
	u_pacing_compositor *upc = nullptr;
	REQUIRE(u_pc_phase_create(period, start, &upc) == XRT_SUCCESS);
	auto predict = [&](int64_t now) {
		CompositorPredictions p;
		u_pc_predict(upc, now, &p.frame_id, &p.wake_up_time_ns, &p.desired_present_time_ns,
		             &p.present_slop_ns, &p.predicted_display_time_ns, &p.predicted_display_period_ns,
		             &p.min_display_period_ns);
		return p;
	};
	auto first = predict(start);
	auto second = predict(first.wake_up_time_ns);
	const int64_t offset = first.predicted_display_time_ns - first.desired_present_time_ns;
	const int64_t edge = first.desired_present_time_ns + 2 * period;
	u_pc_update_vblank_from_display_control(upc, edge);
	upc->present_bounds(upc, first.frame_id, edge - 1, edge + period);
	auto before = predict(edge);
	CHECK(before.predicted_display_time_ns - before.desired_present_time_ns == offset);

	upc->present_bounds(upc, first.frame_id, edge - 1000, edge + 500);
	auto after = predict(before.wake_up_time_ns);
	CHECK(after.predicted_display_time_ns - after.desired_present_time_ns == offset + 2 * period);
	CHECK(after.desired_present_time_ns - before.desired_present_time_ns == period);
	CHECK(after.wake_up_time_ns - before.wake_up_time_ns == period);
	upc->present_bounds(upc, second.frame_id, edge + 1, edge + 1000);
	auto missing = predict(after.wake_up_time_ns);
	CHECK(missing.predicted_display_time_ns - missing.desired_present_time_ns == offset + 2 * period);

	upc->present_bounds(upc, second.frame_id, edge - 1000, edge + 500);
	upc->present_bounds(upc, first.frame_id, edge - 1000, edge + 500);
	auto refined = predict(missing.wake_up_time_ns);
	CHECK(refined.predicted_display_time_ns - refined.desired_present_time_ns == offset + period);
	upc->begin_session(upc);
	u_pc_update_vblank_from_display_control(upc, edge);
	upc->present_bounds(upc, second.frame_id, edge - 1000, edge + 500);
	auto resumed = predict(edge);
	CHECK(resumed.predicted_display_time_ns - resumed.desired_present_time_ns == offset);
	u_pc_destroy(&upc);
}

TEST_CASE("Direct FIFO uses distinct scan edges for consecutive pose targets after a late wake")
{
	constexpr int64_t period = 11112963, start = 100 * period;
	u_pacing_compositor *upc = nullptr;
	REQUIRE(u_pc_phase_create(period, start, &upc) == XRT_SUCCESS);
	u_pc_phase_scan_every_vblank(upc);
	auto predict = [&](int64_t now) {
		CompositorPredictions p;
		u_pc_predict(upc, now, &p.frame_id, &p.wake_up_time_ns, &p.desired_present_time_ns,
		             &p.present_slop_ns, &p.predicted_display_time_ns, &p.predicted_display_period_ns,
		             &p.min_display_period_ns);
		return p;
	};
	auto first = predict(start);
	auto second = predict(first.wake_up_time_ns);
	const int64_t offset = first.predicted_display_time_ns - first.desired_present_time_ns;
	const int64_t edge = first.desired_present_time_ns + 2 * period;
	u_pc_update_vblank_from_display_control(upc, edge);
	upc->present_bounds(upc, first.frame_id, edge - 1000, edge + 500);
	auto third = predict(edge + 100000);
	CHECK(third.wake_up_time_ns == edge + 100000);
	CHECK(third.predicted_display_time_ns == edge + 2 * period + offset);
	// A second ID apparently observed at the same scan cannot remove one
	// period of FIFO latency from all following head-pose predictions.
	upc->present_bounds(upc, second.frame_id, edge - 1000, edge + 500);
	auto fourth = predict(edge + period);
	CHECK(fourth.predicted_display_time_ns == third.predicted_display_time_ns + period);
	CHECK(fourth.desired_present_time_ns == third.desired_present_time_ns + period);
	u_pc_destroy(&upc);
}

TEST_CASE("FIRST_PIXEL_OUT thread wake jitter does not shift the next display target")
{
	constexpr int64_t period = 11112963, start = period * 100;
	u_pacing_compositor *upc = nullptr;
	REQUIRE(u_pc_phase_create(period, start, &upc) == XRT_SUCCESS);
	auto next_target = [&](int64_t observation) {
		u_pc_update_vblank_from_display_control(upc, observation);
		CompositorPredictions p;
		u_pc_predict(upc, observation, &p.frame_id, &p.wake_up_time_ns, &p.desired_present_time_ns,
		             &p.present_slop_ns, &p.predicted_display_time_ns, &p.predicted_display_period_ns,
		             &p.min_display_period_ns);
		return p.desired_present_time_ns;
	};
	// A physical display cannot enter vblank later just because its waiter
	// was delayed. Also cover a missed notification and expiry after a pause.
	CHECK(next_target(start + 40000) == start + period + 40000);
	CHECK(next_target(start + period + 1900000) == start + 2 * period + 40000);
	CHECK(next_target(start + 3 * period + 20000) == start + 4 * period + 20000);
	CHECK(next_target(start + 50 * period + 700000) == start + 51 * period + 700000);
	upc->begin_session(upc);
	CHECK(next_target(start + 51 * period + 1200000) == start + 52 * period + 1200000);
	u_pc_destroy(&upc);
}
