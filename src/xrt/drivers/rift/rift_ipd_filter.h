// Copyright 2026, Aditya Mehra
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The IPD slider's reading turned into the distance in use: a move of the slider is followed at once, the
 *         jitter, spikes and slow drift of a worn or dirty slider never start one.
 * @ingroup drv_rift
 *
 * Each headset's slider jitters at rest by an amount of its own: a few hundredths of a millimetre on a clean one,
 * tenths on a worn or dirty one. That jitter is learned at rest (from how far one reading lies from the next, which a
 * rare spike barely changes). The reading is judged smoothed over RIFT_IPD_SMOOTH_S. A move starts when the reading leaves the distance in use by more than the band
 * (RIFT_IPD_START_MM, or RIFT_IPD_BAND_FACTOR times the jitter if larger), got there within RIFT_IPD_FAST_NS (a hand
 * on the slider; a slower drift is taken over quietly after RIFT_IPD_DRIFT_NS, no notice) and stays out for
 * RIFT_IPD_HOLD_NS (a spike does not). While the slider moves the distance follows it in steps of RIFT_IPD_STEP_MM;
 * once the reading has held still for RIFT_IPD_SETTLE_NS, the distance is the middle of where it held.
 */

#pragma once

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RIFT_IPD_START_MM 0.5f
#define RIFT_IPD_BAND_FACTOR 1.5f
//! The reading is judged smoothed over about this long (a jitter of the readings shrinks, a hand's move does not).
#define RIFT_IPD_SMOOTH_S 0.1f
#define RIFT_IPD_FAST_MM 0.3f
#define RIFT_IPD_FAST_FACTOR 2.0f
#define RIFT_IPD_FAST_NS (1000LL * 1000000LL)
#define RIFT_IPD_HOLD_NS (50LL * 1000000LL)
#define RIFT_IPD_STEP_MM 0.1f
#define RIFT_IPD_SETTLE_NS (500LL * 1000000LL)
#define RIFT_IPD_DRIFT_NS (10000LL * 1000000LL)
//! The jitter: measured over windows of this length at rest; the largest counts, halved every RIFT_IPD_NOISE_HALF_NS.
#define RIFT_IPD_NOISE_WINDOW_NS (2000LL * 1000000LL)
#define RIFT_IPD_NOISE_HALF_NS (60000LL * 1000000LL)
//! A step from one reading to the next counts up to this much (a spike's does not count fully).
#define RIFT_IPD_NOISE_CLIP_MM 1.0f
#define RIFT_IPD_RING 10
#define RIFT_IPD_FIRST 16

struct rift_ipd_filter
{
	//! Readings taken so far for the first distance (its median), RIFT_IPD_FIRST of them.
	int first_count;
	float first_mm[RIFT_IPD_FIRST];
	bool started;
	//! The distance in use, millimetres.
	float mm;
	//! The slider is being moved.
	bool moving;
	//! A reading out of the band since this time (0: none), and on which side (+1 / -1).
	int64_t out_since_ns;
	int out_side;
	//! Where the reading holds still: its range since still_ns.
	float still_min, still_max;
	int64_t still_ns;
	//! The jitter at rest (peak to peak, millimetres), and the current window: sum and count of reading-to-reading
	//! steps, whether a move started in it, its start.
	float noise_mm;
	int64_t noise_decay_ns;
	float last_mm;
	//! The smoothed reading and the time of the last reading.
	float smooth_mm;
	int64_t last_ns;
	double win_sum;
	uint32_t win_count;
	bool win_moved;
	int64_t win_ns;
	//! Readings every RIFT_IPD_FAST_NS / RIFT_IPD_RING, the oldest about RIFT_IPD_FAST_NS ago.
	float ring_mm[RIFT_IPD_RING];
	int64_t ring_ns;
	int ring_next, ring_count;
	//! Out of the band without a hand's speed (a drift) since this time (0: not).
	int64_t drift_since_ns;
	//! Set when a drift was taken over (for the log); the caller clears it.
	bool drifted;
};

//! The band a reading may wander in at rest without starting a move.
static inline float
rift_ipd_filter_band_mm(const struct rift_ipd_filter *f)
{
	return fmaxf(RIFT_IPD_START_MM, RIFT_IPD_BAND_FACTOR * f->noise_mm);
}

static inline void
rift_ipd_filter_rest_window(struct rift_ipd_filter *f, int64_t now_ns)
{
	f->win_sum = 0.0;
	f->win_count = 0;
	f->win_moved = false;
	f->win_ns = now_ns;
}

/*!
 * One reading of the slider, @p slider_mm at @p now_ns (monotonic). Returns the distance in use (0 until the first
 * RIFT_IPD_FIRST readings are in); @p out_moving tells whether the slider is being moved (may be NULL).
 */
static inline float
rift_ipd_filter_update(struct rift_ipd_filter *f, float slider_mm, int64_t now_ns, bool *out_moving)
{
	if (out_moving != NULL) {
		*out_moving = false;
	}
	if (!f->started) {
		// The first distance: the median of the first readings, so one bad reading is not taken.
		f->first_mm[f->first_count++] = slider_mm;
		if (f->first_count < RIFT_IPD_FIRST) {
			return 0.0f;
		}
		for (int i = 1; i < RIFT_IPD_FIRST; i++) {
			const float v = f->first_mm[i];
			int j = i - 1;
			while (j >= 0 && f->first_mm[j] > v) {
				f->first_mm[j + 1] = f->first_mm[j];
				j--;
			}
			f->first_mm[j + 1] = v;
		}
		f->started = true;
		f->mm = 0.5f * (f->first_mm[RIFT_IPD_FIRST / 2 - 1] + f->first_mm[RIFT_IPD_FIRST / 2]);
		f->still_min = f->still_max = slider_mm;
		f->still_ns = now_ns;
		f->last_mm = slider_mm;
		f->smooth_mm = f->mm;
		f->last_ns = now_ns;
		f->noise_decay_ns = now_ns;
		rift_ipd_filter_rest_window(f, now_ns);
		return f->mm;
	}

	// The smoothed reading.
	{
		const float dt = (float)(now_ns - f->last_ns) * 1e-9f;
		const float a = dt > 0.0f ? 1.0f - expf(-dt / RIFT_IPD_SMOOTH_S) : 0.0f;
		f->smooth_mm += a * (slider_mm - f->smooth_mm);
		f->last_ns = now_ns;
	}

	// Where the reading holds still: a range no wider than the jitter (at least 0.05 mm) restarts when left.
	const float still_band = fmaxf(0.05f, f->noise_mm);
	const float lo = fminf(f->still_min, slider_mm);
	const float hi = fmaxf(f->still_max, slider_mm);
	if (hi - lo > still_band) {
		f->still_min = f->still_max = slider_mm;
		f->still_ns = now_ns;
	} else {
		f->still_min = lo;
		f->still_max = hi;
	}

	// The jitter at rest: the mean step from one reading to the next (uniform jitter: a third of its peak to peak).
	f->win_sum += fminf(fabsf(slider_mm - f->last_mm), RIFT_IPD_NOISE_CLIP_MM);
	f->win_count++;
	f->last_mm = slider_mm;
	if (now_ns - f->win_ns >= RIFT_IPD_NOISE_WINDOW_NS) {
		if (!f->win_moved && !f->moving && f->win_count > 0) {
			f->noise_mm = fmaxf(f->noise_mm, 3.0f * (float)(f->win_sum / f->win_count));
		}
		rift_ipd_filter_rest_window(f, now_ns);
	}
	if (now_ns - f->noise_decay_ns >= RIFT_IPD_NOISE_HALF_NS) {
		f->noise_mm *= 0.5f;
		f->noise_decay_ns = now_ns;
	}

	if (f->moving) {
		if (fabsf(f->smooth_mm - f->mm) >= RIFT_IPD_STEP_MM) {
			f->mm = f->smooth_mm;
		}
		if (now_ns - f->still_ns >= RIFT_IPD_SETTLE_NS) {
			f->mm = 0.5f * (f->still_min + f->still_max);
			f->moving = false;
			f->ring_count = 0;
			rift_ipd_filter_rest_window(f, now_ns);
		}
		if (out_moving != NULL) {
			*out_moving = f->moving;
		}
		return f->mm;
	}

	// The reading about RIFT_IPD_FAST_NS ago, to tell a hand's move from a drift.
	if (f->ring_count == 0 || now_ns - f->ring_ns >= RIFT_IPD_FAST_NS / RIFT_IPD_RING) {
		f->ring_mm[f->ring_next] = f->smooth_mm;
		f->ring_next = (f->ring_next + 1) % RIFT_IPD_RING;
		f->ring_count = f->ring_count < RIFT_IPD_RING ? f->ring_count + 1 : RIFT_IPD_RING;
		f->ring_ns = now_ns;
	}
	const float earlier = f->ring_mm[f->ring_count < RIFT_IPD_RING ? 0 : f->ring_next];
	const float fast = fmaxf(RIFT_IPD_FAST_MM, RIFT_IPD_FAST_FACTOR * f->noise_mm);

	const float band = rift_ipd_filter_band_mm(f);
	const float off = f->smooth_mm - f->mm;
	const int side = off > 0.0f ? 1 : -1;
	if (fabsf(off) > band && fabsf(f->smooth_mm - earlier) > fast) {
		if (f->out_since_ns == 0 || f->out_side != side) {
			f->out_since_ns = now_ns;
			f->out_side = side;
		} else if (now_ns - f->out_since_ns >= RIFT_IPD_HOLD_NS) {
			f->moving = true;
			f->win_moved = true;
			f->out_since_ns = 0;
			f->drift_since_ns = 0;
			f->mm = f->smooth_mm;
		}
	} else {
		f->out_since_ns = 0;
	}
	if (!f->moving && fabsf(off) > band) {
		if (f->drift_since_ns == 0) {
			f->drift_since_ns = now_ns;
		} else if (now_ns - f->drift_since_ns >= RIFT_IPD_DRIFT_NS) {
			f->mm = f->smooth_mm;
			f->drift_since_ns = 0;
			f->drifted = true;
		}
	} else if (!f->moving) {
		f->drift_since_ns = 0;
	}

	if (out_moving != NULL) {
		*out_moving = f->moving;
	}
	return f->mm;
}

#ifdef __cplusplus
}
#endif
