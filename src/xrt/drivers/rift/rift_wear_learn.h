// Copyright 2026, Aditya Mehra
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Each CV1's own wear sensor levels, taught by its motion: a headset whose sensor reads low on a face (a
 *         thick face pad, glasses, a dirty sensor window) is worn by the sensor alone once learned.
 * @ingroup drv_rift
 *
 * The default limits (worn above 30, not worn below 15, unchanged in between) fit a sensor that reads 80-110 on a face
 * and 2-6 lying. Some read 15-30 on a face: they never became worn by the sensor, and only moving as a head does for a
 * while lit the display (and a head held fairly still never got there). Here the reading is collected while the
 * headset moves as on a head (upright: worn) and while it lies still; once there is enough of both, apart enough, its
 * own limits are set between them. The driver saves them per headset, so from the next start the sensor alone is
 * right at once. Taking up or putting down the headset is decided as before; only where the limits sit changes.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

//! One reading kept every this often (the sensor reports far more often than it changes).
#define RIFT_WEAR_LEARN_EVERY_NS (100LL * 1000000LL)
//! Readings needed: 30 s worn, 10 s lying still.
#define RIFT_WEAR_LEARN_WORN_N 300
#define RIFT_WEAR_LEARN_REST_N 100
//! The worn and lying medians must be at least this far apart to learn anything.
#define RIFT_WEAR_LEARN_MIN_GAP 6
//! Without lying readings, lying is taken to read this (2-6 measured).
#define RIFT_WEAR_LEARN_REST_GUESS 6
//! Readings above this go in the last bin.
#define RIFT_WEAR_LEARN_BINS 128

struct rift_wear_learn
{
	//! Limits learned (or loaded): worn above, not worn below.
	bool have;
	int worn_above;
	int unworn_below;
	int rest_level;
	int worn_level;
	//! Set once when limits were learned in this run (the driver saves and logs them), cleared by it.
	bool learned_now;

	int64_t last_ns;
	uint32_t worn_n, rest_n;
	uint32_t worn_hist[RIFT_WEAR_LEARN_BINS];
	uint32_t rest_hist[RIFT_WEAR_LEARN_BINS];
};

static inline int
rift_wear_learn_median(const uint32_t *hist, uint32_t n)
{
	uint32_t seen = 0;
	for (int i = 0; i < RIFT_WEAR_LEARN_BINS; i++) {
		seen += hist[i];
		if (seen * 2 >= n) {
			return i;
		}
	}
	return RIFT_WEAR_LEARN_BINS - 1;
}

/*!
 * One report: the wear sensor's @p reading at @p now_ns; @p worn_by_motion (moving as on a head, upright) or
 * @p lying_still (no head-like movement for a while). @p default_worn_above: the limit in use without learning; a
 * sensor whose worn reading is above it needs nothing learned.
 */
static inline void
rift_wear_learn_feed(struct rift_wear_learn *l, int reading, bool worn_by_motion, bool lying_still, int64_t now_ns,
                     int default_worn_above)
{
	if (l->have || now_ns - l->last_ns < RIFT_WEAR_LEARN_EVERY_NS) {
		return;
	}
	l->last_ns = now_ns;
	const int bin = reading < 0 ? 0 : reading >= RIFT_WEAR_LEARN_BINS ? RIFT_WEAR_LEARN_BINS - 1 : reading;
	if (worn_by_motion) {
		l->worn_hist[bin]++;
		l->worn_n++;
	} else if (lying_still) {
		l->rest_hist[bin]++;
		l->rest_n++;
	}
	if (l->worn_n < RIFT_WEAR_LEARN_WORN_N) {
		return;
	}
	const int worn = rift_wear_learn_median(l->worn_hist, l->worn_n);
	const int rest = l->rest_n >= RIFT_WEAR_LEARN_REST_N ? rift_wear_learn_median(l->rest_hist, l->rest_n)
	                                                     : RIFT_WEAR_LEARN_REST_GUESS;
	if (worn > default_worn_above) {
		// The default limits already fit this sensor: nothing to learn, stop collecting.
		l->worn_n = 0;
		l->rest_n = 0;
		for (int i = 0; i < RIFT_WEAR_LEARN_BINS; i++) {
			l->worn_hist[i] = 0;
			l->rest_hist[i] = 0;
		}
		l->last_ns = now_ns + 3600LL * 1000000000LL;
		return;
	}
	if (worn - rest < RIFT_WEAR_LEARN_MIN_GAP) {
		return; // Not apart enough (yet): the sensor barely sees this face; movement keeps deciding.
	}
	l->have = true;
	l->learned_now = true;
	l->rest_level = rest;
	l->worn_level = worn;
	l->worn_above = rest + (6 * (worn - rest)) / 10;
	l->unworn_below = rest + (35 * (worn - rest)) / 100;
	if (l->unworn_below <= rest) {
		l->unworn_below = rest + 1;
	}
	if (l->worn_above <= l->unworn_below) {
		l->worn_above = l->unworn_below + 1;
	}
}

#ifdef __cplusplus
}
#endif
