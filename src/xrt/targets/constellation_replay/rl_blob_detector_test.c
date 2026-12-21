// SPDX-FileCopyrightText: 2026 Aditya Mehra <aix.m@outlook.com>
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Unit and adversarial tests for the v2 constellation blob detector.
 */

#include "constellation/rl_blob_detector.h"
#include "os/os_threading.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(cond)                                                                                                    \
	do {                                                                                                           \
		if (!(cond)) {                                                                                         \
			fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                                \
			exit(1);                                                                                       \
		}                                                                                                      \
	} while (0)

struct test_sink
{
	struct t_blob_sink base;
	struct t_blob blobs[XRT_CONSTELLATION_MAX_BLOBS_PER_FRAME];
	uint32_t num_blobs;
	uint32_t calls;
	uint64_t last_seq;
};

static void
test_sink_push(struct t_blob_sink *tbs, struct t_blob_observation *tbo)
{
	struct test_sink *s = container_of(tbs, struct test_sink, base);
	s->calls++;
	s->last_seq = tbo->sequence_id;
	s->num_blobs = tbo->num_blobs <= XRT_CONSTELLATION_MAX_BLOBS_PER_FRAME ? tbo->num_blobs
	                                                                       : XRT_CONSTELLATION_MAX_BLOBS_PER_FRAME;
	if (s->num_blobs > 0 && tbo->blobs != NULL) {
		memcpy(s->blobs, tbo->blobs, s->num_blobs * sizeof(struct t_blob));
	}
}

static void
test_sink_destroy(struct t_blob_sink *tbs)
{
	(void)tbs;
}

static struct t_rift_blobwatch_params
default_params(void)
{
	struct t_rift_blobwatch_params p;
	memset(&p, 0, sizeof(p));
	p.pixel_threshold = RIFT_BLOBWATCH_PIXEL_THRESHOLD_CV1;
	p.blob_required_threshold = RIFT_BLOBWATCH_BLOB_REQUIRED_THRESHOLD_CV1;
	p.max_match_dist = RIFT_BLOBWATCH_DEFAULT_MAX_MATCH_DIST;
	p.max_blob_width = RIFT_BLOBWATCH_DEFAULT_MAX_BLOB_WIDTH;
	p.camera_calibration.image_size_pixels.w = 1280;
	p.camera_calibration.image_size_pixels.h = 960;
	p.camera_calibration.intrinsics[0][0] = 716.0;
	p.camera_calibration.intrinsics[1][1] = 716.0;
	p.camera_calibration.intrinsics[0][2] = 640.0;
	p.camera_calibration.intrinsics[1][2] = 480.0;
	p.camera_calibration.intrinsics[2][2] = 1.0;
	p.camera_calibration.distortion_model = T_DISTORTION_OPENCV_RADTAN_8;
	return p;
}

static void
push_buf(struct xrt_frame_sink *sink,
         uint8_t *buf,
         uint32_t w,
         uint32_t h,
         size_t stride,
         int64_t ts_ns,
         uint64_t seq)
{
	struct xrt_frame f;
	memset(&f, 0, sizeof(f));
	f.width = w;
	f.height = h;
	f.stride = stride;
	f.size = stride * h;
	f.format = XRT_FORMAT_L8;
	f.data = buf;
	f.timestamp = ts_ns;
	f.source_timestamp = ts_ns;
	f.source_sequence = seq;
	xrt_sink_push_frame(sink, &f);
}

static void
draw_spot(uint8_t *img, uint32_t w, uint32_t h, float cx, float cy, float amp, float sigma)
{
	const int r = (int)ceilf(sigma * 4.0f) + 2;
	const int x0 = (int)floorf(cx) - r;
	const int y0 = (int)floorf(cy) - r;
	const int x1 = (int)ceilf(cx) + r;
	const int y1 = (int)ceilf(cy) + r;
	const float inv2s2 = 1.0f / (2.0f * sigma * sigma);
	for (int y = y0; y <= y1; y++) {
		if (y < 0 || y >= (int)h) {
			continue;
		}
		for (int x = x0; x <= x1; x++) {
			if (x < 0 || x >= (int)w) {
				continue;
			}
			const float dx = (float)x - cx;
			const float dy = (float)y - cy;
			const float val = amp * expf(-(dx * dx + dy * dy) * inv2s2);
			int sum = (int)img[y * w + x] + (int)lroundf(val);
			if (sum > 255) {
				sum = 255;
			}
			img[y * w + x] = (uint8_t)sum;
		}
	}
}

static void
test_null_and_degenerate_inputs(void)
{
	struct t_rift_blobwatch_params p = default_params();
	struct test_sink ts;
	memset(&ts, 0, sizeof(ts));
	ts.base.push_blobs = test_sink_push;
	ts.base.destroy = test_sink_destroy;

	struct xrt_frame_sink *fs = NULL;
	struct t_blobwatch *bw = NULL;

	CHECK(rl_blob_detector_create(NULL, NULL, &ts.base, &fs, &bw) != 0);
	CHECK(rl_blob_detector_create(&p, NULL, NULL, &fs, &bw) != 0);
	CHECK(rl_blob_detector_create(&p, NULL, &ts.base, NULL, &bw) != 0);
	CHECK(rl_blob_detector_create(&p, NULL, &ts.base, &fs, NULL) != 0);

	CHECK(rl_blob_detector_create(&p, NULL, &ts.base, &fs, &bw) == 0);

	/* NULL frame and invalid fields must not crash or emit. */
	xrt_sink_push_frame(fs, NULL);
	CHECK(ts.calls == 0);

	struct xrt_frame bad;
	memset(&bad, 0, sizeof(bad));
	bad.format = XRT_FORMAT_L8;
	bad.width = 64;
	bad.height = 64;
	bad.stride = 64;
	bad.data = NULL;
	xrt_sink_push_frame(fs, &bad);
	CHECK(ts.calls == 0);

	uint8_t tiny[64];
	memset(tiny, 0, sizeof(tiny));
	bad.data = tiny;
	bad.format = XRT_FORMAT_R8G8B8;
	xrt_sink_push_frame(fs, &bad);
	CHECK(ts.calls == 0);

	bad.format = XRT_FORMAT_L8;
	bad.width = 0;
	xrt_sink_push_frame(fs, &bad);
	CHECK(ts.calls == 0);

	bad.width = 64;
	bad.height = 0;
	xrt_sink_push_frame(fs, &bad);
	CHECK(ts.calls == 0);

	bad.height = 64;
	bad.stride = 32; /* stride < width */
	xrt_sink_push_frame(fs, &bad);
	CHECK(ts.calls == 0);

	bad.width = 70000;
	bad.stride = 70000;
	xrt_sink_push_frame(fs, &bad);
	CHECK(ts.calls == 0);

	/* Tiny valid frames smaller than 16x16 tile size. */
	push_buf(fs, tiny, 1, 1, 1, 1000000LL, 1);
	CHECK(ts.calls == 1 && ts.num_blobs == 0);
	push_buf(fs, tiny, 5, 7, 8, 2000000LL, 2); /* stride > width */
	CHECK(ts.calls == 2 && ts.num_blobs == 0);

	t_blobwatch_destroy(&bw);
	printf("PASS test_null_and_degenerate_inputs\n");
}

static void
test_field_contracts_and_4conn(void)
{
	struct t_rift_blobwatch_params p = default_params();
	struct test_sink ts;
	memset(&ts, 0, sizeof(ts));
	ts.base.push_blobs = test_sink_push;
	ts.base.destroy = test_sink_destroy;

	struct xrt_frame_sink *fs = NULL;
	struct t_blobwatch *bw = NULL;
	CHECK(rl_blob_detector_create(&p, NULL, &ts.base, &fs, &bw) == 0);

	uint8_t *img = (uint8_t *)calloc(128 * 128, 1);
	CHECK(img != NULL);

	/* 3x3 uniform block of 100 at (50, 40): box 50,40 3x4, brightness (100-36)/219 = 0.292237. */
	for (int y = 40; y < 43; y++) {
		for (int x = 50; x < 53; x++) {
			img[y * 128 + x] = 100;
		}
	}
	push_buf(fs, img, 128, 128, 128, 10000000LL, 1);
	CHECK(ts.num_blobs == 1);
	CHECK(ts.blobs[0].bounding_box.offset.w == 50);
	CHECK(ts.blobs[0].bounding_box.offset.h == 40);
	CHECK(ts.blobs[0].bounding_box.extent.w == 3);
	CHECK(ts.blobs[0].bounding_box.extent.h == 4);
	CHECK(fabsf(ts.blobs[0].size.x - 3.0f) < 1e-4f);
	CHECK(fabsf(ts.blobs[0].size.y - 4.0f) < 1e-4f);
	CHECK(fabsf(ts.blobs[0].center_distorted.x - 51.0f) < 1e-4f);
	CHECK(fabsf(ts.blobs[0].center_distorted.y - 41.0f) < 1e-4f);
	/* Verify undistorted pixel coordinates and homogenized ray coordinates (x/z, y/z, 1). */
	CHECK(fabsf(ts.blobs[0].center_undistorted.x - 51.0f) < 1e-2f);
	CHECK(fabsf(ts.blobs[0].center_undistorted.y - 41.0f) < 1e-2f);
	CHECK(fabsf(ts.blobs[0].center_homogenized.x - (51.0f - 640.0f) / 716.0f) < 1e-3f);
	CHECK(fabsf(ts.blobs[0].center_homogenized.y - (41.0f - 480.0f) / 716.0f) < 1e-3f);
	CHECK(fabsf(ts.blobs[0].center_homogenized.z - 1.0f) < 1e-5f);
	CHECK(fabsf(ts.blobs[0].brightness - (64.0f / 219.0f)) < 1e-3f);

	/* 4-connectivity: two diagonal 2x1 runs touching only at a corner must stay 2 separate blobs. */
	memset(img, 0, 128 * 128);
	img[60 * 128 + 60] = 120;
	img[60 * 128 + 61] = 120;
	img[61 * 128 + 62] = 120;
	img[61 * 128 + 63] = 120;
	push_buf(fs, img, 128, 128, 128, 30000000LL, 2);
	CHECK(ts.num_blobs == 2);

	free(img);
	t_blobwatch_destroy(&bw);
	printf("PASS test_field_contracts_and_4conn\n");
}

static void
test_edge_background_and_attached_led(void)
{
	struct t_rift_blobwatch_params p = default_params();
	struct test_sink ts;
	memset(&ts, 0, sizeof(ts));
	ts.base.push_blobs = test_sink_push;
	ts.base.destroy = test_sink_destroy;

	struct xrt_frame_sink *fs = NULL;
	struct t_blobwatch *bw = NULL;
	CHECK(rl_blob_detector_create(&p, NULL, &ts.base, &fs, &bw) == 0);

	const uint32_t w = 256, h = 128;
	uint8_t *img = (uint8_t *)calloc(w * h, 1);
	CHECK(img != NULL);

	/* Bright left band x in [0, 16) = 120, dark right x >= 16 = 0; LED right next to edge at x=20.3. */
	for (uint32_t y = 0; y < h; y++) {
		for (uint32_t x = 0; x < 16; x++) {
			img[y * w + x] = 120;
		}
	}
	draw_spot(img, w, h, 20.3f, 64.4f, 160.0f, 1.0f);
	/* Second LED sitting ON TOP of a narrow 10-px bright glare strip x in [100, 110) = 90. */
	for (uint32_t y = 0; y < h; y++) {
		for (uint32_t x = 100; x < 110; x++) {
			img[y * w + x] = 90;
		}
	}
	draw_spot(img, w, h, 105.2f, 60.7f, 150.0f, 1.0f);

	push_buf(fs, img, w, h, w, 10000000LL, 1);

	bool found_edge = false, found_attached = false;
	for (uint32_t i = 0; i < ts.num_blobs; i++) {
		if (hypotf(ts.blobs[i].center_distorted.x - 20.3f, ts.blobs[i].center_distorted.y - 64.4f) < 0.2f) {
			found_edge = true;
		}
		if (hypotf(ts.blobs[i].center_distorted.x - 105.2f, ts.blobs[i].center_distorted.y - 60.7f) < 0.25f) {
			found_attached = true;
		}
	}
	CHECK(found_edge);
	CHECK(found_attached);

	free(img);
	t_blobwatch_destroy(&bw);
	printf("PASS test_edge_background_and_attached_led\n");
}

static void
test_watershed_saturated_pair(void)
{
	struct t_rift_blobwatch_params p = default_params();
	struct test_sink ts;
	memset(&ts, 0, sizeof(ts));
	ts.base.push_blobs = test_sink_push;
	ts.base.destroy = test_sink_destroy;

	struct xrt_frame_sink *fs = NULL;
	struct t_blobwatch *bw = NULL;
	CHECK(rl_blob_detector_create(&p, NULL, &ts.base, &fs, &bw) == 0);

	const uint32_t w = 128, h = 128;
	uint8_t *img = (uint8_t *)calloc(w * h, 1);
	CHECK(img != NULL);

	/* Two saturated LEDs 4.0 px apart whose halos bridge above 36. */
	draw_spot(img, w, h, 60.0f, 64.0f, 400.0f, 1.0f);
	draw_spot(img, w, h, 64.0f, 64.0f, 400.0f, 1.0f);
	push_buf(fs, img, w, h, w, 10000000LL, 1);
	CHECK(ts.num_blobs == 2);

	float e0 = hypotf(ts.blobs[0].center_distorted.x - 60.0f, ts.blobs[0].center_distorted.y - 64.0f);
	float e1 = hypotf(ts.blobs[1].center_distorted.x - 64.0f, ts.blobs[1].center_distorted.y - 64.0f);
	CHECK(e0 < 0.25f && e1 < 0.25f);

	free(img);
	t_blobwatch_destroy(&bw);
	printf("PASS test_watershed_saturated_pair (errs %.3f, %.3f px)\n", e0, e1);
}

static void
test_adversarial_flood_and_checkerboard(void)
{
	struct t_rift_blobwatch_params p = default_params();
	struct test_sink ts;
	memset(&ts, 0, sizeof(ts));
	ts.base.push_blobs = test_sink_push;
	ts.base.destroy = test_sink_destroy;

	struct xrt_frame_sink *fs = NULL;
	struct t_blobwatch *bw = NULL;
	CHECK(rl_blob_detector_create(&p, NULL, &ts.base, &fs, &bw) == 0);

	const uint32_t w = 640, h = 480;
	uint8_t *img = (uint8_t *)calloc(w * h, 1);
	CHECK(img != NULL);

	/* Frame 1: one clean LED, mark it. */
	draw_spot(img, w, h, 300.0f, 200.0f, 200.0f, 1.0f);
	push_buf(fs, img, w, h, w, 10000000LL, 1);
	CHECK(ts.num_blobs == 1);
	uint32_t id1 = ts.blobs[0].blob_id;

	/* Frame 2: genuine >200,000 lit-pixel glare flood (alternating 0/255 stripes so tile p25 == 0,
	 * half the image = 153,600+ or 2/3 = 204,800 pixels lit) must emit 0 blobs and NOT wipe prev tracks. */
	for (uint32_t y = 0; y < h; y++) {
		for (uint32_t x = 0; x < w; x++) {
			/* Keep 5 of 16 tile samples at 0 so tile p25 == 0, rest at 255 (~211,200 lit pixels > 200,000). */
			img[y * w + x] = ((y & 3u) == 2u && (x & 3u) == 2u) ? 0 : 255;
		}
	}
	push_buf(fs, img, w, h, w, 30000000LL, 2);
	CHECK(ts.num_blobs == 0);

	/* Frame 3: clean LED returns -> keeps same ID because flood preserved prev tracks. */
	memset(img, 0, w * h);
	draw_spot(img, w, h, 301.0f, 200.0f, 200.0f, 1.0f);
	push_buf(fs, img, w, h, w, 50000000LL, 3);
	CHECK(ts.num_blobs == 1);
	CHECK(ts.blobs[0].blob_id == id1);

	/* Frame 4: uniform all-255 frame cleanly suppressed by tile background to 0 blobs. */
	memset(img, 255, w * h);
	push_buf(fs, img, w, h, w, 60000000LL, 4);
	CHECK(ts.num_blobs == 0);

	/* Frame 5: high-frequency checkerboard noise (runs cap) must complete cleanly without hang/crash. */
	for (uint32_t y = 0; y < h; y++) {
		for (uint32_t x = 0; x < w; x++) {
			img[y * w + x] = ((x + y) & 1u) ? 200 : 0;
		}
	}
	push_buf(fs, img, w, h, w, 70000000LL, 5);

	free(img);
	t_blobwatch_destroy(&bw);
	printf("PASS test_adversarial_flood_and_checkerboard\n");
}

static void
test_labels_delivery_order_and_unlimited_match(void)
{
	struct t_rift_blobwatch_params p = default_params();
	struct test_sink ts;
	memset(&ts, 0, sizeof(ts));
	ts.base.push_blobs = test_sink_push;
	ts.base.destroy = test_sink_destroy;

	struct xrt_frame_sink *fs = NULL;
	struct t_blobwatch *bw = NULL;
	CHECK(rl_blob_detector_create(&p, NULL, &ts.base, &fs, &bw) == 0);

	const uint32_t w = 256, h = 256;
	uint8_t *img = (uint8_t *)calloc(w * h, 1);
	CHECK(img != NULL);

	/* Mark once, keep still for 35 frames: label must persist indefinitely. */
	draw_spot(img, w, h, 100.0f, 100.0f, 200.0f, 1.0f);
	push_buf(fs, img, w, h, w, 10000000LL, 1);
	CHECK(ts.num_blobs == 1);
	uint32_t id0 = ts.blobs[0].blob_id;
	ts.blobs[0].matched_device_id = 0;
	ts.blobs[0].matched_device_led_id = 7;
	struct t_blob_observation obs = {.blobs = ts.blobs, .num_blobs = 1};
	t_blobwatch_mark_blob_device(bw, &obs, 0);

	for (int f = 2; f <= 35; f++) {
		push_buf(fs, img, w, h, w, (int64_t)f * 20000000LL, (uint64_t)f);
		CHECK(ts.num_blobs == 1);
		CHECK(ts.blobs[0].blob_id == id0);
		CHECK(ts.blobs[0].matched_device_id == 0);
		CHECK(ts.blobs[0].matched_device_led_id == 7);
	}

	/* Jump 45 px (< 50): keeps id & label. */
	memset(img, 0, w * h);
	draw_spot(img, w, h, 145.0f, 100.0f, 200.0f, 1.0f);
	push_buf(fs, img, w, h, w, 36LL * 20000000LL, 36);
	CHECK(ts.num_blobs == 1 && ts.blobs[0].blob_id == id0 && ts.blobs[0].matched_device_led_id == 7);

	/* Jump 60 px (> 50): new id, unlabelled. */
	memset(img, 0, w * h);
	draw_spot(img, w, h, 205.0f, 100.0f, 200.0f, 1.0f);
	push_buf(fs, img, w, h, w, 37LL * 20000000LL, 37);
	CHECK(ts.num_blobs == 1 && ts.blobs[0].blob_id != id0 &&
	       ts.blobs[0].matched_device_id == XRT_CONSTELLATION_INVALID_DEVICE_ID);

	/* Delivery order: verify 16 scattered spots strictly sorted by (by + bh, bx). */
	memset(img, 0, w * h);
	for (int k = 0; k < 16; k++) {
		float sx = 20.0f + (float)((k * 53) % 210);
		float sy = 20.0f + (float)((k * 37) % 210);
		draw_spot(img, w, h, sx, sy, 180.0f, 0.9f + 0.15f * (float)(k % 3));
	}
	push_buf(fs, img, w, h, w, 38LL * 20000000LL, 38);
	CHECK(ts.num_blobs >= 12);
	for (uint32_t i = 1; i < ts.num_blobs; i++) {
		int aend = ts.blobs[i - 1].bounding_box.offset.h + ts.blobs[i - 1].bounding_box.extent.h;
		int bend = ts.blobs[i].bounding_box.offset.h + ts.blobs[i].bounding_box.extent.h;
		CHECK(aend < bend ||
		       (aend == bend && ts.blobs[i - 1].bounding_box.offset.w <= ts.blobs[i].bounding_box.offset.w));
	}
	t_blobwatch_destroy(&bw);

	/* Negative max_match_dist => unlimited match (no sign-squaring bug). */
	p.max_match_dist = -1.0f;
	memset(&ts, 0, sizeof(ts));
	ts.base.push_blobs = test_sink_push;
	ts.base.destroy = test_sink_destroy;
	CHECK(rl_blob_detector_create(&p, NULL, &ts.base, &fs, &bw) == 0);
	memset(img, 0, w * h);
	draw_spot(img, w, h, 30.0f, 30.0f, 200.0f, 1.0f);
	push_buf(fs, img, w, h, w, 10000000LL, 1);
	uint32_t u0 = ts.blobs[0].blob_id;
	memset(img, 0, w * h);
	draw_spot(img, w, h, 220.0f, 220.0f, 200.0f, 1.0f);
	push_buf(fs, img, w, h, w, 30000000LL, 2);
	CHECK(ts.num_blobs == 1 && ts.blobs[0].blob_id == u0);

	free(img);
	t_blobwatch_destroy(&bw);
	printf("PASS test_labels_delivery_order_and_unlimited_match\n");
}

struct mark_thread_ctx
{
	struct t_blobwatch *bw;
	volatile bool stop;
};

static void *
mark_thread_fn(void *arg)
{
	struct mark_thread_ctx *ctx = (struct mark_thread_ctx *)arg;
	struct t_blob b;
	memset(&b, 0, sizeof(b));
	b.blob_id = 1;
	b.matched_device_id = 0;
	b.matched_device_led_id = 3;
	struct t_blob_observation obs = {.blobs = &b, .num_blobs = 1};
	while (!ctx->stop) {
		t_blobwatch_mark_blob_device(ctx->bw, &obs, 0);
	}
	return NULL;
}

static void
test_concurrent_mark_safety(void)
{
	struct t_rift_blobwatch_params p = default_params();
	struct test_sink ts;
	memset(&ts, 0, sizeof(ts));
	ts.base.push_blobs = test_sink_push;
	ts.base.destroy = test_sink_destroy;

	struct xrt_frame_sink *fs = NULL;
	struct t_blobwatch *bw = NULL;
	CHECK(rl_blob_detector_create(&p, NULL, &ts.base, &fs, &bw) == 0);

	uint8_t *img = (uint8_t *)calloc(128 * 128, 1);
	draw_spot(img, 128, 128, 64.0f, 64.0f, 200.0f, 1.0f);

	struct mark_thread_ctx ctx = {.bw = bw, .stop = false};
	struct os_thread thr;
	CHECK(os_thread_init(&thr) == 0);
	CHECK(os_thread_start(&thr, mark_thread_fn, &ctx) == 0);

	for (int f = 1; f <= 200; f++) {
		push_buf(fs, img, 128, 128, 128, (int64_t)f * 20000000LL, (uint64_t)f);
	}
	ctx.stop = true;
	os_thread_join(&thr);
	os_thread_destroy(&thr);

	free(img);
	t_blobwatch_destroy(&bw);
	printf("PASS test_concurrent_mark_safety\n");
}

int
main(void)
{
	test_null_and_degenerate_inputs();
	test_field_contracts_and_4conn();
	test_edge_background_and_attached_led();
	test_watershed_saturated_pair();
	test_adversarial_flood_and_checkerboard();
	test_labels_delivery_order_and_unlimited_match();
	test_concurrent_mark_safety();
	printf("ALL UNIT & ADVERSARIAL TESTS PASSED\n");
	return 0;
}
