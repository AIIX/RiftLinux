// SPDX-FileCopyrightText: 2026 Aditya Mehra <aix.m@outlook.com>
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Head-to-head synthetic optical benchmark comparing the original
 *         and v2 constellation blob detectors through the public API.
 */

#include "constellation/rl_blob_detector.h"
#include "constellation/t_rift_blobwatch.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <vector>

static constexpr uint32_t kW = 1280;
static constexpr uint32_t kH = 960;

struct CaptureSink
{
	t_blob_sink base{};
	std::vector<t_blob> blobs;
};

extern "C" void
cap_push(t_blob_sink *tbs, t_blob_observation *tbo)
{
	CaptureSink *s = container_of(tbs, CaptureSink, base);
	s->blobs.assign(tbo->blobs, tbo->blobs + tbo->num_blobs);
}

extern "C" void
cap_destroy(t_blob_sink *tbs)
{
	(void)tbs;
}

struct TruthSpot
{
	float x, y;
	int id;
};

struct DetectorHandle
{
	xrt_frame_context xfctx{};
	CaptureSink sink{};
	xrt_frame_sink *fs{nullptr};
	t_blobwatch *bw{nullptr};

	void
	init(bool use_rl)
	{
		sink.base.push_blobs = cap_push;
		sink.base.destroy = cap_destroy;
		t_rift_blobwatch_params p{};
		p.pixel_threshold = RIFT_BLOBWATCH_PIXEL_THRESHOLD_CV1;
		p.blob_required_threshold = RIFT_BLOBWATCH_BLOB_REQUIRED_THRESHOLD_CV1;
		p.max_match_dist = RIFT_BLOBWATCH_DEFAULT_MAX_MATCH_DIST;
		p.max_blob_width = RIFT_BLOBWATCH_DEFAULT_MAX_BLOB_WIDTH;
		p.camera_calibration.image_size_pixels.w = kW;
		p.camera_calibration.image_size_pixels.h = kH;
		p.camera_calibration.intrinsics[0][0] = 716.0;
		p.camera_calibration.intrinsics[1][1] = 716.0;
		p.camera_calibration.intrinsics[0][2] = 640.0;
		p.camera_calibration.intrinsics[1][2] = 480.0;
		p.camera_calibration.intrinsics[2][2] = 1.0;
		p.camera_calibration.distortion_model = T_DISTORTION_OPENCV_RADTAN_8;

		int rc = use_rl ? rl_blob_detector_create(&p, &xfctx, &sink.base, &fs, &bw)
		                : t_rift_blobwatch_create(&p, &xfctx, &sink.base, &fs, &bw);
		if (rc != 0) {
			fprintf(stderr, "Failed to create detector (use_rl=%d)\n", use_rl ? 1 : 0);
			exit(1);
		}
	}

	double
	push(uint8_t *img, int64_t ts_ns, uint64_t seq)
	{
		xrt_frame f{};
		f.width = kW;
		f.height = kH;
		f.stride = kW;
		f.size = (size_t)kW * kH;
		f.format = XRT_FORMAT_L8;
		f.data = img;
		f.timestamp = ts_ns;
		f.source_timestamp = ts_ns;
		f.source_sequence = seq;
		sink.blobs.clear();
		auto t0 = std::chrono::steady_clock::now();
		xrt_sink_push_frame(fs, &f);
		auto t1 = std::chrono::steady_clock::now();
		return std::chrono::duration<double, std::milli>(t1 - t0).count();
	}

	~DetectorHandle()
	{
		xrt_frame_context_destroy_nodes(&xfctx);
	}
};

static void
add_gaussian(std::vector<uint8_t> &img, float cx, float cy, float amp, float sx, float sy, float theta = 0.0f)
{
	const float ct = std::cos(theta);
	const float st = std::sin(theta);
	const int r = (int)std::ceil(std::max(sx, sy) * 4.5f) + 2;
	const int x0 = std::max(0, (int)std::floor(cx) - r);
	const int y0 = std::max(0, (int)std::floor(cy) - r);
	const int x1 = std::min((int)kW - 1, (int)std::ceil(cx) + r);
	const int y1 = std::min((int)kH - 1, (int)std::ceil(cy) + r);
	const float ix = 0.5f / (sx * sx);
	const float iy = 0.5f / (sy * sy);

	for (int y = y0; y <= y1; y++) {
		for (int x = x0; x <= x1; x++) {
			const float dx = (float)x - cx;
			const float dy = (float)y - cy;
			const float u = dx * ct + dy * st;
			const float v = -dx * st + dy * ct;
			const float g = amp * std::exp(-(u * u * ix + v * v * iy));
			int sum = (int)img[(size_t)y * kW + (size_t)x] + (int)std::lround(g);
			if (sum > 255) {
				sum = 255;
			}
			img[(size_t)y * kW + (size_t)x] = (uint8_t)sum;
		}
	}
}

static void
add_grazing(std::vector<uint8_t> &img, float cx, float cy, float amp, float s_steep, float s_tail, float sy, float theta)
{
	/* Asymmetric diffuser-shifted grazing PSF: steep cutoff on u < 0, extended tail on u >= 0. */
	const float ct = std::cos(theta);
	const float st = std::sin(theta);
	const int r = (int)std::ceil(std::max(s_tail, sy) * 4.5f) + 2;
	const int x0 = std::max(0, (int)std::floor(cx) - r);
	const int y0 = std::max(0, (int)std::floor(cy) - r);
	const int x1 = std::min((int)kW - 1, (int)std::ceil(cx) + r);
	const int y1 = std::min((int)kH - 1, (int)std::ceil(cy) + r);
	const float is_neg = 0.5f / (s_steep * s_steep);
	const float is_pos = 0.5f / (s_tail * s_tail);
	const float iy = 0.5f / (sy * sy);

	for (int y = y0; y <= y1; y++) {
		for (int x = x0; x <= x1; x++) {
			const float dx = (float)x - cx;
			const float dy = (float)y - cy;
			const float u = dx * ct + dy * st;
			const float v = -dx * st + dy * ct;
			const float ix = (u < 0.0f) ? is_neg : is_pos;
			const float g = amp * std::exp(-(u * u * ix + v * v * iy));
			int sum = (int)img[(size_t)y * kW + (size_t)x] + (int)std::lround(g);
			if (sum > 255) {
				sum = 255;
			}
			img[(size_t)y * kW + (size_t)x] = (uint8_t)sum;
		}
	}
}

static void
add_smear(std::vector<uint8_t> &img, float cx, float cy, float len, float angle, float amp, float sigma)
{
	const int steps = 11;
	const float dx = std::cos(angle) * len;
	const float dy = std::sin(angle) * len;
	for (int s = 0; s < steps; s++) {
		const float t = ((float)s / (float)(steps - 1)) - 0.5f;
		add_gaussian(img, cx + t * dx, cy + t * dy, amp / (float)steps * 2.2f, sigma, sigma);
	}
}

static void
add_noise(std::vector<uint8_t> &img, std::mt19937 &rng, float std_dev)
{
	if (std_dev <= 0.0f) {
		return;
	}
	static std::vector<int8_t> table;
	static float table_sd = -1.0f;
	if (table.empty() || std::fabs(table_sd - std_dev) > 1e-4f) {
		table.resize(65536);
		std::mt19937 trng(424242);
		std::normal_distribution<float> nd(0.0f, std_dev);
		for (size_t i = 0; i < table.size(); i++) {
			table[i] = (int8_t)std::clamp((int)std::lround(nd(trng)), -40, 40);
		}
		table_sd = std_dev;
	}
	const size_t mask = table.size() - 1;
	size_t off = (size_t)(rng() & mask);
	for (size_t i = 0; i < img.size(); i++) {
		int v = (int)img[i] + (int)table[(i + off) & mask];
		img[i] = (uint8_t)std::clamp(v, 0, 255);
	}
}

static double
pct(std::vector<double> v, double p)
{
	if (v.empty()) {
		return 0.0;
	}
	std::sort(v.begin(), v.end());
	size_t idx = std::min(v.size() - 1, (size_t)(p * (double)v.size()));
	return v[idx];
}

struct SceneStats
{
	int total_truth{0};
	int matched{0};
	int false_pos{0};
	std::vector<double> errs;
	double sum_bx{0.0}, sum_by{0.0};
	std::vector<double> ms;
	/* Pair-specific stats. */
	int pairs_total{0};
	int pairs_both_found{0};
	double sum_sep_err{0.0};
	int sep_n{0};
};

static void
match_truth(const std::vector<TruthSpot> &truth,
            const std::vector<t_blob> &blobs,
            SceneStats &st,
            float max_err = 1.5f,
            bool is_pairs = false)
{
	std::vector<int> t_to_b(truth.size(), -1);
	std::vector<bool> b_used(blobs.size(), false);

	struct Cand
	{
		float d;
		size_t ti, bi;
	};
	std::vector<Cand> cands;
	for (size_t ti = 0; ti < truth.size(); ti++) {
		for (size_t bi = 0; bi < blobs.size(); bi++) {
			float d = std::hypot(blobs[bi].center_distorted.x - truth[ti].x,
			                     blobs[bi].center_distorted.y - truth[ti].y);
			if (d <= max_err) {
				cands.push_back({d, ti, bi});
			}
		}
	}
	std::sort(cands.begin(), cands.end(), [](const Cand &a, const Cand &b) { return a.d < b.d; });

	for (const auto &c : cands) {
		if (t_to_b[c.ti] >= 0 || b_used[c.bi]) {
			continue;
		}
		t_to_b[c.ti] = (int)c.bi;
		b_used[c.bi] = true;
		st.matched++;
		st.errs.push_back(c.d);
		st.sum_bx += blobs[c.bi].center_distorted.x - truth[c.ti].x;
		st.sum_by += blobs[c.bi].center_distorted.y - truth[c.ti].y;
	}
	st.total_truth += (int)truth.size();
	for (size_t bi = 0; bi < blobs.size(); bi++) {
		if (!b_used[bi]) {
			st.false_pos++;
		}
	}

	if (is_pairs) {
		for (size_t ti = 0; ti + 1 < truth.size(); ti += 2) {
			st.pairs_total++;
			if (t_to_b[ti] >= 0 && t_to_b[ti + 1] >= 0) {
				st.pairs_both_found++;
				const auto &b0 = blobs[(size_t)t_to_b[ti]];
				const auto &b1 = blobs[(size_t)t_to_b[ti + 1]];
				double d_meas = std::hypot(b1.center_distorted.x - b0.center_distorted.x,
				                           b1.center_distorted.y - b0.center_distorted.y);
				double d_true = std::hypot(truth[ti + 1].x - truth[ti].x, truth[ti + 1].y - truth[ti].y);
				st.sum_sep_err += (d_meas - d_true);
				st.sep_n++;
			}
		}
	}
}

static void
print_stats(const char *name, const SceneStats &st, bool is_pairs = false)
{
	const double found = 100.0 * (double)st.matched / std::max(1, st.total_truth);
	const double bx = st.matched > 0 ? st.sum_bx / (double)st.matched : 0.0;
	const double by = st.matched > 0 ? st.sum_by / (double)st.matched : 0.0;
	printf("%-10s found %6.2f%%  fp %4d  err p50 %.4f p90 %.4f px  bias (%+.4f,%+.4f)  ms p50 %.3f p90 %.3f",
	       name, found, st.false_pos, pct(st.errs, 0.5), pct(st.errs, 0.9), bx, by, pct(st.ms, 0.5),
	       pct(st.ms, 0.9));
	if (is_pairs) {
		double sep_pct = 100.0 * (double)st.pairs_both_found / std::max(1, st.pairs_total);
		double sep_bias = st.sep_n > 0 ? st.sum_sep_err / (double)st.sep_n : 0.0;
		printf("  sep %5.1f%% sep_bias %+.4f px", sep_pct, sep_bias);
	}
	printf("\n");
	fflush(stdout);
}

static void
run_static_scene(const char *name, bool use_rl, int nframes, uint32_t seed)
{
	DetectorHandle det;
	det.init(use_rl);
	std::mt19937 rng(seed);
	std::vector<uint8_t> img((size_t)kW * kH);
	SceneStats st;

	std::uniform_real_distribution<float> ux(40.0f, (float)kW - 40.0f);
	std::uniform_real_distribution<float> uy(40.0f, (float)kH - 40.0f);
	std::uniform_real_distribution<float> u01(0.0f, 1.0f);

	const bool is_pairs = (strcmp(name, "pairs") == 0);

	for (int f = 0; f < nframes; f++) {
		std::fill(img.begin(), img.end(), 0);
		std::vector<TruthSpot> truth;

		if (strcmp(name, "isolated") == 0) {
			for (int k = 0; k < 20; k++) {
				float x = 60.0f + (float)(k % 5) * 240.0f + (u01(rng) - 0.5f) * 30.0f;
				float y = 80.0f + (float)(k / 5) * 220.0f + (u01(rng) - 0.5f) * 30.0f;
				float amp = 90.0f + u01(rng) * 150.0f;
				float sig = 0.70f + u01(rng) * 0.65f;
				add_gaussian(img, x, y, amp, sig, sig);
				truth.push_back({x, y, k});
			}
			add_noise(img, rng, 1.5f);
		} else if (strcmp(name, "faint") == 0) {
			for (int k = 0; k < 20; k++) {
				float x = 60.0f + (float)(k % 5) * 240.0f + (u01(rng) - 0.5f) * 30.0f;
				float y = 80.0f + (float)(k / 5) * 220.0f + (u01(rng) - 0.5f) * 30.0f;
				float amp = 74.0f + u01(rng) * 45.0f;
				float sig = 0.68f + u01(rng) * 0.28f;
				add_gaussian(img, x, y, amp, sig, sig);
				truth.push_back({x, y, k});
			}
			add_noise(img, rng, 1.2f);
		} else if (strcmp(name, "saturated") == 0) {
			for (int k = 0; k < 20; k++) {
				float x = 60.0f + (float)(k % 5) * 240.0f + (u01(rng) - 0.5f) * 30.0f;
				float y = 80.0f + (float)(k / 5) * 220.0f + (u01(rng) - 0.5f) * 30.0f;
				float amp = 320.0f + u01(rng) * 580.0f;
				float sig = 0.85f + u01(rng) * 0.45f;
				add_gaussian(img, x, y, amp, sig, sig);
				truth.push_back({x, y, k});
			}
			add_noise(img, rng, 1.5f);
		} else if (strcmp(name, "satsmear") == 0) {
			for (int k = 0; k < 16; k++) {
				float x = 80.0f + (float)(k % 4) * 280.0f + (u01(rng) - 0.5f) * 20.0f;
				float y = 100.0f + (float)(k / 4) * 220.0f + (u01(rng) - 0.5f) * 20.0f;
				float len = 2.5f + u01(rng) * 4.5f;
				float ang = u01(rng) * 3.1415926f;
				add_smear(img, x, y, len, ang, 380.0f + u01(rng) * 250.0f, 0.85f);
				truth.push_back({x, y, k});
			}
			add_noise(img, rng, 1.5f);
		} else if (strcmp(name, "edgeon") == 0) {
			/* Asymmetric daylight gradient: dark on left (bg=4), bright sunlit wall on right (bg=80). */
			for (uint32_t y = 0; y < kH; y++) {
				for (uint32_t x = 0; x < kW; x++) {
					int bg = (x > kW / 2) ? 75 : 4;
					if (x >= kW / 2 - 4 && x <= kW / 2 + 4) {
						bg = 4 + (int)((x - (kW / 2 - 4)) * 71 / 8);
					}
					img[(size_t)y * kW + x] = (uint8_t)bg;
				}
			}
			for (int k = 0; k < 16; k++) {
				/* Place elliptical LEDs right on the dark side of the bright wall and across gradients. */
				float x = (float)(kW / 2) - 5.0f - u01(rng) * 3.0f;
				if (k >= 8) {
					x = (float)(kW / 2) + 20.0f + (float)(k - 8) * 60.0f + u01(rng);
				}
				float y = 80.0f + (float)(k % 8) * 105.0f + u01(rng);
				add_gaussian(img, x, y, 160.0f + u01(rng) * 140.0f, 0.75f, 1.15f, 0.3f);
				truth.push_back({x, y, k});
			}
			add_noise(img, rng, 1.5f);
		} else if (strcmp(name, "pairs") == 0) {
			for (int k = 0; k < 12; k++) {
				float cx = 100.0f + (float)(k % 4) * 300.0f + (u01(rng) - 0.5f) * 20.0f;
				float cy = 140.0f + (float)(k / 4) * 300.0f + (u01(rng) - 0.5f) * 20.0f;
				float sep = 3.2f + u01(rng) * 2.2f;
				float ang = u01(rng) * 3.1415926f;
				float dx = 0.5f * sep * std::cos(ang);
				float dy = 0.5f * sep * std::sin(ang);
				float amp = 140.0f + u01(rng) * 160.0f;
				add_gaussian(img, cx - dx, cy - dy, amp, 0.85f, 0.85f);
				add_gaussian(img, cx + dx, cy + dy, amp, 0.85f, 0.85f);
				truth.push_back({cx - dx, cy - dy, k * 2});
				truth.push_back({cx + dx, cy + dy, k * 2 + 1});
			}
			add_noise(img, rng, 1.5f);
		} else if (strcmp(name, "leftedge") == 0) {
			/* Bright left edge x in [0, 20) = 110 AND narrow bright strip x in [300, 312) = 95. */
			for (uint32_t y = 0; y < kH; y++) {
				for (uint32_t x = 0; x < 20; x++) {
					img[(size_t)y * kW + x] = 110;
				}
				for (uint32_t x = 300; x < 312; x++) {
					img[(size_t)y * kW + x] = 95;
				}
			}
			for (int k = 0; k < 10; k++) {
				/* Dark side near left edge. */
				float x = 23.0f + u01(rng) * 10.0f;
				float y = 60.0f + (float)k * 85.0f + u01(rng);
				add_gaussian(img, x, y, 140.0f + u01(rng) * 100.0f, 0.9f, 0.9f);
				truth.push_back({x, y, k});
			}
			for (int k = 0; k < 6; k++) {
				/* Sitting directly ON TOP of narrow bright strip. */
				float x = 304.0f + u01(rng) * 4.0f;
				float y = 100.0f + (float)k * 140.0f + u01(rng);
				add_gaussian(img, x, y, 150.0f, 0.95f, 0.95f);
				truth.push_back({x, y, 10 + k});
			}
			add_noise(img, rng, 1.5f);
		} else if (strcmp(name, "grazing") == 0) {
			/* Grazing-angle asymmetric diffuser-shifted LEDs (steep aperture cutoff on one side, soft tail on other). */
			for (int k = 0; k < 20; k++) {
				float x = 60.0f + (float)(k % 5) * 240.0f + (u01(rng) - 0.5f) * 30.0f;
				float y = 80.0f + (float)(k / 5) * 220.0f + (u01(rng) - 0.5f) * 30.0f;
				float amp = 90.0f + u01(rng) * 110.0f;
				float ang = u01(rng) * 6.2831853f;
				add_grazing(img, x, y, amp, 0.52f, 1.15f, 0.85f, ang);
				truth.push_back({x, y, k});
			}
			add_noise(img, rng, 1.5f);
		} else if (strcmp(name, "day") == 0) {
			/* Realistic daylight: smooth ramp + bright window blocks + hollow frame outline + 20 LEDs. */
			for (uint32_t y = 0; y < kH; y++) {
				for (uint32_t x = 0; x < kW; x++) {
					int bg = (int)(x * 45u / kW + y * 25u / kH);
					img[(size_t)y * kW + x] = (uint8_t)bg;
				}
			}
			/* Bright 26x24 glare patch (<= 50 px wide, tests compactness glare rejection). */
			for (uint32_t y = 60; y < 84; y++) {
				for (uint32_t x = 100; x < 126; x++) {
					img[(size_t)y * kW + x] = 175;
				}
			}
			/* Hollow 18x18 window outline (1-px thick border). */
			for (uint32_t x = 220; x < 238; x++) {
				img[60 * kW + x] = 180;
				img[77 * kW + x] = 180;
			}
			for (uint32_t y = 60; y < 78; y++) {
				img[y * kW + 220] = 180;
				img[y * kW + 237] = 180;
			}
			for (int k = 0; k < 20; k++) {
				float x = 100.0f + (float)(k % 5) * 240.0f + (u01(rng) - 0.5f) * 30.0f;
				float y = 160.0f + (float)(k / 5) * 190.0f + (u01(rng) - 0.5f) * 30.0f;
				float amp = 140.0f + u01(rng) * 220.0f;
				add_gaussian(img, x, y, amp, 0.9f, 0.9f);
				truth.push_back({x, y, k});
			}
			add_noise(img, rng, 2.0f);
		}

		double dt_ms = det.push(img.data(), (int64_t)(f + 1) * 19230769LL, (uint64_t)(f + 1));
		st.ms.push_back(dt_ms);
		match_truth(truth, det.sink.blobs, st, 1.5f, is_pairs);
	}
	print_stats(name, st, is_pairs);
}

static void
run_sequence(bool use_rl, int nframes, uint32_t seed)
{
	DetectorHandle det;
	det.init(use_rl);
	std::mt19937 rng(seed);
	std::vector<uint8_t> img((size_t)kW * kH);

	struct Obj
	{
		float x, y, vx, vy;
		int led;
		uint32_t last_id{0};
		bool was_visible{false};
	};
	std::vector<Obj> objs;
	for (int k = 0; k < 20; k++) {
		float ang = (float)k * (6.2831853f / 20.0f);
		objs.push_back({640.0f + 140.0f * std::cos(ang), 480.0f + 110.0f * std::sin(ang), 0.0f, 0.0f, k});
	}

	int id_opportunities = 0, id_kept = 0;
	int lbl_opportunities = 0, lbl_correct = 0;
	std::vector<double> ms;

	for (int f = 0; f < nframes; f++) {
		std::fill(img.begin(), img.end(), 0);
		float t = (float)f * 0.05f;
		float shift_x = 12.0f * std::sin(t);
		float shift_y = 8.0f * std::cos(t * 1.3f);

		std::vector<TruthSpot> truth;
		for (auto &o : objs) {
			o.x = std::clamp(o.x + shift_x, 40.0f, (float)kW - 40.0f);
			o.y = std::clamp(o.y + shift_y, 40.0f, (float)kH - 40.0f);
			/* Brief occlusion on LED 0 during frames 100..104. */
			if (o.led == 0 && f >= 100 && f <= 104) {
				o.was_visible = false;
				continue;
			}
			add_gaussian(img, o.x, o.y, 190.0f, 0.95f, 0.95f);
			truth.push_back({o.x, o.y, o.led});
		}
		add_noise(img, rng, 1.5f);

		double dt_ms = det.push(img.data(), (int64_t)(f + 1) * 19230769LL, (uint64_t)(f + 1));
		ms.push_back(dt_ms);

		/* Pair truth to blobs and mark labels on frame 0 and after occlusion. */
		std::vector<t_blob> to_mark = det.sink.blobs;
		for (auto &b : to_mark) {
			b.matched_device_id = XRT_CONSTELLATION_INVALID_DEVICE_ID;
			b.matched_device_led_id = XRT_CONSTELLATION_INVALID_LED_ID;
		}
		for (const auto &tr : truth) {
			int best = -1;
			float best_d = 1.5f;
			for (size_t bi = 0; bi < det.sink.blobs.size(); bi++) {
				float d = std::hypot(det.sink.blobs[bi].center_distorted.x - tr.x,
				                     det.sink.blobs[bi].center_distorted.y - tr.y);
				if (d < best_d) {
					best_d = d;
					best = (int)bi;
				}
			}
			auto &o = objs[(size_t)tr.id];
			if (best >= 0) {
				const auto &b = det.sink.blobs[(size_t)best];
				if (o.was_visible) {
					id_opportunities++;
					if (b.blob_id == o.last_id) {
						id_kept++;
					}
					if (f > 0) {
						lbl_opportunities++;
						if (b.matched_device_id == 0 && b.matched_device_led_id == o.led) {
							lbl_correct++;
						}
					}
				}
				o.last_id = b.blob_id;
				o.was_visible = true;
				to_mark[(size_t)best].matched_device_id = 0;
				to_mark[(size_t)best].matched_device_led_id = (t_constellation_led_id_it)o.led;
			} else {
				o.was_visible = false;
			}
		}

		if (f == 0 || f == 105) {
			t_blob_observation obs{};
			obs.blobs = to_mark.data();
			obs.num_blobs = (uint32_t)to_mark.size();
			t_blobwatch_mark_blob_device(det.bw, &obs, 0);
		}
	}

	printf("%-10s id_ret %6.2f%%  lbl_acc %6.2f%%  ms p50 %.3f p90 %.3f\n", "sequence",
	       100.0 * (double)id_kept / std::max(1, id_opportunities),
	       100.0 * (double)lbl_correct / std::max(1, lbl_opportunities), pct(ms, 0.5), pct(ms, 0.9));
}

static void
run_all(const char *label, bool use_rl)
{
	printf("=== %s ===\n", label);
	const char *scenes[] = {"isolated", "faint", "saturated", "satsmear", "edgeon",
	                        "grazing",  "pairs", "leftedge",  "day"};
	uint32_t seed = 1001;
	for (const char *sc : scenes) {
		run_static_scene(sc, use_rl, 120, seed++);
	}
	run_sequence(use_rl, 200, 9999);
}

int
main(int argc, char **argv)
{
	bool only_rl = (argc > 1 && strcmp(argv[1], "rl") == 0);
	bool only_orig = (argc > 1 && strcmp(argv[1], "orig") == 0);
	if (!only_rl) {
		run_all("ORIG", false);
	}
	if (!only_orig) {
		run_all("RL_V2", true);
	}
	return 0;
}
