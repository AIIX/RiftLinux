// SPDX-FileCopyrightText: 2026 Aditya Mehra <aix.m@outlook.com>
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  RiftLinux's own (v2) constellation IR LED blob detector.
 *
 * Pipeline per frame:
 *  1. Edge-safe 16x16 tile background map (min of 4 enclosing tiles with
 *     continuous deadzone, preventing bright-to-dark edge spillover).
 *  2. Single-pass 4-connected row-run segmentation with union-find and
 *     fixed pre-allocated pools (no per-frame heap allocations).
 *  3. Attached-LED extraction from oversized bright glare surfaces, weighted
 *     against the surface's cut threshold.
 *  4. Prominence-based steepest-ascent watershed separation of multi-peak
 *     touching LEDs with plateau peak grouping and touching-only fragment merge.
 *  5. Compactness and local-contrast glare rejection, retaining narrow
 *     high-contrast motion streaks.
 *  6. Scale-invariant (~2-sigma) strict sub-threshold descending-skirt
 *     sub-pixel centroiding.
 *  7. Bottom-edge scanline delivery ordering, alpha-beta gated temporal
 *     tracking, and thread-safe collision-free label hash table.
 *
 * @ingroup tracking
 */

#include "rl_blob_detector.h"

#include "os/os_threading.h"
#include "tracking/t_camera_models.h"
#include "util/u_misc.h"

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>


#define RL_TILE_SHIFT 4
#define RL_TILE_SIZE (1 << RL_TILE_SHIFT)

/* Fixed upper bounds for deterministic bounded work per frame. */
#define RL_MAX_RUNS 65536u
#define RL_MAX_COMPS 8192u
#define RL_MAX_LIT_PIXELS 200000u
#define RL_SIDE_LIMIT 128u
#define RL_GRID_PIXELS (RL_SIDE_LIMIT * RL_SIDE_LIMIT)
#define RL_MAX_PEAKS 32u
#define RL_ATTACH_MAX_RUNS 4096u
#define RL_MAX_CANDS 1024u
#define RL_LABEL_CAP 1024u
#define RL_LABEL_MASK (RL_LABEL_CAP - 1u)

/* Default optical constants (verified on synthetic optical bench). */
#define RL_DEFAULT_BG_DEADZONE 8u
#define RL_SKIRT_FRAC 0.14f
#define RL_SKIRT_FLOOR_MIN 12.0f
#define RL_PROM_MIN 24
#define RL_PROM_RATIO 0.28f
#define RL_MAX_MINOR_SIGMA 3.2f
#define RL_MIN_FILL_RATIO 0.18f
#define RL_MAX_VEL_PX_S 3000.0f
#define RL_VEL_ALPHA 0.5f
#define RL_MATCH_RATIO_SQ 2.25f /* 1.5^2 uniqueness margin */

/* Skirt mode: 0 = core only, 1 = descending skirt, 2 = obstruction-guarded descending skirt. */
enum rl_skirt_mode
{
	RL_SKIRT_OFF = 0,
	RL_SKIRT_ASYM = 1,
	RL_SKIRT_GUARDED = 2,
};

/* Small-blob policy: 0 = core >= 2px & (w>=2 or 2-sided skirt), 1 = w>=2 only, 2 = all >=2px. */
enum rl_thin_mode
{
	RL_THIN_SKIRT_OR_WIDE = 0,
	RL_THIN_WIDE_ONLY = 1,
	RL_THIN_ALL_2PX = 2,
};

struct rl_run
{
	uint16_t y;
	uint16_t x0;
	uint16_t x1; /* inclusive */
	uint8_t peak;
	uint8_t max_excess; /* max(v - eff_bg) along run */
	uint8_t min_bg;
	uint8_t max_thr;
	uint32_t parent;
	int32_t next_in_comp;
};

struct rl_comp
{
	uint16_t x0, y0, x1, y1; /* inclusive */
	uint32_t pixels;
	uint32_t run_head;
	uint8_t peak;
	uint8_t max_excess;
	uint8_t min_bg;
};

struct rl_cand
{
	float cx, cy;
	uint16_t bx, by, bw, bh; /* raw pixel bbox */
	uint16_t pixels;
	uint8_t peak;
	uint8_t contrast; /* peak - bg_low */
	float brightness;
	bool thin_1col;
	bool has_2side_skirt;
};

struct rl_track
{
	uint32_t id;
	float x, y;
	float vx, vy;
	bool has_vel;
};

struct rl_label_entry
{
	uint32_t blob_id;
	t_constellation_device_id_t device_id;
	t_constellation_led_id_it led_id;
	uint64_t last_frame;
	uint8_t state; /* 0 = empty, 1 = occupied, 2 = tombstone */
};

struct rl_blob_detector
{
	struct xrt_frame_node node;
	struct xrt_frame_sink frame_sink;
	struct t_blobwatch blobwatch;

	struct t_blob_sink *out_sink;
	struct t_rift_blobwatch_params params;
	struct t_camera_model_params cam;
	bool has_valid_cam;
	bool in_xfctx;

	uint16_t max_side;
	uint8_t bg_deadzone;
	enum rl_skirt_mode skirt_mode;
	enum rl_thin_mode thin_mode;
	bool enable_split;

	/* Frame-sized tile background buffer (lazily allocated on dimension change). */
	uint32_t width;
	uint32_t height;
	uint32_t tiles_x;
	uint32_t tiles_y;
	uint8_t *tile_bg;

	/* Fixed pre-allocated segmentation & watershed scratch pools. */
	struct rl_run *runs;
	struct rl_comp *comps;
	int32_t *root_to_comp;
	uint32_t *row_run_start;
	uint32_t *row_run_end;
	uint32_t row_cap;

	/* Attached-surface extraction scratch. */
	struct rl_run *attach_runs;
	struct rl_comp *attach_comps;
	int32_t *attach_root_to_comp;

	/* Component local raster & watershed scratch (RL_SIDE_LIMIT x RL_SIDE_LIMIT). */
	uint8_t grid_val[RL_GRID_PIXELS];
	uint8_t grid_bg[RL_GRID_PIXELS];
	uint8_t grid_thr[RL_GRID_PIXELS];
	uint8_t grid_mask[RL_GRID_PIXELS];
	uint8_t grid_label[RL_GRID_PIXELS];
	uint8_t grid_vis[RL_GRID_PIXELS];
	uint16_t bfs_q[RL_GRID_PIXELS];
	uint16_t sort_idx[RL_GRID_PIXELS];

	/* Candidate and observation buffers. */
	struct rl_cand cands[RL_MAX_CANDS];
	uint32_t cand_count;
	struct t_blob out_blobs[XRT_CONSTELLATION_MAX_BLOBS_PER_FRAME];

	/* Temporal tracker state. */
	struct rl_track prev[XRT_CONSTELLATION_MAX_BLOBS_PER_FRAME];
	uint32_t prev_count;
	int64_t prev_ts_ns;
	uint32_t next_blob_id;
	uint64_t obs_id;
	uint64_t frame_seq;

	/* Thread-safe label table (protected by label_lock). */
	struct os_mutex label_lock;
	struct rl_label_entry labels[RL_LABEL_CAP];
	uint32_t label_used; /* occupied + tombstones */
};

static inline uint32_t
u32_min(uint32_t a, uint32_t b)
{
	return a < b ? a : b;
}

static inline int
i32_clamp(int v, int lo, int hi)
{
	return v < lo ? lo : (v > hi ? hi : v);
}

static inline float
f32_clamp(float v, float lo, float hi)
{
	return v < lo ? lo : (v > hi ? hi : v);
}

bool
rl_blob_detector_enabled(void)
{
	// v2 by default; "original" (or "0") the detector RiftLinux started from, 0.1.7's.
	const char *env = getenv("RIFTLINUX_BLOB_DETECTOR");
	if (env == NULL || env[0] == '\0') {
		return true;
	}
	return strcmp(env, "original") != 0 && strcmp(env, "0") != 0;
}

/* -------------------------------------------------------------------------
 * Label hash table (open-addressed, linear probing, full uint32_t key)
 * ------------------------------------------------------------------------- */

static inline uint32_t
hash_u32(uint32_t x)
{
	x ^= x >> 16;
	x *= 0x7feb352du;
	x ^= x >> 15;
	x *= 0x846ca68bu;
	x ^= x >> 16;
	return x;
}

static void
labels_rehash_locked(struct rl_blob_detector *d)
{
	struct rl_label_entry tmp[RL_LABEL_CAP];
	memset(tmp, 0, sizeof(tmp));
	uint32_t count = 0;

	for (uint32_t i = 0; i < RL_LABEL_CAP; i++) {
		if (d->labels[i].state != 1) {
			continue;
		}
		uint32_t slot = hash_u32(d->labels[i].blob_id) & RL_LABEL_MASK;
		while (tmp[slot].state == 1) {
			slot = (slot + 1u) & RL_LABEL_MASK;
		}
		tmp[slot] = d->labels[i];
		count++;
	}
	memcpy(d->labels, tmp, sizeof(tmp));
	d->label_used = count;
}

static struct rl_label_entry *
labels_find_locked(struct rl_blob_detector *d, uint32_t blob_id)
{
	uint32_t slot = hash_u32(blob_id) & RL_LABEL_MASK;
	for (uint32_t step = 0; step < RL_LABEL_CAP; step++) {
		struct rl_label_entry *e = &d->labels[slot];
		if (e->state == 0) {
			return NULL;
		}
		if (e->state == 1 && e->blob_id == blob_id) {
			return e;
		}
		slot = (slot + 1u) & RL_LABEL_MASK;
	}
	return NULL;
}

static void
labels_upsert_locked(struct rl_blob_detector *d,
                     uint32_t blob_id,
                     t_constellation_device_id_t device_id,
                     t_constellation_led_id_it led_id,
                     uint64_t frame_seq)
{
	if (d->label_used >= (RL_LABEL_CAP * 3u) / 4u) {
		labels_rehash_locked(d);
	}

	uint32_t slot = hash_u32(blob_id) & RL_LABEL_MASK;
	int32_t first_tomb = -1;
	for (uint32_t step = 0; step < RL_LABEL_CAP; step++) {
		struct rl_label_entry *e = &d->labels[slot];
		if (e->state == 0) {
			uint32_t dst = first_tomb >= 0 ? (uint32_t)first_tomb : slot;
			if (first_tomb < 0) {
				d->label_used++;
			}
			d->labels[dst].blob_id = blob_id;
			d->labels[dst].device_id = device_id;
			d->labels[dst].led_id = led_id;
			d->labels[dst].last_frame = frame_seq;
			d->labels[dst].state = 1;
			return;
		}
		if (e->state == 1 && e->blob_id == blob_id) {
			e->device_id = device_id;
			e->led_id = led_id;
			e->last_frame = frame_seq;
			return;
		}
		if (e->state == 2 && first_tomb < 0) {
			first_tomb = (int32_t)slot;
		}
		slot = (slot + 1u) & RL_LABEL_MASK;
	}
}

static void
labels_prune_stale_locked(struct rl_blob_detector *d, uint64_t min_frame)
{
	uint32_t alive = 0;
	for (uint32_t i = 0; i < RL_LABEL_CAP; i++) {
		if (d->labels[i].state == 1) {
			if (d->labels[i].last_frame < min_frame) {
				d->labels[i].state = 2;
			} else {
				alive++;
			}
		}
	}
	if (d->label_used > alive + 128u) {
		labels_rehash_locked(d);
	}
}

/* -------------------------------------------------------------------------
 * Frame validation and tile background map
 * ------------------------------------------------------------------------- */

static bool
frame_is_valid(const struct xrt_frame *frame)
{
	if (frame == NULL || frame->data == NULL) {
		return false;
	}
	if (frame->format != XRT_FORMAT_L8) {
		return false;
	}
	if (frame->width == 0 || frame->height == 0) {
		return false;
	}
	if (frame->width > UINT16_MAX || frame->height > UINT16_MAX) {
		return false;
	}
	if (frame->stride < frame->width) {
		return false;
	}
	return true;
}

static bool
ensure_frame_buffers(struct rl_blob_detector *d, uint32_t w, uint32_t h)
{
	const uint32_t tx = (w + RL_TILE_SIZE - 1u) >> RL_TILE_SHIFT;
	const uint32_t ty = (h + RL_TILE_SIZE - 1u) >> RL_TILE_SHIFT;

	if (d->tile_bg == NULL || tx != d->tiles_x || ty != d->tiles_y) {
		uint8_t *nb = (uint8_t *)malloc((size_t)tx * (size_t)ty);
		if (nb == NULL) {
			return false;
		}
		free(d->tile_bg);
		d->tile_bg = nb;
		d->tiles_x = tx;
		d->tiles_y = ty;
	}

	if (d->row_run_start == NULL || h > d->row_cap) {
		uint32_t *ns = (uint32_t *)malloc((size_t)h * sizeof(uint32_t));
		uint32_t *ne = (uint32_t *)malloc((size_t)h * sizeof(uint32_t));
		if (ns == NULL || ne == NULL) {
			free(ns);
			free(ne);
			return false;
		}
		free(d->row_run_start);
		free(d->row_run_end);
		d->row_run_start = ns;
		d->row_run_end = ne;
		d->row_cap = h;
	}

	d->width = w;
	d->height = h;
	return true;
}

/* Compute 25th percentile (4th smallest of 16 samples) per 16x16 tile. */
static void
compute_tile_background(struct rl_blob_detector *d, const uint8_t *data, size_t stride)
{
	const uint32_t w = d->width;
	const uint32_t h = d->height;
	const uint32_t tx_n = d->tiles_x;
	const uint32_t ty_n = d->tiles_y;

	for (uint32_t ty = 0; ty < ty_n; ty++) {
		const uint32_t y_base = ty << RL_TILE_SHIFT;
		uint32_t ys[4];
		for (uint32_t k = 0; k < 4; k++) {
			uint32_t y = y_base + 2u + k * 4u;
			ys[k] = y < h ? y : (h - 1u);
		}
		const uint8_t *r0 = data + (size_t)ys[0] * stride;
		const uint8_t *r1 = data + (size_t)ys[1] * stride;
		const uint8_t *r2 = data + (size_t)ys[2] * stride;
		const uint8_t *r3 = data + (size_t)ys[3] * stride;
		uint8_t *out_row = d->tile_bg + (size_t)ty * tx_n;

		for (uint32_t tx = 0; tx < tx_n; tx++) {
			const uint32_t x_base = tx << RL_TILE_SHIFT;
			uint32_t xs[4];
			for (uint32_t k = 0; k < 4; k++) {
				uint32_t x = x_base + 2u + k * 4u;
				xs[k] = x < w ? x : (w - 1u);
			}

			/* Keep the 4 smallest of 16 samples; low[3] is the 4th smallest (~p25). */
			uint8_t low[4] = {255, 255, 255, 255};
			const uint8_t *rows[4] = {r0, r1, r2, r3};
			for (uint32_t r = 0; r < 4; r++) {
				const uint8_t *rp = rows[r];
				for (uint32_t c = 0; c < 4; c++) {
					uint8_t v = rp[xs[c]];
					if (v < low[3]) {
						low[3] = v;
						if (low[3] < low[2]) {
							uint8_t t = low[2];
							low[2] = low[3];
							low[3] = t;
							if (low[2] < low[1]) {
								t = low[1];
								low[1] = low[2];
								low[2] = t;
								if (low[1] < low[0]) {
									t = low[0];
									low[0] = low[1];
									low[1] = t;
								}
							}
						}
					}
				}
			}
			out_row[tx] = low[3];
		}
	}
}

/* Edge-safe effective background at pixel (x, y): min of 4 enclosing tiles with continuous deadzone. */
static inline uint8_t
effective_bg_at(const struct rl_blob_detector *d, uint32_t x, uint32_t y)
{
	const uint32_t tx0 = x >= 8u ? ((x - 8u) >> RL_TILE_SHIFT) : 0u;
	const uint32_t tx1 = (tx0 + 1u < d->tiles_x) ? (tx0 + 1u) : tx0;
	const uint32_t ty0 = y >= 8u ? ((y - 8u) >> RL_TILE_SHIFT) : 0u;
	const uint32_t ty1 = (ty0 + 1u < d->tiles_y) ? (ty0 + 1u) : ty0;

	const uint8_t *row0 = d->tile_bg + (size_t)ty0 * d->tiles_x;
	const uint8_t *row1 = d->tile_bg + (size_t)ty1 * d->tiles_x;

	uint8_t m = row0[tx0];
	if (row0[tx1] < m) {
		m = row0[tx1];
	}
	if (row1[tx0] < m) {
		m = row1[tx0];
	}
	if (row1[tx1] < m) {
		m = row1[tx1];
	}
	return m > d->bg_deadzone ? (uint8_t)(m - d->bg_deadzone) : 0u;
}

static inline uint8_t
lit_thr_from_bg(const struct rl_blob_detector *d, uint8_t eff_bg)
{
	const uint32_t s = (uint32_t)eff_bg + (uint32_t)d->params.pixel_threshold;
	return s > 255u ? 255u : (uint8_t)s;
}

/* -------------------------------------------------------------------------
 * Union-find over runs (4-connected strict column overlap)
 * ------------------------------------------------------------------------- */

static inline uint32_t
uf_find(struct rl_run *runs, uint32_t i)
{
	while (runs[i].parent != i) {
		runs[i].parent = runs[runs[i].parent].parent;
		i = runs[i].parent;
	}
	return i;
}

static inline void
uf_union(struct rl_run *runs, uint32_t a, uint32_t b)
{
	uint32_t ra = uf_find(runs, a);
	uint32_t rb = uf_find(runs, b);
	if (ra == rb) {
		return;
	}
	if (ra < rb) {
		runs[rb].parent = ra;
	} else {
		runs[ra].parent = rb;
	}
}

/* Fast-path dark-row check: returns true if all tiles touching row y have eff_bg == 0. */
static inline bool
row_has_zero_bg(const uint8_t *trow0, const uint8_t *trow1, uint32_t tx_n, uint8_t deadzone)
{
	for (uint32_t tx = 0; tx < tx_n; tx++) {
		if (trow0[tx] > deadzone && trow1[tx] > deadzone) {
			return false;
		}
	}
	return true;
}

/* Returns true if segmented normally, false on extreme glare flood (caller preserves tracks). */
static bool
segment_frame(struct rl_blob_detector *d,
              const uint8_t *data,
              size_t stride,
              uint32_t *out_run_count,
              uint32_t *out_comp_count)
{
	const uint32_t w = d->width;
	const uint32_t h = d->height;
	const uint8_t pthr = d->params.pixel_threshold;
	const uint8_t deadzone = d->bg_deadzone;
	const uint32_t tx_n = d->tiles_x;
	const uint32_t ty_n = d->tiles_y;

	uint32_t run_count = 0;
	uint32_t lit_pixels = 0;
	bool capped = false;

	/* Cache per-span effective background & threshold across the 16 rows of each (ty0, ty1) band. */
	uint32_t cached_ty0 = UINT32_MAX;
	uint32_t cached_ty1 = UINT32_MAX;
	uint8_t band_bg[257];
	uint8_t band_thr[257];
	uint16_t band_xend[257];
	uint32_t band_spans = 0;
	bool band_zero_bg = false;
	const bool can_cache_band = (tx_n <= 256u);

	for (uint32_t y = 0; y < h; y++) {
		const uint8_t *row = data + (size_t)y * stride;
		const uint32_t ty0 = y >= 8u ? ((y - 8u) >> RL_TILE_SHIFT) : 0u;
		const uint32_t ty1 = (ty0 + 1u < ty_n) ? (ty0 + 1u) : ty0;
		const uint8_t *trow0 = d->tile_bg + (size_t)ty0 * tx_n;
		const uint8_t *trow1 = d->tile_bg + (size_t)ty1 * tx_n;

		if (can_cache_band && (ty0 != cached_ty0 || ty1 != cached_ty1)) {
			cached_ty0 = ty0;
			cached_ty1 = ty1;
			band_spans = 0;
			band_zero_bg = true;
			uint32_t cx = 0;
			while (cx < w) {
				uint32_t sx_end;
				uint32_t tx0, tx1;
				if (cx < 8u) {
					tx0 = 0u;
					tx1 = 0u;
					sx_end = u32_min(8u, w);
				} else {
					tx0 = (cx - 8u) >> RL_TILE_SHIFT;
					tx1 = (tx0 + 1u < tx_n) ? (tx0 + 1u) : tx0;
					sx_end = u32_min(8u + ((tx0 + 1u) << RL_TILE_SHIFT), w);
				}
				uint8_t m = trow0[tx0];
				if (trow0[tx1] < m) {
					m = trow0[tx1];
				}
				if (trow1[tx0] < m) {
					m = trow1[tx0];
				}
				if (trow1[tx1] < m) {
					m = trow1[tx1];
				}
				const uint8_t eff_bg = m > deadzone ? (uint8_t)(m - deadzone) : 0u;
				const uint32_t thr32 = (uint32_t)eff_bg + (uint32_t)pthr;
				const uint8_t span_thr = thr32 > 255u ? 255u : (uint8_t)thr32;
				if (eff_bg != 0u) {
					band_zero_bg = false;
				}
				if (band_spans > 0 && band_bg[band_spans - 1u] == eff_bg &&
				    band_thr[band_spans - 1u] == span_thr) {
					band_xend[band_spans - 1u] = (uint16_t)sx_end;
				} else {
					band_bg[band_spans] = eff_bg;
					band_thr[band_spans] = span_thr;
					band_xend[band_spans] = (uint16_t)sx_end;
					band_spans++;
				}
				cx = sx_end;
			}
		}

		const uint32_t row_start = run_count;
		bool in_run = false;
		uint16_t rx0 = 0;
		uint8_t rpeak = 0;
		uint8_t rexcess = 0;
		uint8_t rminbg = 255;
		uint8_t rmaxthr = 0;

		const bool zero_bg = can_cache_band ? band_zero_bg : row_has_zero_bg(trow0, trow1, tx_n, deadzone);

		if (zero_bg && pthr < 255u) {
			const uint64_t hi = 0x8080808080808080ULL;
			const bool lt128 = (pthr < 128u);
			const uint64_t add = (uint64_t)(lt128 ? (127u - pthr) : (255u - pthr)) * 0x0101010101010101ULL;
			uint32_t x = 0;
			while (x < w) {
				if (!in_run) {
					if (lt128) {
						while (x + 8u <= w) {
							uint64_t w64;
							memcpy(&w64, row + x, sizeof(w64));
							if (((w64 | (w64 + add)) & hi) == 0ULL) {
								x += 8u;
							} else {
								break;
							}
						}
					} else {
						while (x + 8u <= w) {
							uint64_t w64;
							memcpy(&w64, row + x, sizeof(w64));
							if ((((w64 & ~hi) + add) & w64 & hi) == 0ULL) {
								x += 8u;
							} else {
								break;
							}
						}
					}
					if (x >= w) {
						break;
					}
				}
				const uint8_t v = row[x++];
				if (v > pthr) {
					lit_pixels++;
					if (lit_pixels > RL_MAX_LIT_PIXELS) {
						return false;
					}
					if (!in_run) {
						in_run = true;
						rx0 = (uint16_t)(x - 1u);
						rpeak = v;
						rexcess = v;
						rminbg = 0u;
						rmaxthr = pthr;
					} else if (v > rpeak) {
						rpeak = v;
						rexcess = v;
					}
				} else if (in_run) {
					if (run_count < RL_MAX_RUNS) {
						struct rl_run *r = &d->runs[run_count];
						r->y = (uint16_t)y;
						r->x0 = rx0;
						r->x1 = (uint16_t)(x - 2u);
						r->peak = rpeak;
						r->max_excess = rexcess;
						r->min_bg = 0u;
						r->max_thr = pthr;
						r->parent = run_count;
						r->next_in_comp = -1;
						run_count++;
					} else {
						capped = true;
					}
					in_run = false;
				}
			}
		} else {
		uint32_t x = 0;
		uint32_t span_i = 0;
		while (x < w) {
			uint32_t sx_end;
			uint8_t eff_bg;
			uint8_t span_thr;
			if (can_cache_band) {
				sx_end = (uint32_t)band_xend[span_i];
				eff_bg = band_bg[span_i];
				span_thr = band_thr[span_i];
				span_i++;
			} else {
				uint32_t tx0, tx1;
				if (x < 8u) {
					tx0 = 0u;
					tx1 = 0u;
					sx_end = u32_min(8u, w);
				} else {
					tx0 = (x - 8u) >> RL_TILE_SHIFT;
					tx1 = (tx0 + 1u < tx_n) ? (tx0 + 1u) : tx0;
					sx_end = u32_min(8u + ((tx0 + 1u) << RL_TILE_SHIFT), w);
				}

				uint8_t m = trow0[tx0];
				if (trow0[tx1] < m) {
					m = trow0[tx1];
				}
				if (trow1[tx0] < m) {
					m = trow1[tx0];
				}
				if (trow1[tx1] < m) {
					m = trow1[tx1];
				}
				eff_bg = m > deadzone ? (uint8_t)(m - deadzone) : 0u;
				const uint32_t thr32 = (uint32_t)eff_bg + (uint32_t)pthr;
				span_thr = thr32 > 255u ? 255u : (uint8_t)thr32;
			}

			if (span_thr == 255u) {
				if (in_run) {
					if (run_count < RL_MAX_RUNS) {
						struct rl_run *r = &d->runs[run_count];
						r->y = (uint16_t)y;
						r->x0 = rx0;
						r->x1 = (uint16_t)(x - 1u);
						r->peak = rpeak;
						r->max_excess = rexcess;
						r->min_bg = rminbg;
						r->max_thr = rmaxthr;
						r->parent = run_count;
						r->next_in_comp = -1;
						run_count++;
					} else {
						capped = true;
					}
					in_run = false;
				}
				x = sx_end;
				continue;
			}

			const uint64_t hi = 0x8080808080808080ULL;
			const bool lt128 = (span_thr < 128u);
			const uint64_t add = (uint64_t)(lt128 ? (127u - span_thr) : (255u - span_thr)) * 0x0101010101010101ULL;

			while (x < sx_end) {
				if (!in_run) {
					if (lt128) {
						while (x + 8u <= sx_end) {
							uint64_t w64;
							memcpy(&w64, row + x, sizeof(w64));
							if (((w64 | (w64 + add)) & hi) == 0ULL) {
								x += 8u;
							} else {
								break;
							}
						}
					} else {
						while (x + 8u <= sx_end) {
							uint64_t w64;
							memcpy(&w64, row + x, sizeof(w64));
							if ((((w64 & ~hi) + add) & w64 & hi) == 0ULL) {
								x += 8u;
							} else {
								break;
							}
						}
					}
					if (x >= sx_end) {
						break;
					}
				}
				const uint8_t v = row[x++];
				if (v > span_thr) {
					lit_pixels++;
					if (lit_pixels > RL_MAX_LIT_PIXELS) {
						return false;
					}
					const uint8_t ex = (uint8_t)(v - eff_bg);
					if (!in_run) {
						in_run = true;
						rx0 = (uint16_t)(x - 1u);
						rpeak = v;
						rexcess = ex;
						rminbg = eff_bg;
						rmaxthr = span_thr;
					} else {
						if (v > rpeak) {
							rpeak = v;
						}
						if (ex > rexcess) {
							rexcess = ex;
						}
						if (eff_bg < rminbg) {
							rminbg = eff_bg;
						}
						if (span_thr > rmaxthr) {
							rmaxthr = span_thr;
						}
					}
				} else if (in_run) {
					if (run_count < RL_MAX_RUNS) {
						struct rl_run *r = &d->runs[run_count];
						r->y = (uint16_t)y;
						r->x0 = rx0;
						r->x1 = (uint16_t)(x - 2u);
						r->peak = rpeak;
						r->max_excess = rexcess;
						r->min_bg = rminbg;
						r->max_thr = rmaxthr;
						r->parent = run_count;
						r->next_in_comp = -1;
						run_count++;
					} else {
						capped = true;
					}
					in_run = false;
				}
			}
		}
		}

		if (in_run) {
			if (run_count < RL_MAX_RUNS) {
				struct rl_run *r = &d->runs[run_count];
				r->y = (uint16_t)y;
				r->x0 = rx0;
				r->x1 = (uint16_t)(w - 1u);
				r->peak = rpeak;
				r->max_excess = rexcess;
				r->min_bg = rminbg;
				r->max_thr = rmaxthr;
				r->parent = run_count;
				r->next_in_comp = -1;
				run_count++;
			} else {
				capped = true;
			}
		}

		d->row_run_start[y] = row_start;
		d->row_run_end[y] = run_count;

		/* 4-connected union with previous row: strict column overlap [x0, x1]. */
		if (y > 0 && row_start < run_count) {
			uint32_t pi = d->row_run_start[y - 1u];
			const uint32_t pe = d->row_run_end[y - 1u];
			for (uint32_t ci = row_start; ci < run_count; ci++) {
				const uint16_t cx0 = d->runs[ci].x0;
				const uint16_t cx1 = d->runs[ci].x1;
				while (pi < pe && d->runs[pi].x1 < cx0) {
					pi++;
				}
				for (uint32_t pj = pi; pj < pe && d->runs[pj].x0 <= cx1; pj++) {
					uf_union(d->runs, pj, ci);
				}
			}
		}
	}

	(void)capped;

	/* Group runs into components via root_to_comp. */
	for (uint32_t i = 0; i < run_count; i++) {
		d->root_to_comp[i] = -1;
	}

	uint32_t comp_count = 0;
	for (uint32_t i = 0; i < run_count; i++) {
		const uint32_t root = uf_find(d->runs, i);
		int32_t cid = d->root_to_comp[root];
		if (cid < 0) {
			if (comp_count >= RL_MAX_COMPS) {
				continue;
			}
			cid = (int32_t)comp_count++;
			d->root_to_comp[root] = cid;
			struct rl_comp *c = &d->comps[cid];
			c->x0 = d->runs[i].x0;
			c->y0 = d->runs[i].y;
			c->x1 = d->runs[i].x1;
			c->y1 = d->runs[i].y;
			c->pixels = (uint32_t)(d->runs[i].x1 - d->runs[i].x0 + 1u);
			c->run_head = i;
			c->peak = d->runs[i].peak;
			c->max_excess = d->runs[i].max_excess;
			c->min_bg = d->runs[i].min_bg;
			d->runs[i].next_in_comp = -1;
		} else {
			struct rl_comp *c = &d->comps[cid];
			const struct rl_run *r = &d->runs[i];
			if (r->x0 < c->x0) {
				c->x0 = r->x0;
			}
			if (r->x1 > c->x1) {
				c->x1 = r->x1;
			}
			if (r->y < c->y0) {
				c->y0 = r->y;
			}
			if (r->y > c->y1) {
				c->y1 = r->y;
			}
			c->pixels += (uint32_t)(r->x1 - r->x0 + 1u);
			if (r->peak > c->peak) {
				c->peak = r->peak;
			}
			if (r->max_excess > c->max_excess) {
				c->max_excess = r->max_excess;
			}
			if (r->min_bg < c->min_bg) {
				c->min_bg = r->min_bg;
			}
			d->runs[i].next_in_comp = (int32_t)c->run_head;
			c->run_head = i;
		}
	}

	*out_run_count = run_count;
	*out_comp_count = comp_count;
	return true;
}

/* -------------------------------------------------------------------------
 * Per-blob ring background, glare checks, and descending-skirt centroiding
 * ------------------------------------------------------------------------- */

static void
estimate_ring_bg(const struct rl_blob_detector *d,
                 const uint8_t *data,
                 size_t stride,
                 int bx,
                 int by,
                 int bw,
                 int bh,
                 uint8_t local_thr,
                 uint8_t *out_p15,
                 uint8_t *out_p50)
{
	uint16_t hist[256];
	memset(hist, 0, sizeof(hist));
	uint32_t n = 0;

	const int x0 = bx - 2;
	const int y0 = by - 2;
	const int x1 = bx + bw + 1;
	const int y1 = by + bh + 1;

	/* Sample outer 1-px perimeter of the 2-px padded box (unlit pixels only). */
	if (y0 >= 0) {
		const uint8_t *r = data + (size_t)y0 * stride;
		const int xs = i32_clamp(x0, 0, (int)d->width - 1);
		const int xe = i32_clamp(x1, 0, (int)d->width - 1);
		for (int x = xs; x <= xe; x++) {
			uint8_t v = r[x];
			if (v <= local_thr) {
				hist[v]++;
				n++;
			}
		}
	}
	if (y1 < (int)d->height) {
		const uint8_t *r = data + (size_t)y1 * stride;
		const int xs = i32_clamp(x0, 0, (int)d->width - 1);
		const int xe = i32_clamp(x1, 0, (int)d->width - 1);
		for (int x = xs; x <= xe; x++) {
			uint8_t v = r[x];
			if (v <= local_thr) {
				hist[v]++;
				n++;
			}
		}
	}
	const int ys = i32_clamp(y0 + 1, 0, (int)d->height - 1);
	const int ye = i32_clamp(y1 - 1, 0, (int)d->height - 1);
	for (int y = ys; y <= ye; y++) {
		const uint8_t *r = data + (size_t)y * stride;
		if (x0 >= 0) {
			uint8_t v = r[x0];
			if (v <= local_thr) {
				hist[v]++;
				n++;
			}
		}
		if (x1 < (int)d->width) {
			uint8_t v = r[x1];
			if (v <= local_thr) {
				hist[v]++;
				n++;
			}
		}
	}

	if (n == 0) {
		*out_p15 = 0;
		*out_p50 = 0;
		return;
	}

	const uint32_t t15 = (n * 15u) / 100u;
	const uint32_t t50 = n / 2u;
	uint32_t acc = 0;
	bool got15 = false;
	uint8_t p15 = 0, p50 = 0;
	for (uint32_t v = 0; v < 256u; v++) {
		acc += hist[v];
		if (!got15 && acc > t15) {
			p15 = (uint8_t)v;
			got15 = true;
		}
		if (acc > t50) {
			p50 = (uint8_t)v;
			break;
		}
	}
	*out_p15 = p15;
	*out_p50 = p50;
}

static inline bool
skirt_pixel_qualifies(const struct rl_blob_detector *d,
                      const uint8_t *data,
                      size_t stride,
                      int gx0,
                      int gy0,
                      int gw,
                      int gh,
                      int bx,
                      int by,
                      int bw,
                      int bh,
                      int x,
                      int y,
                      uint8_t local_thr,
                      float lvl,
                      float *out_w)
{
	if (x < 1 || x >= (int)d->width - 1 || y < 1 || y >= (int)d->height - 1) {
		return false;
	}

	/* Never steal a core pixel belonging to another region in the same component. */
	if (x >= gx0 && x < gx0 + gw && y >= gy0 && y < gy0 + gh) {
		if (d->grid_mask[(y - gy0) * gw + (x - gx0)] != 0) {
			return false;
		}
	}

	const uint8_t v = data[(size_t)y * stride + (size_t)x];
	if (v > local_thr) {
		return false;
	}

	const int dx = (x < bx) ? -1 : ((x >= bx + bw) ? 1 : 0);
	const int dy = (y < by) ? -1 : ((y >= by + bh) ? 1 : 0);
	if (dx == 0 && dy == 0) {
		return false;
	}

	const uint8_t v_out = data[(size_t)(y + dy) * stride + (size_t)(x + dx)];
	if ((int)v <= (int)v_out + 1) {
		return false;
	}

	const float base = lvl > (float)v_out ? lvl : (float)v_out;
	const float w = (float)v - base;
	if (w <= 0.0f) {
		return false;
	}
	*out_w = w;
	return true;
}

/* True if the mirror pixel across the core is obstructed by a neighboring LED or rising bright wall. */
static inline bool
skirt_mirror_obstructed(const struct rl_blob_detector *d,
                        const uint8_t *data,
                        size_t stride,
                        int gx0,
                        int gy0,
                        int gw,
                        int gh,
                        int bx,
                        int by,
                        int bw,
                        int bh,
                        int mx,
                        int my,
                        uint8_t local_thr)
{
	if (mx < 1 || mx >= (int)d->width - 1 || my < 1 || my >= (int)d->height - 1) {
		return true;
	}
	if (mx >= gx0 && mx < gx0 + gw && my >= gy0 && my < gy0 + gh) {
		if (d->grid_mask[(my - gy0) * gw + (mx - gx0)] != 0) {
			return true;
		}
	}
	const uint8_t mv = data[(size_t)my * stride + (size_t)mx];
	if (mv > local_thr) {
		return true;
	}
	const int mdx = (mx < bx) ? -1 : ((mx >= bx + bw) ? 1 : 0);
	const int mdy = (my < by) ? -1 : ((my >= by + bh) ? 1 : 0);
	if (mdx == 0 && mdy == 0) {
		return false;
	}
	const uint8_t mv_out = data[(size_t)(my + mdy) * stride + (size_t)(mx + mdx)];
	/* Obstructed only when the outward pixel rises above the mirror pixel (neighbor LED or wall). */
	return (int)mv_out > (int)mv + 2;
}

/* Measure a single region (either an unsplit component with target_label==0, or a watershed region). */
static void
measure_region(struct rl_blob_detector *d,
               const uint8_t *data,
               size_t stride,
               int gx0,
               int gy0,
               int gw,
               int gh,
               uint8_t target_label,
               int forced_bg)
{
	if (d->cand_count >= RL_MAX_CANDS) {
		return;
	}

	int rx0 = gx0 + gw;
	int ry0 = gy0 + gh;
	int rx1 = gx0 - 1;
	int ry1 = gy0 - 1;
	uint32_t pixels = 0;
	uint8_t peak = 0;
	uint8_t max_excess = 0;
	uint8_t min_thr = 255;
	uint8_t max_thr = 0;
	float br_sum = 0.0f;

	for (int ly = 0; ly < gh; ly++) {
		const int off = ly * gw;
		for (int lx = 0; lx < gw; lx++) {
			const int idx = off + lx;
			if (d->grid_mask[idx] == 0) {
				continue;
			}
			if (target_label != 0 && d->grid_label[idx] != target_label) {
				continue;
			}
			const int ax = gx0 + lx;
			const int ay = gy0 + ly;
			const uint8_t v = d->grid_val[idx];
			const uint8_t b = d->grid_bg[idx];
			const uint8_t t = d->grid_thr[idx];
			const uint8_t ex = v > b ? (uint8_t)(v - b) : 0u;

			if (ax < rx0) {
				rx0 = ax;
			}
			if (ax > rx1) {
				rx1 = ax;
			}
			if (ay < ry0) {
				ry0 = ay;
			}
			if (ay > ry1) {
				ry1 = ay;
			}
			pixels++;
			if (v > peak) {
				peak = v;
			}
			if (ex > max_excess) {
				max_excess = ex;
			}
			if (t < min_thr) {
				min_thr = t;
			}
			if (t > max_thr) {
				max_thr = t;
			}
			const float denom = (float)(255 - (int)t);
			if (denom > 0.0f && v > t) {
				br_sum += (float)(v - t) / denom;
			}
		}
	}

	if (pixels < 2u) {
		return;
	}

	const int bw = rx1 - rx0 + 1;
	const int bh = ry1 - ry0 + 1;
	if (bw <= 0 || bh <= 0 || (uint32_t)bw > d->max_side || (uint32_t)bh > d->max_side) {
		return;
	}

	if (max_excess < d->params.blob_required_threshold) {
		return;
	}

	uint8_t bg_low = 0;
	uint8_t bg_med = 0;
	if (forced_bg >= 0) {
		bg_low = (uint8_t)forced_bg;
		bg_med = (uint8_t)forced_bg;
	} else {
		estimate_ring_bg(d, data, stride, rx0, ry0, bw, bh, min_thr, &bg_low, &bg_med);
	}

	const int contrast_low = (int)peak - (int)bg_low;
	if (contrast_low < (int)d->params.blob_required_threshold) {
		return;
	}

	/* Glare/shape rejection on larger blobs (4x4+): reject flat/wide/hollow glare, keep narrow streaks. */
	if (bw >= 4 && bh >= 4) {
		const int contrast_med = (int)peak - (int)bg_med;
		if (contrast_med < (int)d->params.blob_required_threshold) {
			return;
		}
		/* Compute weighted second central moments for minor/major axis compactness check. */
		double sw0 = 0.0, sx0 = 0.0, sy0 = 0.0, sxx = 0.0, syy = 0.0, sxy = 0.0;
		for (int ly = ry0 - gy0; ly <= ry1 - gy0; ly++) {
			const int off = ly * gw;
			for (int lx = rx0 - gx0; lx <= rx1 - gx0; lx++) {
				const int idx = off + lx;
				if (d->grid_mask[idx] == 0) {
					continue;
				}
				if (target_label != 0 && d->grid_label[idx] != target_label) {
					continue;
				}
				const double wt = (double)d->grid_val[idx] - (double)d->grid_thr[idx];
				if (wt <= 0.0) {
					continue;
				}
				const double px = (double)(gx0 + lx);
				const double py = (double)(gy0 + ly);
				sw0 += wt;
				sx0 += px * wt;
				sy0 += py * wt;
				sxx += px * px * wt;
				syy += py * py * wt;
				sxy += px * py * wt;
			}
		}
		if (sw0 > 0.0) {
			const double mx = sx0 / sw0;
			const double my = sy0 / sw0;
			const double cxx = sxx / sw0 - mx * mx;
			const double cyy = syy / sw0 - my * my;
			const double cxy = sxy / sw0 - mx * my;
			const double tr = cxx + cyy;
			const double disc = sqrt(fmax(0.0, (cxx - cyy) * (cxx - cyy) + 4.0 * cxy * cxy));
			const double lam_min = 0.5 * (tr - disc);
			const double lam_max = 0.5 * (tr + disc);
			const double sig_min = sqrt(fmax(0.0, lam_min));
			const double sig_max = sqrt(fmax(0.0, lam_max));

			if (sig_min > (double)RL_MAX_MINOR_SIGMA) {
				return;
			}
			/* Hollow outlines / rings have low fill inside their moment bounding rectangle. */
			const double est_area = fmax(1.0, 4.0 * fmax(0.75, sig_min) * fmax(0.75, sig_max));
			if ((double)pixels < (double)RL_MIN_FILL_RATIO * est_area && (bw >= 8 || bh >= 8)) {
				return;
			}
		}
	}

	/* Apply descending-skirt centroiding on small/undersampled cores (<= 2 px along either axis);
	 * well-sampled cores (>= 3x3) already have full 2D support above the detection threshold. */
	const bool use_skirt = (forced_bg < 0 && d->skirt_mode != RL_SKIRT_OFF && (bw <= 2 || bh <= 2));

	/* Scale-invariant (~2-sigma) centroid floor for skirted blobs; continuous min_thr otherwise. */
	float lvl;
	if (forced_bg >= 0) {
		lvl = (float)forced_bg + (float)d->params.pixel_threshold;
	} else if (!use_skirt) {
		lvl = (float)min_thr;
	} else {
		const float fl = f32_clamp(RL_SKIRT_FRAC * (float)contrast_low, RL_SKIRT_FLOOR_MIN,
		                           (float)d->params.pixel_threshold);
		lvl = (float)bg_low + fl;
	}

	/* Accumulate core pixel moments. */
	double sw = 0.0, sx = 0.0, sy = 0.0;
	for (int ly = ry0 - gy0; ly <= ry1 - gy0; ly++) {
		const int off = ly * gw;
		for (int lx = rx0 - gx0; lx <= rx1 - gx0; lx++) {
			const int idx = off + lx;
			if (d->grid_mask[idx] == 0) {
				continue;
			}
			if (target_label != 0 && d->grid_label[idx] != target_label) {
				continue;
			}
			const float w = (float)d->grid_val[idx] - lvl;
			if (w > 0.0f) {
				sw += (double)w;
				sx += (double)(gx0 + lx) * (double)w;
				sy += (double)(gy0 + ly) * (double)w;
			}
		}
	}

	/* Safe fallback if lvl exceeded all core pixels (never unweighted mean). */
	if (sw <= 0.0) {
		for (int ly = ry0 - gy0; ly <= ry1 - gy0; ly++) {
			const int off = ly * gw;
			for (int lx = rx0 - gx0; lx <= rx1 - gx0; lx++) {
				const int idx = off + lx;
				if (d->grid_mask[idx] == 0) {
					continue;
				}
				if (target_label != 0 && d->grid_label[idx] != target_label) {
					continue;
				}
				const float w = fmaxf(1.0f, (float)d->grid_val[idx] - (float)d->grid_thr[idx]);
				sw += (double)w;
				sx += (double)(gx0 + lx) * (double)w;
				sy += (double)(gy0 + ly) * (double)w;
			}
		}
	}

	/* Strict sub-threshold descending-skirt inclusion (non-attached small blobs only). */
	bool left_skirt = false;
	bool right_skirt = false;
	if (use_skirt) {
		const int ay0 = (ry0 > 1) ? (ry0 - 1) : 1;
		const int ay1 = (ry1 + 1 < (int)d->height - 1) ? (ry1 + 1) : ((int)d->height - 2);
		const int ax0 = (rx0 > 1) ? (rx0 - 1) : 1;
		const int ax1 = (rx1 + 1 < (int)d->width - 1) ? (rx1 + 1) : ((int)d->width - 2);
		const uint8_t skirt_thr = min_thr;

		for (int y = ay0; y <= ay1; y++) {
			for (int x = ax0; x <= ax1; x++) {
				if (x >= rx0 && x <= rx1 && y >= ry0 && y <= ry1) {
					continue;
				}
				float w = 0.0f;
				if (!skirt_pixel_qualifies(d, data, stride, gx0, gy0, gw, gh, rx0, ry0, bw, bh, x, y,
				                           skirt_thr, lvl, &w)) {
					continue;
				}
				if (d->skirt_mode == RL_SKIRT_GUARDED) {
					const int mx = 2 * rx0 + bw - 1 - x;
					const int my = 2 * ry0 + bh - 1 - y;
					if (skirt_mirror_obstructed(d, data, stride, gx0, gy0, gw, gh, rx0, ry0, bw, bh, mx,
					                            my, skirt_thr)) {
						continue;
					}
				}
				sw += (double)w;
				sx += (double)x * (double)w;
				sy += (double)y * (double)w;
				if (x < rx0) {
					left_skirt = true;
				} else if (x > rx1) {
					right_skirt = true;
				}
			}
		}
	}

	if (sw <= 0.0) {
		return;
	}

	const bool thin_1col = (bw == 1);
	const bool has_2side = left_skirt && right_skirt;
	if (thin_1col) {
		if (d->thin_mode == RL_THIN_WIDE_ONLY) {
			return;
		}
		if (d->thin_mode == RL_THIN_SKIRT_OR_WIDE && !has_2side) {
			return;
		}
	}

	struct rl_cand *c = &d->cands[d->cand_count++];
	c->cx = (float)(sx / sw);
	c->cy = (float)(sy / sw);
	c->bx = (uint16_t)rx0;
	c->by = (uint16_t)ry0;
	c->bw = (uint16_t)bw;
	c->bh = (uint16_t)bh;
	c->pixels = (uint16_t)(pixels > UINT16_MAX ? UINT16_MAX : pixels);
	c->peak = peak;
	c->contrast = (uint8_t)i32_clamp(contrast_low, 0, 255);
	c->brightness = f32_clamp(br_sum / (float)pixels, 0.0f, 1.0f);
	c->thin_1col = thin_1col;
	c->has_2side_skirt = has_2side;
}

/* -------------------------------------------------------------------------
 * Component rasterization & prominence-based steepest-ascent watershed
 * ------------------------------------------------------------------------- */

static void
process_component(struct rl_blob_detector *d,
                  const uint8_t *data,
                  size_t stride,
                  const struct rl_run *runs,
                  const struct rl_comp *comp,
                  int forced_bg)
{
	const int gx0 = (int)comp->x0;
	const int gy0 = (int)comp->y0;
	const int gw = (int)(comp->x1 - comp->x0 + 1u);
	const int gh = (int)(comp->y1 - comp->y0 + 1u);
	const int ncells = gw * gh;

	if (gw <= 0 || gh <= 0 || (uint32_t)gw > RL_SIDE_LIMIT || (uint32_t)gh > RL_SIDE_LIMIT) {
		return;
	}

	memset(d->grid_mask, 0, (size_t)ncells);

	uint32_t nlit = 0;
	for (int32_t ri = (int32_t)comp->run_head; ri >= 0; ri = runs[ri].next_in_comp) {
		const struct rl_run *r = &runs[ri];
		const int ly = (int)r->y - gy0;
		const uint8_t *img_row = data + (size_t)r->y * stride;
		const int row_off = ly * gw;

		for (uint32_t x = r->x0; x <= r->x1; x++) {
			const int lx = (int)x - gx0;
			const int idx = row_off + lx;
			const uint8_t v = img_row[x];
			const uint8_t bg = forced_bg >= 0 ? (uint8_t)forced_bg : effective_bg_at(d, x, r->y);
			const uint8_t thr = lit_thr_from_bg(d, bg);
			d->grid_val[idx] = v;
			d->grid_bg[idx] = bg;
			d->grid_thr[idx] = thr;
			d->grid_mask[idx] = 1;
			nlit++;
		}
	}

	if (nlit < 2u) {
		return;
	}

	/* Reject large flat glare patches and hollow outlines BEFORE watershed can split noise on their rims. */
	if (forced_bg < 0 && (gw >= 8 || gh >= 8) && nlit >= 20u) {
		uint16_t chist[256];
		memset(chist, 0, sizeof(chist));
		uint8_t cmax = 0;
		for (int idx = 0; idx < ncells; idx++) {
			if (d->grid_mask[idx] != 0) {
				uint8_t v = d->grid_val[idx];
				chist[v]++;
				if (v > cmax) {
					cmax = v;
				}
			}
		}
		uint32_t acc = 0;
		uint8_t cmed = 0;
		for (uint32_t v = 0; v < 256u; v++) {
			acc += chist[v];
			if (acc > nlit / 2u) {
				cmed = (uint8_t)v;
				break;
			}
		}
		if (cmax < 250u && (int)cmax - (int)cmed < 24) {
			return;
		}
	}

	/* Small components (<= 2x2) cannot contain two distinct separated peaks. */
	if (!d->enable_split || (gw <= 2 && gh <= 2) || nlit < 4u) {
		measure_region(d, data, stride, gx0, gy0, gw, gh, 0, forced_bg);
		return;
	}

	/* Find strict 8-connected local maxima with plateau grouping (so 255 plateaus = 1 peak). */
	memset(d->grid_vis, 0, (size_t)ncells);
	memset(d->grid_label, 0, (size_t)ncells);

	uint8_t peak_val[RL_MAX_PEAKS + 1u];
	uint8_t peak_bg[RL_MAX_PEAKS + 1u];
	uint32_t peak_count = 0;

	for (int idx = 0; idx < ncells; idx++) {
		if (d->grid_mask[idx] == 0 || d->grid_vis[idx] != 0) {
			continue;
		}
		const uint8_t v = d->grid_val[idx];
		uint32_t qh = 0, qt = 0;
		d->bfs_q[qt++] = (uint16_t)idx;
		d->grid_vis[idx] = 1;
		bool is_max = true;
		uint8_t min_bg = d->grid_bg[idx];

		while (qh < qt) {
			const int cur = (int)d->bfs_q[qh++];
			const int cy = cur / gw;
			const int cx = cur % gw;
			if (d->grid_bg[cur] < min_bg) {
				min_bg = d->grid_bg[cur];
			}
			for (int dy = -1; dy <= 1; dy++) {
				const int ny = cy + dy;
				if (ny < 0 || ny >= gh) {
					continue;
				}
				for (int dx = -1; dx <= 1; dx++) {
					if (dx == 0 && dy == 0) {
						continue;
					}
					const int nx = cx + dx;
					if (nx < 0 || nx >= gw) {
						continue;
					}
					const int nidx = ny * gw + nx;
					if (d->grid_mask[nidx] == 0) {
						continue;
					}
					const uint8_t nv = d->grid_val[nidx];
					if (nv > v) {
						is_max = false;
					} else if (nv == v && d->grid_vis[nidx] == 0) {
						d->grid_vis[nidx] = 1;
						d->bfs_q[qt++] = (uint16_t)nidx;
					}
				}
			}
		}

		if (is_max && (int)v - (int)min_bg >= (int)d->params.blob_required_threshold) {
			if (peak_count < RL_MAX_PEAKS) {
				peak_count++;
				peak_val[peak_count] = v;
				peak_bg[peak_count] = min_bg;
				for (uint32_t k = 0; k < qt; k++) {
					d->grid_label[d->bfs_q[k]] = (uint8_t)peak_count;
				}
			}
		}
	}

	if (peak_count <= 1u) {
		measure_region(d, data, stride, gx0, gy0, gw, gh, 0, forced_bg);
		return;
	}

	/* Counting-sort all lit pixels by intensity descending (O(N + 256)). */
	uint16_t counts[256];
	memset(counts, 0, sizeof(counts));
	for (int idx = 0; idx < ncells; idx++) {
		if (d->grid_mask[idx] != 0) {
			counts[d->grid_val[idx]]++;
		}
	}
	uint16_t offsets[256];
	uint16_t acc = 0;
	for (int v = 255; v >= 0; v--) {
		offsets[v] = acc;
		acc = (uint16_t)(acc + counts[v]);
	}
	for (int idx = 0; idx < ncells; idx++) {
		if (d->grid_mask[idx] != 0) {
			const uint8_t v = d->grid_val[idx];
			d->sort_idx[offsets[v]++] = (uint16_t)idx;
		}
	}

	/* Steepest-ascent flooding from brightest pixel down (zero scan-order bias). */
	uint8_t saddle[RL_MAX_PEAKS + 1u][RL_MAX_PEAKS + 1u];
	memset(saddle, 0, sizeof(saddle));

	static const int d4x[4] = {0, 0, -1, 1};
	static const int d4y[4] = {-1, 1, 0, 0};

	for (uint32_t si = 0; si < nlit; si++) {
		const int idx = (int)d->sort_idx[si];
		const int cy = idx / gw;
		const int cx = idx % gw;
		const uint8_t v = d->grid_val[idx];

		if (d->grid_label[idx] == 0) {
			uint8_t best_lbl = 0;
			int best_nv = -1;
			int best_pk = -1;
			bool exact_tie = false;
			/* Prefer 4-connected steepest ascent; mark exact equal-neighbor ties as neutral ridge (255). */
			for (int k = 0; k < 4; k++) {
				const int nx = cx + d4x[k];
				const int ny = cy + d4y[k];
				if (nx < 0 || nx >= gw || ny < 0 || ny >= gh) {
					continue;
				}
				const int nidx = ny * gw + nx;
				const uint8_t nl = d->grid_label[nidx];
				if (nl == 0 || nl == 255u) {
					continue;
				}
				const int nv = (int)d->grid_val[nidx];
				const int pk = (int)peak_val[nl];
				if (nv > best_nv || (nv == best_nv && pk > best_pk)) {
					best_nv = nv;
					best_pk = pk;
					best_lbl = nl;
					exact_tie = false;
				} else if (nv == best_nv && pk == best_pk && nl != best_lbl) {
					exact_tie = true;
				}
			}
			/* Fallback to 8-connected if needed. */
			if (best_lbl == 0) {
				for (int dy = -1; dy <= 1; dy++) {
					const int ny = cy + dy;
					if (ny < 0 || ny >= gh) {
						continue;
					}
					for (int dx = -1; dx <= 1; dx++) {
						if (dx == 0 && dy == 0) {
							continue;
						}
						const int nx = cx + dx;
						if (nx < 0 || nx >= gw) {
							continue;
						}
						const int nidx = ny * gw + nx;
						const uint8_t nl = d->grid_label[nidx];
						if (nl == 0 || nl == 255u) {
							continue;
						}
						const int nv = (int)d->grid_val[nidx];
						const int pk = (int)peak_val[nl];
						if (nv > best_nv || (nv == best_nv && pk > best_pk)) {
							best_nv = nv;
							best_pk = pk;
							best_lbl = nl;
							exact_tie = false;
						} else if (nv == best_nv && pk == best_pk && nl != best_lbl) {
							exact_tie = true;
						}
					}
				}
			}
			if (exact_tie) {
				/* Record saddle between all 8-connected touching regions around this ridge pixel. */
				uint8_t seen[8];
				uint32_t nseen = 0;
				for (int dy = -1; dy <= 1; dy++) {
					const int ny = cy + dy;
					if (ny < 0 || ny >= gh) {
						continue;
					}
					for (int dx = -1; dx <= 1; dx++) {
						if (dx == 0 && dy == 0) {
							continue;
						}
						const int nx = cx + dx;
						if (nx < 0 || nx >= gw) {
							continue;
						}
						const uint8_t nl = d->grid_label[ny * gw + nx];
						if (nl == 0 || nl == 255u) {
							continue;
						}
						bool dup = false;
						for (uint32_t s = 0; s < nseen; s++) {
							if (seen[s] == nl) {
								dup = true;
								break;
							}
						}
						if (!dup && nseen < 8u) {
							seen[nseen++] = nl;
						}
					}
				}
				for (uint32_t a = 0; a < nseen; a++) {
					for (uint32_t b = a + 1u; b < nseen; b++) {
						if (v > saddle[seen[a]][seen[b]]) {
							saddle[seen[a]][seen[b]] = v;
							saddle[seen[b]][seen[a]] = v;
						}
					}
				}
				d->grid_label[idx] = 255u;
			} else {
				d->grid_label[idx] = best_lbl;
			}
		}

		const uint8_t my_lbl = d->grid_label[idx];
		if (my_lbl == 0 || my_lbl == 255u) {
			continue;
		}
		/* Record highest 4-connected saddle between touching regions. */
		for (int k = 0; k < 4; k++) {
			const int nx = cx + d4x[k];
			const int ny = cy + d4y[k];
			if (nx < 0 || nx >= gw || ny < 0 || ny >= gh) {
				continue;
			}
			const int nidx = ny * gw + nx;
			const uint8_t nl = d->grid_label[nidx];
			if (nl != 0 && nl != 255u && nl != my_lbl) {
				const uint8_t sv = v < d->grid_val[nidx] ? v : d->grid_val[nidx];
				if (sv > saddle[my_lbl][nl]) {
					saddle[my_lbl][nl] = sv;
					saddle[nl][my_lbl] = sv;
				}
			}
		}
	}

	/* Prominence-based region merging (highest saddle first). */
	uint8_t parent[RL_MAX_PEAKS + 1u];
	uint32_t rsize[RL_MAX_PEAKS + 1u];
	for (uint32_t r = 0; r <= peak_count; r++) {
		parent[r] = (uint8_t)r;
		rsize[r] = 0;
	}
	for (int idx = 0; idx < ncells; idx++) {
		if (d->grid_mask[idx] != 0 && d->grid_label[idx] != 0 && d->grid_label[idx] != 255u) {
			rsize[d->grid_label[idx]]++;
		}
	}

	for (;;) {
		uint32_t best_a = 0, best_b = 0;
		uint8_t best_s = 0;
		for (uint32_t a = 1; a <= peak_count; a++) {
			if (parent[a] != a) {
				continue;
			}
			for (uint32_t b = a + 1u; b <= peak_count; b++) {
				if (parent[b] != b) {
					continue;
				}
				const uint8_t s = saddle[a][b];
				if (s == 0) {
					continue;
				}
				const uint32_t low = peak_val[a] <= peak_val[b] ? a : b;
				const int prom = (int)peak_val[low] - (int)s;
				const int span = (int)peak_val[low] - (int)peak_bg[low];
				const bool keep_apart = (prom >= RL_PROM_MIN) && ((float)prom >= RL_PROM_RATIO * (float)span);
				if (!keep_apart && s > best_s) {
					best_s = s;
					best_a = a;
					best_b = b;
				}
			}
		}
		if (best_s == 0) {
			break;
		}
		/* Merge lower peak into higher peak. */
		const uint32_t keep = peak_val[best_a] >= peak_val[best_b] ? best_a : best_b;
		const uint32_t drop = keep == best_a ? best_b : best_a;
		parent[drop] = (uint8_t)keep;
		rsize[keep] += rsize[drop];
		rsize[drop] = 0;
		if (peak_bg[drop] < peak_bg[keep]) {
			peak_bg[keep] = peak_bg[drop];
		}
		for (uint32_t k = 1; k <= peak_count; k++) {
			if (k == keep || parent[k] != k) {
				continue;
			}
			if (saddle[drop][k] > saddle[keep][k]) {
				saddle[keep][k] = saddle[drop][k];
				saddle[k][keep] = saddle[drop][k];
			}
		}
	}

	/* Merge surviving 1-pixel noise spikes into their highest-saddle TOUCHING neighbor only. */
	for (uint32_t r = 1; r <= peak_count; r++) {
		if (parent[r] != r || rsize[r] >= 2u) {
			continue;
		}
		uint32_t best_nbr = 0;
		uint8_t best_s = 0;
		for (uint32_t k = 1; k <= peak_count; k++) {
			if (k == r || parent[k] != k) {
				continue;
			}
			if (saddle[r][k] > best_s) {
				best_s = saddle[r][k];
				best_nbr = k;
			}
		}
		if (best_nbr != 0) {
			parent[r] = (uint8_t)best_nbr;
			rsize[best_nbr] += rsize[r];
			rsize[r] = 0;
		}
	}

	/* Relabel grid pixels to their merged root region. */
	for (uint32_t r = 1; r <= peak_count; r++) {
		uint32_t cur = r;
		while (parent[cur] != cur) {
			cur = parent[cur];
		}
		parent[r] = (uint8_t)cur;
	}
	uint32_t survivors = 0;
	for (uint32_t r = 1; r <= peak_count; r++) {
		if (parent[r] == r && rsize[r] >= 2u) {
			survivors++;
		}
	}
	if (survivors <= 1u) {
		measure_region(d, data, stride, gx0, gy0, gw, gh, 0, forced_bg);
		return;
	}

	for (int idx = 0; idx < ncells; idx++) {
		if (d->grid_mask[idx] != 0 && d->grid_label[idx] != 255u) {
			d->grid_label[idx] = parent[d->grid_label[idx]];
		}
	}

	for (uint32_t r = 1; r <= peak_count; r++) {
		if (parent[r] == r && rsize[r] >= 2u) {
			measure_region(d, data, stride, gx0, gy0, gw, gh, (uint8_t)r, forced_bg);
		}
	}
}

/* -------------------------------------------------------------------------
 * Attached-LED extraction from oversized bright glare surfaces
 * ------------------------------------------------------------------------- */

static void
extract_attached_leds(struct rl_blob_detector *d,
                      const uint8_t *data,
                      size_t stride,
                      const struct rl_comp *comp)
{
	/* Estimate median intensity of the bright surface via strided 256-bin histogram. */
	uint32_t hist[256];
	memset(hist, 0, sizeof(hist));
	uint32_t samples = 0;
	const uint32_t step = comp->pixels > 4096u ? (comp->pixels / 4096u) : 1u;
	uint32_t counter = 0;

	for (int32_t ri = (int32_t)comp->run_head; ri >= 0; ri = d->runs[ri].next_in_comp) {
		const struct rl_run *r = &d->runs[ri];
		const uint8_t *img_row = data + (size_t)r->y * stride;
		for (uint32_t x = r->x0; x <= r->x1; x++) {
			if (counter == 0) {
				hist[img_row[x]]++;
				samples++;
			}
			counter++;
			if (counter >= step) {
				counter = 0;
			}
		}
	}

	if (samples == 0) {
		return;
	}
	uint32_t acc = 0;
	const uint32_t half = samples / 2u;
	uint8_t median = 0;
	for (uint32_t v = 0; v < 256u; v++) {
		acc += hist[v];
		if (acc > half) {
			median = (uint8_t)v;
			break;
		}
	}

	const uint32_t req32 = (uint32_t)median + (uint32_t)d->params.blob_required_threshold;
	if ((uint32_t)comp->peak < req32 || req32 > 255u) {
		return;
	}
	const uint32_t cut32 = (uint32_t)median + (uint32_t)d->params.pixel_threshold;
	if (cut32 >= 255u) {
		return;
	}
	const uint8_t cut = (uint8_t)cut32;

	/* Collect sub-runs > cut across the oversized component's runs. */
	uint32_t srun_count = 0;
	for (int32_t ri = (int32_t)comp->run_head; ri >= 0; ri = d->runs[ri].next_in_comp) {
		const struct rl_run *r = &d->runs[ri];
		if (r->peak <= cut) {
			continue;
		}
		const uint8_t *img_row = data + (size_t)r->y * stride;
		bool in = false;
		uint16_t sx0 = 0;
		uint8_t spk = 0;
		for (uint32_t x = r->x0; x <= r->x1; x++) {
			const uint8_t v = img_row[x];
			if (v > cut) {
				if (!in) {
					in = true;
					sx0 = (uint16_t)x;
					spk = v;
				} else if (v > spk) {
					spk = v;
				}
			} else if (in) {
				if (srun_count < RL_ATTACH_MAX_RUNS) {
					struct rl_run *sr = &d->attach_runs[srun_count];
					sr->y = r->y;
					sr->x0 = sx0;
					sr->x1 = (uint16_t)(x - 1u);
					sr->peak = spk;
					sr->max_excess = (uint8_t)(spk - median);
					sr->min_bg = median;
					sr->max_thr = cut;
					sr->parent = srun_count;
					sr->next_in_comp = -1;
					srun_count++;
				}
				in = false;
			}
		}
		if (in && srun_count < RL_ATTACH_MAX_RUNS) {
			struct rl_run *sr = &d->attach_runs[srun_count];
			sr->y = r->y;
			sr->x0 = sx0;
			sr->x1 = r->x1;
			sr->peak = spk;
			sr->max_excess = (uint8_t)(spk - median);
			sr->min_bg = median;
			sr->max_thr = cut;
			sr->parent = srun_count;
			sr->next_in_comp = -1;
			srun_count++;
		}
	}

	if (srun_count == 0) {
		return;
	}

	/* 4-connected union among sub-runs (runs are collected in non-increasing y order). */
	for (uint32_t i = 0; i < srun_count; i++) {
		const struct rl_run *a = &d->attach_runs[i];
		for (uint32_t j = i + 1u; j < srun_count; j++) {
			const struct rl_run *b = &d->attach_runs[j];
			const int dy = (int)a->y - (int)b->y;
			if (dy > 1) {
				break;
			}
			if (dy == 1 || dy == -1) {
				if (a->x0 <= b->x1 && b->x0 <= a->x1) {
					uf_union(d->attach_runs, i, j);
				}
			}
		}
	}

	for (uint32_t i = 0; i < srun_count; i++) {
		d->attach_root_to_comp[i] = -1;
	}
	uint32_t scomp_count = 0;
	for (uint32_t i = 0; i < srun_count; i++) {
		const uint32_t root = uf_find(d->attach_runs, i);
		int32_t cid = d->attach_root_to_comp[root];
		if (cid < 0) {
			if (scomp_count >= RL_ATTACH_MAX_RUNS) {
				continue;
			}
			cid = (int32_t)scomp_count++;
			d->attach_root_to_comp[root] = cid;
			struct rl_comp *c = &d->attach_comps[cid];
			c->x0 = d->attach_runs[i].x0;
			c->y0 = d->attach_runs[i].y;
			c->x1 = d->attach_runs[i].x1;
			c->y1 = d->attach_runs[i].y;
			c->pixels = (uint32_t)(d->attach_runs[i].x1 - d->attach_runs[i].x0 + 1u);
			c->run_head = i;
			c->peak = d->attach_runs[i].peak;
			c->max_excess = d->attach_runs[i].max_excess;
			c->min_bg = median;
			d->attach_runs[i].next_in_comp = -1;
		} else {
			struct rl_comp *c = &d->attach_comps[cid];
			const struct rl_run *r = &d->attach_runs[i];
			if (r->x0 < c->x0) {
				c->x0 = r->x0;
			}
			if (r->x1 > c->x1) {
				c->x1 = r->x1;
			}
			if (r->y < c->y0) {
				c->y0 = r->y;
			}
			if (r->y > c->y1) {
				c->y1 = r->y;
			}
			c->pixels += (uint32_t)(r->x1 - r->x0 + 1u);
			if (r->peak > c->peak) {
				c->peak = r->peak;
			}
			if (r->max_excess > c->max_excess) {
				c->max_excess = r->max_excess;
			}
			d->attach_runs[i].next_in_comp = (int32_t)c->run_head;
			c->run_head = i;
		}
	}

	for (uint32_t i = 0; i < scomp_count; i++) {
		const struct rl_comp *sc = &d->attach_comps[i];
		const uint32_t bw = (uint32_t)(sc->x1 - sc->x0 + 1u);
		const uint32_t bh = (uint32_t)(sc->y1 - sc->y0 + 1u);
		if (bw <= d->max_side && bh <= d->max_side && sc->max_excess >= d->params.blob_required_threshold) {
			process_component(d, data, stride, d->attach_runs, sc, (int)median);
		}
	}
}

/* -------------------------------------------------------------------------
 * Candidate capping, exact bottom-edge delivery sort, and temporal matching
 * ------------------------------------------------------------------------- */

static int
cmp_cand_contrast_desc(const void *pa, const void *pb)
{
	const struct rl_cand *a = (const struct rl_cand *)pa;
	const struct rl_cand *b = (const struct rl_cand *)pb;
	if (a->contrast != b->contrast) {
		return a->contrast > b->contrast ? -1 : 1;
	}
	if (a->peak != b->peak) {
		return a->peak > b->peak ? -1 : 1;
	}
	const int aend = (int)a->by + (int)a->bh;
	const int bend = (int)b->by + (int)b->bh;
	if (aend != bend) {
		return aend < bend ? -1 : 1;
	}
	return (int)a->bx - (int)b->bx;
}

/* Match original delivery order: bottom edge (by + bh) ascending, tie-break bx ascending, then by. */
static int
cmp_cand_delivery(const void *pa, const void *pb)
{
	const struct rl_cand *a = (const struct rl_cand *)pa;
	const struct rl_cand *b = (const struct rl_cand *)pb;
	const int aend = (int)a->by + (int)a->bh;
	const int bend = (int)b->by + (int)b->bh;
	if (aend != bend) {
		return aend < bend ? -1 : 1;
	}
	if (a->bx != b->bx) {
		return a->bx < b->bx ? -1 : 1;
	}
	if (a->by != b->by) {
		return a->by < b->by ? -1 : 1;
	}
	if (a->cx != b->cx) {
		return a->cx < b->cx ? -1 : 1;
	}
	return a->cy < b->cy ? -1 : (a->cy > b->cy ? 1 : 0);
}

static void
match_pass(const struct rl_track *prev,
           const float *pred_x,
           const float *pred_y,
           uint32_t np,
           const struct rl_cand *cands,
           uint32_t nc,
           bool *prev_used,
           int32_t *cand_match,
           float gate_base,
           float gate_vel_scale,
           float max_dist,
           bool use_ratio)
{
	/* O(np * nc) bounded by 250 * 250 = 62,500 ops max. */
	int32_t best_p_for_c[XRT_CONSTELLATION_MAX_BLOBS_PER_FRAME];
	float best_d2_c[XRT_CONSTELLATION_MAX_BLOBS_PER_FRAME];
	float sec_d2_c[XRT_CONSTELLATION_MAX_BLOBS_PER_FRAME];

	int32_t best_c_for_p[XRT_CONSTELLATION_MAX_BLOBS_PER_FRAME];
	float best_d2_p[XRT_CONSTELLATION_MAX_BLOBS_PER_FRAME];
	float sec_d2_p[XRT_CONSTELLATION_MAX_BLOBS_PER_FRAME];

	for (uint32_t c = 0; c < nc; c++) {
		best_p_for_c[c] = -1;
		best_d2_c[c] = 1e30f;
		sec_d2_c[c] = 1e30f;
	}
	for (uint32_t p = 0; p < np; p++) {
		best_c_for_p[p] = -1;
		best_d2_p[p] = 1e30f;
		sec_d2_p[p] = 1e30f;
	}

	const bool unlimited = (max_dist <= 0.0f);

	for (uint32_t p = 0; p < np; p++) {
		if (prev_used[p]) {
			continue;
		}
		float gate = gate_base;
		if (gate_vel_scale > 0.0f && prev[p].has_vel) {
			const float spd = hypotf(pred_x[p] - prev[p].x, pred_y[p] - prev[p].y);
			gate += gate_vel_scale * spd;
		}
		if (!unlimited && gate > max_dist) {
			gate = max_dist;
		}
		const float gate2 = gate > 0.0f ? gate * gate : 1e30f;

		for (uint32_t c = 0; c < nc; c++) {
			if (cand_match[c] >= 0) {
				continue;
			}
			const float dx = cands[c].cx - pred_x[p];
			const float dy = cands[c].cy - pred_y[p];
			const float d2 = dx * dx + dy * dy;
			if (d2 > gate2) {
				continue;
			}
			if (d2 < best_d2_p[p]) {
				sec_d2_p[p] = best_d2_p[p];
				best_d2_p[p] = d2;
				best_c_for_p[p] = (int32_t)c;
			} else if (d2 < sec_d2_p[p]) {
				sec_d2_p[p] = d2;
			}

			if (d2 < best_d2_c[c]) {
				sec_d2_c[c] = best_d2_c[c];
				best_d2_c[c] = d2;
				best_p_for_c[c] = (int32_t)p;
			} else if (d2 < sec_d2_c[c]) {
				sec_d2_c[c] = d2;
			}
		}
	}

	/* Accept mutual nearest neighbors passing ratio test. */
	for (uint32_t c = 0; c < nc; c++) {
		const int32_t p = best_p_for_c[c];
		if (p < 0 || best_c_for_p[p] != (int32_t)c) {
			continue;
		}
		if (use_ratio) {
			if (best_d2_c[c] * RL_MATCH_RATIO_SQ > sec_d2_c[c]) {
				continue;
			}
			if (best_d2_p[p] * RL_MATCH_RATIO_SQ > sec_d2_p[p]) {
				continue;
			}
		}
		cand_match[c] = p;
		prev_used[p] = true;
	}
}

static void
track_and_emit(struct rl_blob_detector *d, struct xrt_frame *frame)
{
	uint32_t nc = d->cand_count;
	if (nc > XRT_CONSTELLATION_MAX_BLOBS_PER_FRAME) {
		qsort(d->cands, nc, sizeof(struct rl_cand), cmp_cand_contrast_desc);
		nc = XRT_CONSTELLATION_MAX_BLOBS_PER_FRAME;
	}
	if (nc > 1u) {
		qsort(d->cands, nc, sizeof(struct rl_cand), cmp_cand_delivery);
	}

	const int64_t ts_ns = frame->timestamp;
	float dt = 0.0f;
	if (d->prev_count > 0 && d->prev_ts_ns > 0 && ts_ns > d->prev_ts_ns) {
		dt = (float)(ts_ns - d->prev_ts_ns) * 1e-9f;
	}
	const bool valid_dt = (dt >= 0.001f && dt <= 0.1f);
	const float dt_pred = valid_dt ? dt : 0.0f;

	float pred_x[XRT_CONSTELLATION_MAX_BLOBS_PER_FRAME];
	float pred_y[XRT_CONSTELLATION_MAX_BLOBS_PER_FRAME];
	bool prev_used[XRT_CONSTELLATION_MAX_BLOBS_PER_FRAME];
	int32_t cand_match[XRT_CONSTELLATION_MAX_BLOBS_PER_FRAME];

	const uint32_t np = d->prev_count;
	for (uint32_t p = 0; p < np; p++) {
		prev_used[p] = false;
		if (valid_dt && d->prev[p].has_vel) {
			pred_x[p] = d->prev[p].x + d->prev[p].vx * dt_pred;
			pred_y[p] = d->prev[p].y + d->prev[p].vy * dt_pred;
		} else {
			pred_x[p] = d->prev[p].x;
			pred_y[p] = d->prev[p].y;
		}
	}
	for (uint32_t c = 0; c < nc; c++) {
		cand_match[c] = -1;
	}

	const float max_dist = d->params.max_match_dist;
	if (np > 0 && nc > 0) {
		/* Pass 1: tight predicted gate with ratio test. */
		match_pass(d->prev, pred_x, pred_y, np, d->cands, nc, prev_used, cand_match, 12.0f, 0.5f, max_dist,
		           true);
		/* Pass 2: wider gate up to max_match_dist (or unlimited if <= 0) against previous positions. */
		float raw_x[XRT_CONSTELLATION_MAX_BLOBS_PER_FRAME];
		float raw_y[XRT_CONSTELLATION_MAX_BLOBS_PER_FRAME];
		for (uint32_t p = 0; p < np; p++) {
			raw_x[p] = d->prev[p].x;
			raw_y[p] = d->prev[p].y;
		}
		const float wide_gate = max_dist > 0.0f ? max_dist : 1e9f;
		match_pass(d->prev, raw_x, raw_y, np, d->cands, nc, prev_used, cand_match, wide_gate, 0.0f, max_dist,
		           true);
		/* Pass 3: final unambiguous mutual nearest-neighbor sweep without ratio constraint for isolated moves. */
		match_pass(d->prev, raw_x, raw_y, np, d->cands, nc, prev_used, cand_match, wide_gate, 0.0f, max_dist,
		           false);
	}

	struct rl_track next_prev[XRT_CONSTELLATION_MAX_BLOBS_PER_FRAME];
	d->frame_seq++;

	os_mutex_lock(&d->label_lock);
	for (uint32_t c = 0; c < nc; c++) {
		const struct rl_cand *cd = &d->cands[c];
		const int32_t mp = cand_match[c];

		uint32_t bid;
		float vx = 0.0f, vy = 0.0f;
		bool has_vel = false;
		if (mp >= 0) {
			const struct rl_track *pt = &d->prev[mp];
			bid = pt->id;
			if (valid_dt) {
				const float ivx = f32_clamp((cd->cx - pt->x) / dt, -RL_MAX_VEL_PX_S, RL_MAX_VEL_PX_S);
				const float ivy = f32_clamp((cd->cy - pt->y) / dt, -RL_MAX_VEL_PX_S, RL_MAX_VEL_PX_S);
				if (pt->has_vel) {
					vx = pt->vx + RL_VEL_ALPHA * (ivx - pt->vx);
					vy = pt->vy + RL_VEL_ALPHA * (ivy - pt->vy);
				} else {
					vx = ivx;
					vy = ivy;
				}
				has_vel = true;
			}
		} else {
			bid = d->next_blob_id++;
			if (bid == 0) {
				bid = d->next_blob_id++;
			}
		}

		next_prev[c].id = bid;
		next_prev[c].x = cd->cx;
		next_prev[c].y = cd->cy;
		next_prev[c].vx = vx;
		next_prev[c].vy = vy;
		next_prev[c].has_vel = has_vel;

		t_constellation_device_id_t dev_id = XRT_CONSTELLATION_INVALID_DEVICE_ID;
		t_constellation_led_id_it led_id = XRT_CONSTELLATION_INVALID_LED_ID;
		if (mp >= 0) {
			struct rl_label_entry *le = labels_find_locked(d, bid);
			if (le != NULL) {
				dev_id = le->device_id;
				led_id = le->led_id;
				le->last_frame = d->frame_seq;
			}
		}

		float ux = cd->cx, uy = cd->cy;
		float hx = cd->cx, hy = cd->cy, hz = 1.0f;
		if (d->has_valid_cam) {
			if (d->cam.model == T_DISTORTION_PINHOLE) {
				ux = cd->cx;
				uy = cd->cy;
				hx = (ux - d->cam.cx) / d->cam.fx;
				hy = (uy - d->cam.cy) / d->cam.fy;
				hz = 1.0f;
			} else {
				/* t_camera_models_undistort returns normalized pinhole ray (x/z, y/z) for CV1/RT8/KB4. */
				t_camera_models_undistort(&d->cam, cd->cx, cd->cy, &hx, &hy);
				hz = 1.0f;
				ux = hx * d->cam.fx + d->cam.cx;
				uy = hy * d->cam.fy + d->cam.cy;
			}
		}

		struct t_blob *b = &d->out_blobs[c];
		b->blob_id = bid;
		b->matched_device_id = dev_id;
		b->matched_device_led_id = led_id;
		b->center_distorted.x = cd->cx;
		b->center_distorted.y = cd->cy;
		b->center_undistorted.x = ux;
		b->center_undistorted.y = uy;
		b->center_homogenized.x = hx;
		b->center_homogenized.y = hy;
		b->center_homogenized.z = hz;
		b->motion_vector.x = vx;
		b->motion_vector.y = vy;
		b->bounding_box.offset.w = (int32_t)cd->bx;
		b->bounding_box.offset.h = (int32_t)cd->by;
		b->bounding_box.extent.w = (int32_t)cd->bw;
		b->bounding_box.extent.h = (int32_t)(cd->bh + 1u);
		b->size.x = (float)cd->bw;
		b->size.y = (float)(cd->bh + 1u);
		b->brightness = cd->brightness;
	}

	/* Drop labels for blob IDs no longer present in the current frame. */
	labels_prune_stale_locked(d, d->frame_seq);
	os_mutex_unlock(&d->label_lock);

	if (nc > 0) {
		memcpy(d->prev, next_prev, nc * sizeof(struct rl_track));
	}
	d->prev_count = nc;
	d->prev_ts_ns = ts_ns;

	struct t_blob_observation obs = {
	    .source = &d->blobwatch,
	    .id = d->obs_id++,
	    .sequence_id = frame->source_sequence,
	    .timestamp_ns = ts_ns,
	    .blobs = d->out_blobs,
	    .num_blobs = nc,
	};
	t_blob_sink_push_blobs(d->out_sink, &obs);
}

/* -------------------------------------------------------------------------
 * Frame sink & blobwatch interface callbacks
 * ------------------------------------------------------------------------- */

static void
rl_push_frame(struct xrt_frame_sink *xfs, struct xrt_frame *frame)
{
	struct rl_blob_detector *d = container_of(xfs, struct rl_blob_detector, frame_sink);

	if (!frame_is_valid(frame)) {
		return;
	}
	if (!ensure_frame_buffers(d, frame->width, frame->height)) {
		return;
	}

	compute_tile_background(d, frame->data, frame->stride);

	uint32_t run_count = 0;
	uint32_t comp_count = 0;
	d->cand_count = 0;

	if (!segment_frame(d, frame->data, frame->stride, &run_count, &comp_count)) {
		/* Extreme glare flood: emit empty observation while preserving prev tracks & labels. */
		struct t_blob_observation empty = {
		    .source = &d->blobwatch,
		    .id = d->obs_id++,
		    .sequence_id = frame->source_sequence,
		    .timestamp_ns = frame->timestamp,
		    .blobs = d->out_blobs,
		    .num_blobs = 0,
		};
		t_blob_sink_push_blobs(d->out_sink, &empty);
		return;
	}

	for (uint32_t i = 0; i < comp_count; i++) {
		const struct rl_comp *c = &d->comps[i];
		const uint32_t bw = (uint32_t)(c->x1 - c->x0 + 1u);
		const uint32_t bh = (uint32_t)(c->y1 - c->y0 + 1u);
		if (bw <= d->max_side && bh <= d->max_side) {
			if (c->max_excess >= d->params.blob_required_threshold) {
				process_component(d, frame->data, frame->stride, d->runs, c, -1);
			}
		} else {
			extract_attached_leds(d, frame->data, frame->stride, c);
		}
	}

	track_and_emit(d, frame);
}

static void
rl_mark_blob_device(struct t_blobwatch *tbw,
                    const struct t_blob_observation *tbo,
                    t_constellation_device_id_t device_id)
{
	if (tbw == NULL || tbo == NULL || tbo->blobs == NULL) {
		return;
	}
	struct rl_blob_detector *d = container_of(tbw, struct rl_blob_detector, blobwatch);

	os_mutex_lock(&d->label_lock);
	/* Clear prior marks for this device before applying the observation's current labels. */
	for (uint32_t i = 0; i < RL_LABEL_CAP; i++) {
		if (d->labels[i].state == 1 && d->labels[i].device_id == device_id) {
			d->labels[i].state = 2;
		}
	}
	for (uint32_t i = 0; i < tbo->num_blobs; i++) {
		const struct t_blob *b = &tbo->blobs[i];
		if (b->matched_device_id == device_id && b->matched_device_led_id != XRT_CONSTELLATION_INVALID_LED_ID) {
			labels_upsert_locked(d, b->blob_id, device_id, b->matched_device_led_id, d->frame_seq);
		}
	}
	os_mutex_unlock(&d->label_lock);
}

static void
rl_free_detector(struct rl_blob_detector *d)
{
	os_mutex_destroy(&d->label_lock);
	free(d->tile_bg);
	free(d->runs);
	free(d->comps);
	free(d->root_to_comp);
	free(d->row_run_start);
	free(d->row_run_end);
	free(d->attach_runs);
	free(d->attach_comps);
	free(d->attach_root_to_comp);
	free(d);
}

static void
rl_blobwatch_destroy(struct t_blobwatch *tbw)
{
	if (tbw == NULL) {
		return;
	}
	struct rl_blob_detector *d = container_of(tbw, struct rl_blob_detector, blobwatch);
	if (!d->in_xfctx) {
		rl_free_detector(d);
	}
}

static void
rl_node_break_apart(struct xrt_frame_node *node)
{
	(void)node;
}

static void
rl_node_destroy(struct xrt_frame_node *node)
{
	struct rl_blob_detector *d = container_of(node, struct rl_blob_detector, node);
	rl_free_detector(d);
}

int
rl_blob_detector_create(const struct t_rift_blobwatch_params *params,
                        struct xrt_frame_context *xfctx,
                        struct t_blob_sink *blob_sink,
                        struct xrt_frame_sink **out_frame_sink,
                        struct t_blobwatch **out_blobwatch)
{
	if (params == NULL || blob_sink == NULL || out_frame_sink == NULL || out_blobwatch == NULL) {
		return -1;
	}

	struct rl_blob_detector *d = U_TYPED_CALLOC(struct rl_blob_detector);
	if (d == NULL) {
		return -1;
	}

	if (os_mutex_init(&d->label_lock) != 0) {
		free(d);
		return -1;
	}

	d->runs = (struct rl_run *)malloc(RL_MAX_RUNS * sizeof(struct rl_run));
	d->comps = (struct rl_comp *)malloc(RL_MAX_COMPS * sizeof(struct rl_comp));
	d->root_to_comp = (int32_t *)malloc(RL_MAX_RUNS * sizeof(int32_t));
	d->attach_runs = (struct rl_run *)malloc(RL_ATTACH_MAX_RUNS * sizeof(struct rl_run));
	d->attach_comps = (struct rl_comp *)malloc(RL_ATTACH_MAX_RUNS * sizeof(struct rl_comp));
	d->attach_root_to_comp = (int32_t *)malloc(RL_ATTACH_MAX_RUNS * sizeof(int32_t));
	if (d->runs == NULL || d->comps == NULL || d->root_to_comp == NULL || d->attach_runs == NULL ||
	    d->attach_comps == NULL || d->attach_root_to_comp == NULL) {
		rl_free_detector(d);
		return -1;
	}

	d->out_sink = blob_sink;
	d->params = *params;
	t_camera_model_params_from_t_camera_calibration(&params->camera_calibration, &d->cam);
	d->has_valid_cam = (d->cam.fx != 0.0f && d->cam.fy != 0.0f);

	uint16_t max_side = params->max_blob_width > 0 ? params->max_blob_width : RIFT_BLOBWATCH_DEFAULT_MAX_BLOB_WIDTH;
	if (max_side < 2u) {
		max_side = 2u;
	} else if (max_side > RL_SIDE_LIMIT) {
		max_side = RL_SIDE_LIMIT;
	}
	d->max_side = max_side;

	d->bg_deadzone = RL_DEFAULT_BG_DEADZONE;
	d->skirt_mode = RL_SKIRT_GUARDED;
	d->thin_mode = RL_THIN_SKIRT_OR_WIDE;
	d->enable_split = true;

	d->next_blob_id = 1u;
	d->frame_sink.push_frame = rl_push_frame;
	d->blobwatch.mark_blob_device = rl_mark_blob_device;
	d->blobwatch.destroy = rl_blobwatch_destroy;
	d->node.break_apart = rl_node_break_apart;
	d->node.destroy = rl_node_destroy;

	if (xfctx != NULL) {
		xrt_frame_context_add(xfctx, &d->node);
		d->in_xfctx = true;
	}

	*out_frame_sink = &d->frame_sink;
	*out_blobwatch = &d->blobwatch;
	return 0;
}
