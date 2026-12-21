// Copyright 2026, Aditya Mehra
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  The boundary drawn in the headset (the Rift tab's Boundary card): a line traced on the floor with a Touch
 *         controller turned into SteamVR's room, its walls and its play area.
 * @ingroup aux_util
 *
 * Points are on the floor of SteamVR's standing space (x, z in metres). The walls stand exactly where the line was
 * traced; the standing origin is not moved (the world does not shift), so the play area SteamVR hands games is the
 * largest rectangle inside the boundary centred on the origin, as SteamVR keeps it.
 */

#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

namespace rl::boundary {

struct P
{
	float x = 0.0f;
	float z = 0.0f;
};

//! Points kept at least this far apart while tracing.
constexpr float kMinStep = 0.05f;
//! A traced line is straightened where it wanders less than this (a hand wobbles by a few centimetres).
constexpr float kSimplify = 0.05f;
//! The room must cover at least this (square metres); a play area smaller than kSmallSide on a side is allowed (an L-
//! shaped room around its corner) but reported.
constexpr float kMinArea = 1.5f;
constexpr float kSmallSide = 1.0f;
//! The walls' height, as SteamVR's Room Setup draws them.
constexpr float kWallHeight = 2.43f;
//! Stationary: a square of this half side around where the user stands.
constexpr float kStationaryHalf = 0.75f;

inline float
dist(P a, P b)
{
	return std::hypot(a.x - b.x, a.z - b.z);
}

//! The points of a line being traced, at least kMinStep apart.
struct Trace
{
	std::vector<P> pts;

	void
	add(P p)
	{
		if (pts.empty() || dist(pts.back(), p) >= kMinStep) {
			pts.push_back(p);
		}
	}
};

inline float
seg_dist(P p, P a, P b)
{
	const float dx = b.x - a.x;
	const float dz = b.z - a.z;
	const float len2 = dx * dx + dz * dz;
	float t = len2 > 0.0f ? ((p.x - a.x) * dx + (p.z - a.z) * dz) / len2 : 0.0f;
	t = std::clamp(t, 0.0f, 1.0f);
	return dist(p, P{a.x + t * dx, a.z + t * dz});
}

//! Douglas-Peucker on an open line: the points that keep it within @p tol.
inline void
simplify(const std::vector<P> &in, size_t first, size_t last, float tol, std::vector<bool> &keep)
{
	if (last <= first + 1) {
		return;
	}
	float worst = 0.0f;
	size_t at = first;
	for (size_t i = first + 1; i < last; i++) {
		const float d = seg_dist(in[i], in[first], in[last]);
		if (d > worst) {
			worst = d;
			at = i;
		}
	}
	if (worst > tol) {
		keep[at] = true;
		simplify(in, first, at, tol, keep);
		simplify(in, at, last, tol, keep);
	}
}

inline float
area(const std::vector<P> &poly)
{
	float a = 0.0f;
	for (size_t i = 0; i < poly.size(); i++) {
		const P &p = poly[i];
		const P &q = poly[(i + 1) % poly.size()];
		a += p.x * q.z - q.x * p.z;
	}
	return 0.5f * a;
}

inline bool
segments_cross(P a, P b, P c, P d)
{
	auto side = [](P p, P q, P r) { return (q.x - p.x) * (r.z - p.z) - (q.z - p.z) * (r.x - p.x); };
	const float d1 = side(c, d, a);
	const float d2 = side(c, d, b);
	const float d3 = side(a, b, c);
	const float d4 = side(a, b, d);
	return ((d1 > 0) != (d2 > 0)) && ((d3 > 0) != (d4 > 0));
}

//! Whether any two edges of the closed @p poly that do not share a corner cross.
inline bool
self_crossing(const std::vector<P> &poly)
{
	const size_t n = poly.size();
	for (size_t i = 0; i < n; i++) {
		for (size_t j = i + 2; j < n; j++) {
			if (i == 0 && j == n - 1) {
				continue;
			}
			if (segments_cross(poly[i], poly[(i + 1) % n], poly[j], poly[(j + 1) % n])) {
				return true;
			}
		}
	}
	return false;
}

inline bool
inside(const std::vector<P> &poly, P p)
{
	bool in = false;
	for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
		const P &a = poly[i];
		const P &b = poly[j];
		if (((a.z > p.z) != (b.z > p.z)) && (p.x < (b.x - a.x) * (p.z - a.z) / (b.z - a.z) + a.x)) {
			in = !in;
		}
	}
	return in;
}

//! Whether the rectangle of half sizes @p hx, @p hz around the origin lies inside @p poly.
inline bool
rect_inside(const std::vector<P> &poly, float hx, float hz)
{
	const P c[4] = {{-hx, -hz}, {hx, -hz}, {hx, hz}, {-hx, hz}};
	for (const P &p : c) {
		if (!inside(poly, p)) {
			return false;
		}
	}
	for (size_t i = 0; i < poly.size(); i++) {
		const P &a = poly[i];
		const P &b = poly[(i + 1) % poly.size()];
		for (int k = 0; k < 4; k++) {
			if (segments_cross(a, b, c[k], c[(k + 1) % 4])) {
				return false;
			}
		}
		// A corner of the room poking into the rectangle.
		if (std::fabs(a.x) < hx && std::fabs(a.z) < hz) {
			return false;
		}
	}
	return true;
}

//! The largest rectangle around the origin inside @p poly: its full sizes (0, 0 when the origin is outside).
inline P
play_area(const std::vector<P> &poly)
{
	P best{0.0f, 0.0f};
	if (poly.size() < 3 || !inside(poly, P{0.0f, 0.0f})) {
		return best;
	}
	float best_area = 0.0f;
	// Shapes from 1:6 to 6:1; for each, the largest that fits.
	for (int i = 0; i <= 40; i++) {
		const float ratio = std::exp(std::log(6.0f) * (static_cast<float>(i) / 20.0f - 1.0f));
		float lo = 0.0f;
		float hi = 20.0f;
		for (int step = 0; step < 30; step++) {
			const float mid = 0.5f * (lo + hi);
			if (rect_inside(poly, mid * ratio, mid)) {
				lo = mid;
			} else {
				hi = mid;
			}
		}
		const float a = 4.0f * lo * ratio * lo;
		if (a > best_area) {
			best_area = a;
			best = P{2.0f * lo * ratio, 2.0f * lo};
		}
	}
	return best;
}

struct Wall
{
	//! The four corners (x, y, z), bottom left, top left, top right, bottom right, as SteamVR's HmdQuad_t.
	float v[4][3];
};

struct Result
{
	bool ok = false;
	//! Why not: "too-small", "crossing", "origin-outside" (the room is not around where the world's centre is).
	//! "small-play-area" with ok: the room is used, its play area round the centre is under kSmallSide on a side.
	const char *why = "too-small";
	std::vector<P> poly;
	std::vector<Wall> walls;
	float play_x = 0.0f;
	float play_z = 0.0f;
};

inline std::vector<Wall>
walls_of(const std::vector<P> &poly)
{
	std::vector<Wall> out;
	for (size_t i = 0; i < poly.size(); i++) {
		const P &a = poly[i];
		const P &b = poly[(i + 1) % poly.size()];
		out.push_back(Wall{{{a.x, 0.0f, a.z}, {a.x, kWallHeight, a.z}, {b.x, kWallHeight, b.z}, {b.x, 0.0f, b.z}}});
	}
	return out;
}

inline bool
segment_cross_point(P a, P b, P c, P d, P &out)
{
	const float rx = b.x - a.x, rz = b.z - a.z, sx = d.x - c.x, sz = d.z - c.z;
	const float den = rx * sz - rz * sx;
	if (std::fabs(den) < 1e-9f) {
		return false;
	}
	const float t = ((c.x - a.x) * sz - (c.z - a.z) * sx) / den;
	const float u = ((c.x - a.x) * rz - (c.z - a.z) * rx) / den;
	if (t <= 0.0f || t >= 1.0f || u <= 0.0f || u >= 1.0f) {
		return false;
	}
	out = P{a.x + t * rx, a.z + t * rz};
	return true;
}

/*!
 * The loop a hand-traced line makes: a line traced around a room ends past its start, or crosses its own beginning, as
 * Guardian's does when you close it by hand. Closed back to its start, the line's largest loop where it meets itself
 * is the room; a line that never meets itself is closed from its end to its start.
 */
inline std::vector<P>
closed_loop(const std::vector<P> &traced)
{
	std::vector<P> pts = traced;
	pts.push_back(traced.front());
	std::vector<P> best;
	float best_area = 0.0f;
	const size_t n = pts.size();
	for (size_t i = 0; i + 1 < n; i++) {
		for (size_t j = i + 2; j + 1 < n; j++) {
			if (i == 0 && j + 2 == n) {
				continue; // the closing segment meets the first one at the start point
			}
			P x;
			if (!segment_cross_point(pts[i], pts[i + 1], pts[j], pts[j + 1], x)) {
				continue;
			}
			std::vector<P> loop{x};
			loop.insert(loop.end(), pts.begin() + static_cast<long>(i) + 1, pts.begin() + static_cast<long>(j) + 1);
			const float a = std::fabs(area(loop));
			if (a > best_area) {
				best_area = a;
				best = loop;
			}
		}
	}
	if (best.empty()) {
		return traced;
	}
	return best;
}

/*!
 * A pointed line wobbles (at 2-3 m, one degree of the hand or the tracking is 5 cm on the floor) and crosses itself in
 * small loops: each loop cut out where its line crosses, if it is small beside the whole (under a quarter of it), so
 * only the room's own outline is left. Repeated until nothing small crosses.
 */
inline std::vector<P>
untangle(std::vector<P> poly)
{
	for (int round = 0; round < 200; round++) {
		const size_t n = poly.size();
		if (n < 4) {
			break;
		}
		const float whole = std::fabs(area(poly));
		bool cut = false;
		for (size_t i = 0; i < n && !cut; i++) {
			for (size_t j = i + 2; j < n && !cut; j++) {
				if (i == 0 && j == n - 1) {
					continue;
				}
				P x;
				if (!segment_cross_point(poly[i], poly[(i + 1) % n], poly[j], poly[(j + 1) % n], x)) {
					continue;
				}
				std::vector<P> inner{x};
				inner.insert(inner.end(), poly.begin() + static_cast<long>(i) + 1,
				             poly.begin() + static_cast<long>(j) + 1);
				std::vector<P> outer(poly.begin(), poly.begin() + static_cast<long>(i) + 1);
				outer.push_back(x);
				outer.insert(outer.end(), poly.begin() + static_cast<long>(j) + 1, poly.end());
				// The smaller side is the wobble's loop; cut it out when it is small beside the whole.
				const float ai = std::fabs(area(inner)), ao = std::fabs(area(outer));
				if (std::min(ai, ao) < 0.25f * whole) {
					poly = ai < ao ? outer : inner;
					cut = true;
				}
			}
		}
		if (!cut) {
			break;
		}
	}
	return poly;
}

//! The room from a traced line: closed, straightened, checked; its walls and play area.
inline Result
from_trace(const std::vector<P> &traced_line)
{
	Result r;
	if (traced_line.size() < 4) {
		return r;
	}
	const std::vector<P> traced = untangle(closed_loop(traced_line));
	if (traced.size() < 4) {
		return r;
	}
	std::vector<bool> keep(traced.size(), false);
	keep.front() = true;
	keep.back() = true;
	simplify(traced, 0, traced.size() - 1, kSimplify, keep);
	for (size_t i = 0; i < traced.size(); i++) {
		if (keep[i]) {
			r.poly.push_back(traced[i]);
		}
	}
	// Closed by the line from the last point back to the first; a last point on top of the first is dropped.
	if (r.poly.size() > 3 && dist(r.poly.front(), r.poly.back()) < 2.0f * kMinStep) {
		r.poly.pop_back();
	}
	if (r.poly.size() >= 3 && self_crossing(r.poly)) {
		r.why = "crossing";
		return r;
	}
	if (r.poly.size() < 3 || std::fabs(area(r.poly)) < kMinArea) {
		r.why = "too-small";
		return r;
	}
	const P pa = play_area(r.poly);
	if (pa.x <= 0.0f || pa.z <= 0.0f) {
		r.why = "origin-outside";
		return r;
	}
	r.play_x = pa.x;
	r.play_z = pa.z;
	r.walls = walls_of(r.poly);
	r.ok = true;
	r.why = pa.x < kSmallSide || pa.z < kSmallSide ? "small-play-area" : "";
	return r;
}

//! Stationary: a square around @p at (where the user stands); its play area as far as it reaches round the origin.
inline Result
stationary(P at)
{
	Result r;
	const float h = kStationaryHalf;
	r.poly = {{at.x - h, at.z - h}, {at.x + h, at.z - h}, {at.x + h, at.z + h}, {at.x - h, at.z + h}};
	const P pa = play_area(r.poly);
	r.play_x = pa.x > 0.0f ? pa.x : 2.0f * h;
	r.play_z = pa.z > 0.0f ? pa.z : 2.0f * h;
	r.walls = walls_of(r.poly);
	r.ok = true;
	r.why = "";
	return r;
}

} // namespace rl::boundary
