// Copyright 2026, Aditya Mehra
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief RiftLinux: the IPD slider filter, the wear sensor's learned limits and the boundary's geometry, on synthetic
 *        readings (a worn or noisy slider, a sensor reading low on a face, rooms traced by hand).
 */

#include "rift_ipd_filter.h"
#include "rift_wear_learn.h"
#include "riftlinux/rl_boundary.hpp"

#include "catch_amalgamated.hpp"

#include <cstdint>

namespace {

struct Rng
{
	uint32_t s = 12345;
	//! Uniform in -1..1.
	float
	next()
	{
		s = s * 1103515245u + 12345u;
		return static_cast<float>((s >> 8) & 0xffff) / 65535.0f * 2.0f - 1.0f;
	}
};

constexpr float kStep = 0.00365f; // millimetres per slider step
constexpr int64_t kDt = 2000000;  // 500 Hz

//! The slider at rest for @p seconds with jitter of @p steps (and a 5 mm spike now and then): how often the IPD changed.
int
ipd_changes_at_rest(int steps, bool spikes, int seconds)
{
	Rng rng;
	rift_ipd_filter f{};
	float last = 0.0f;
	int changes = -1;
	int64_t t = 1;
	for (int i = 0; i < 500 * seconds; i++, t += kDt) {
		float v = 63.0f + rng.next() * static_cast<float>(steps) * kStep;
		if (spikes && i % 997 == 0) {
			v += rng.next() > 0 ? 5.0f : -5.0f;
		}
		const float mm = rift_ipd_filter_update(&f, v, t, nullptr);
		if (mm != 0.0f && mm != last) {
			changes++;
			last = mm;
		}
	}
	return changes;
}

//! The slider moved from 63 mm to @p to in a second, with jitter of @p steps: where the IPD ends up.
float
ipd_after_move(int steps, float to)
{
	Rng rng;
	rift_ipd_filter f{};
	float mm = 0.0f;
	int64_t t = 1;
	for (int i = 0; i < 500 * 20; i++, t += kDt) {
		const float base = i < 500 * 5 ? 63.0f : i < 500 * 6 ? 63.0f + (to - 63.0f) * (i - 500 * 5) / 500.0f : to;
		mm = rift_ipd_filter_update(&f, base + rng.next() * static_cast<float>(steps) * kStep, t, nullptr);
	}
	return mm;
}

rift_wear_learn
wear_session(int lying, int worn, int lie_s, int wear_s)
{
	Rng rng;
	rift_wear_learn l{};
	int64_t t = 1;
	for (int64_t i = 0; i < lie_s * 500LL; i++, t += kDt) {
		rift_wear_learn_feed(&l, lying + static_cast<int>(rng.next() * 1.5f), false, true, t, 30);
	}
	for (int64_t i = 0; i < wear_s * 500LL; i++, t += kDt) {
		rift_wear_learn_feed(&l, worn + static_cast<int>(rng.next() * 2.5f), true, false, t, 30);
	}
	return l;
}

std::vector<rl::boundary::P>
walk(const std::vector<rl::boundary::P> &corners)
{
	Rng rng;
	rl::boundary::Trace trace;
	for (size_t i = 0; i < corners.size(); i++) {
		const rl::boundary::P a = corners[i];
		const rl::boundary::P b = corners[(i + 1) % corners.size()];
		for (int k = 0; k < 200; k++) {
			const float f = static_cast<float>(k) / 200.0f;
			trace.add({a.x + f * (b.x - a.x) + rng.next() * 0.02f, a.z + f * (b.z - a.z) + rng.next() * 0.02f});
		}
	}
	trace.add(corners[0]);
	return trace.pts;
}

} // namespace

TEST_CASE("rift_ipd_filter: no change at rest, whatever the slider's jitter")
{
	CHECK(ipd_changes_at_rest(5, false, 600) == 0);   // clean slider
	CHECK(ipd_changes_at_rest(30, false, 600) == 0);  // worn slider, 0.22 mm peak to peak
	CHECK(ipd_changes_at_rest(60, false, 600) == 0);  // very noisy, 0.44 mm
	CHECK(ipd_changes_at_rest(120, false, 600) == 0); // failing, 0.88 mm
	CHECK(ipd_changes_at_rest(10, true, 600) == 0);   // spikes of 5 mm
}

TEST_CASE("rift_ipd_filter: a move of the slider is followed to where it stops")
{
	CHECK(ipd_after_move(5, 66.0f) == Catch::Approx(66.0f).margin(0.02f));
	CHECK(ipd_after_move(5, 64.0f) == Catch::Approx(64.0f).margin(0.02f));
	CHECK(ipd_after_move(60, 66.0f) == Catch::Approx(66.0f).margin(0.05f));
	CHECK(ipd_after_move(60, 64.5f) == Catch::Approx(64.5f).margin(0.05f));
	CHECK(ipd_after_move(120, 67.0f) == Catch::Approx(67.0f).margin(0.1f));
}

TEST_CASE("rift_wear_learn: a sensor reading low on a face learns its own limits")
{
	const rift_wear_learn pad = wear_session(4, 20, 20, 60);
	REQUIRE(pad.have);
	CHECK(pad.worn_above < 18);
	CHECK(pad.unworn_below > 6);

	const rift_wear_learn glasses = wear_session(3, 12, 20, 60);
	REQUIRE(glasses.have);
	CHECK(glasses.worn_above < 10);
	CHECK(glasses.unworn_below > 4);

	CHECK_FALSE(wear_session(4, 90, 20, 60).have); // a normal sensor needs nothing
	CHECK_FALSE(wear_session(4, 8, 20, 60).have);  // barely sees the face: motion keeps deciding
	CHECK_FALSE(wear_session(4, 20, 20, 20).have); // not worn long enough yet
}

TEST_CASE("rl_boundary: traced rooms")
{
	using rl::boundary::from_trace;
	const auto room = from_trace(walk({{-1.5f, -1.0f}, {1.5f, -1.0f}, {1.5f, 1.0f}, {-1.5f, 1.0f}}));
	REQUIRE(room.ok);
	CHECK(room.walls.size() == 4);
	CHECK(room.play_x == Catch::Approx(2.95f).margin(0.1f));
	CHECK(room.play_z == Catch::Approx(1.9f).margin(0.1f));

	const auto l_shape = from_trace(walk({{-2, -1.5f}, {2, -1.5f}, {2, 0.5f}, {0.5f, 0.5f}, {0.5f, 2}, {-2, 2}}));
	CHECK(l_shape.ok);

	CHECK_FALSE(from_trace(walk({{-0.4f, -0.4f}, {0.4f, -0.4f}, {0.4f, 0.4f}, {-0.4f, 0.4f}})).ok);
	CHECK_FALSE(from_trace(walk({{-1.5f, -1}, {1.5f, 1}, {1.5f, -1}, {-1.5f, 1}})).ok); // a figure eight
	CHECK(std::string(from_trace(walk({{2, 2}, {4, 2}, {4, 4}, {2, 4}})).why) == "origin-outside");

	// Traced by hand: past the start, or crossing the beginning before letting go (as when closing a loop).
	{
		std::vector<rl::boundary::P> past = walk({{-1.5f, -1.0f}, {1.5f, -1.0f}, {1.5f, 1.0f}, {-1.5f, 1.0f}});
		for (int k = 1; k <= 40; k++) {
			past.push_back({-1.5f + 0.02f * static_cast<float>(k), -1.0f + 0.003f});
		}
		const auto r = from_trace(past);
		CHECK(r.ok);
		CHECK(std::fabs(rl::boundary::area(r.poly)) == Catch::Approx(6.0f).margin(0.4f));
		std::vector<rl::boundary::P> across = walk({{-1.5f, -1.0f}, {1.5f, -1.0f}, {1.5f, 1.0f}, {-1.5f, 1.0f}});
		across.pop_back();
		for (int k = 1; k <= 30; k++) {
			across.push_back({-1.3f, 0.8f - 0.07f * static_cast<float>(k)});
		}
		CHECK(from_trace(across).ok);
	}

	// A pointed line that wobbles over itself in small loops, then closes past its start.
	{
		std::vector<rl::boundary::P> wobbly;
		const rl::boundary::P c[4] = {{-1.5f, -1.0f}, {1.5f, -1.0f}, {1.5f, 1.0f}, {-1.5f, 1.0f}};
		for (int e = 0; e < 4; e++) {
			for (int k = 0; k < 30; k++) {
				const float f = static_cast<float>(k) / 30.0f;
				const float wob = (k % 6 < 3 ? 0.12f : -0.12f);
				const rl::boundary::P a = c[e], b = c[(e + 1) % 4];
				wobbly.push_back({a.x + f * (b.x - a.x) + (e % 2 ? wob : 0.0f), a.z + f * (b.z - a.z) + (e % 2 ? 0.0f : wob)});
			}
		}
		for (int k = 1; k <= 6; k++) {
			wobbly.push_back({-1.5f + 0.1f * static_cast<float>(k), -1.0f});
		}
		const auto r = from_trace(wobbly);
		CHECK(r.ok);
		CHECK(std::fabs(rl::boundary::area(r.poly)) > 4.5f);
	}

	const auto still = rl::boundary::stationary({0.2f, -0.1f});
	CHECK(still.ok);
	CHECK(still.walls.size() == 4);
}
