// Copyright 2026, Beyley Cardellio
// SPDX-FileCopyrightText: 2026 Aditya Mehra <aix.m@outlook.com>
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Constellation tracker sensor fusion.
 * @author Beyley Cardellio <ep1cm1n10n123@gmail.com>
 * @ingroup tracking
 */

#include "constellation/t_constellation_tracker_internal.hpp"

#include "math/m_eigen_interop.hpp"
#include "math/m_vec3.h"
#include "os/os_time.h"

#include "internal_math.hpp"
#include "sensor_fusion.hpp"


#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cassert>
#include <cmath>
#include <ctime>
#include <map>
#include <memory>
#include <set>
#include <span>
#include <thread>


namespace {

DEBUG_GET_ONCE_LOG_OPTION(sensor_fusion_log, "T_CONSTELLATION_SENSOR_FUSION_LOG", U_LOGGING_WARN)
/*!
 * How many sigmas past the expected spread a camera sample's residual may go before the fusion trusts it less, see
 * kCameraHuberDeltaSigmas. At 3 a window 10 cm off its device's solves (20 px) kept under a tenth of their pull and
 * crawled back over hundreds of milliseconds, turning away right solves as it went.
 */
// 1000, as good as no Huber: against what Oculus tracked it brought the left controller's time more than 10 cm off
// in daylight from 5.4 to 3.9 % and the jumps from 7 to 4, the checks before the fusion now keep wrong solves out.
DEBUG_GET_ONCE_FLOAT_OPTION(sensor_fusion_camera_huber, "T_CONSTELLATION_SENSOR_FUSION_CAMERA_HUBER", 1000.0f)
/*
 * How long a solve waits for the rest of an exposure, see thread_runner. The two sensors' samples of one exposure come
 * through separate camera threads a few milliseconds apart, and a solve run in between moved the newest keyframe to
 * fit the first camera alone: with 4 LEDs in view of one sensor and 9 of the other, the left Touch lying still jumped
 * 15-20 mm in depth for one or two frames at a time, the shake seen in a recording. 0 solves at once.
 */
DEBUG_GET_ONCE_NUM_OPTION(sensor_fusion_exposure_wait_ms, "T_CONSTELLATION_SENSOR_FUSION_EXPOSURE_WAIT_MS", 12)
/*
 * A camera that has finished an exposure without finding the device ends the wait for it at once (pushCameraAbsent):
 * the exposure is solved from the cameras that did see it instead of after the wait, or in a replay after the next
 * frame. On recorded sessions the controllers came closer to the Oculus runtime (the left one at night 13.1 -> 12.3 mm
 * at the 90th percentile, by day 3.12 -> 2.99 mm at the median); the headset was unchanged. Off for now: starting up
 * with several threads, a controller solved from one camera's view at once was carried off by its IMU when it was then
 * lost (30 cm within 50 ms) in some starts.
 */
DEBUG_GET_ONCE_BOOL_OPTION(sensor_fusion_absent_notice, "T_CONSTELLATION_SENSOR_FUSION_ABSENT_NOTICE", false)
/*
 * How long a solve's correction takes to blend into the pose applications get, the time constant in milliseconds, and
 * the size past which it is jumped to instead. Every solve moves the fused position by a millimetre or few against
 * where the IMU had carried it, and handed straight out that is a step at the sensors' rate: the left Touch held still
 * shook by 1-3 mm per frame in a recording where Oculus's output stays under a fifth of a millimetre. Motion still
 * comes from the IMU at once; only the corrections are smoothed. 0 hands out the solved pose as it is.
 *
 * Corrections up to 30 mm used to be blended and larger ones jumped to: far from the sensors, where a solve of a few
 * LEDs is centimetres off in depth, and as a sensor's view came back, that was a few jumps of 3-6 cm a minute. The
 * Oculus runtime slides even its recalibrations (7 cm over a quarter of a second in a recorded session); a headset
 * seen again after it was held still jumps, as there (see getTrackedPose).
 *
 * 30 rather than 60: against the Oculus runtime's own poses of two recorded sessions every controller is closer
 * (left 90th percentile 13.8 -> 13.1 mm at night, right 11.0 -> 10.4 by day) at the same resting shake, and a
 * controller off by 9 cm is brought back in one step, as the Oculus runtime does, where 60 slid it on to 11 cm off for
 * 120 ms.
 */
DEBUG_GET_ONCE_NUM_OPTION(sensor_fusion_blend_ms, "T_CONSTELLATION_SENSOR_FUSION_BLEND_MS", 30)
DEBUG_GET_ONCE_NUM_OPTION(sensor_fusion_blend_snap_mm, "T_CONSTELLATION_SENSOR_FUSION_BLEND_SNAP_MM", 100)
/*
 * The headset's own blend time constant (-1: BLEND_MS). The headset does not take the controllers' 30: against the
 * Oculus runtime's poses its shake at rest by day came down from 0.98 to 0.93 mm at 60, and its position at night from
 * 0.71 to 0.68 mm at the median, with no jump in either session.
 */
DEBUG_GET_ONCE_NUM_OPTION(sensor_fusion_head_blend_ms, "T_CONSTELLATION_SENSOR_FUSION_HEAD_BLEND_MS", 60)
/*
 * How many solver iterations a window solve of the headset gets (0: as a controller's, kWindowSolveIterations). The
 * window starts from good seeds, and stopping it earlier keeps it from following the few hundredths of a pixel each
 * LED's centre is off as the head turns: by day the headset's rotation came 0.56 -> 0.52 degrees closer to the Oculus
 * runtime's at the 90th percentile and its shake at rest 0.98 -> 0.96 mm. 3 went too far (position 90th percentile
 * 2.25 -> 2.59 mm); 3 for the controllers too cost the left one 0.7 mm at the median at night.
 */
DEBUG_GET_ONCE_NUM_OPTION(sensor_fusion_head_iterations, "T_CONSTELLATION_SENSOR_FUSION_HEAD_ITERATIONS", 5)
/*
 * A fusion the tracker starts over (its solves kept disagreeing with it) begins from the calibration's IMU biases, not
 * the ones of the window it drops: that window is what was wrong, and whatever accelerometer bias and scale it had
 * made up went on into every window after it. In a replay of a recorded session the right controller started over
 * with 0.44 m/s2 of made-up bias and its scale 5 % off on one axis, and its rotation stayed 1.2 degrees off the
 * Oculus runtime's at the median for the rest of the session (0.7 otherwise); under load the left one sat 3-8 degrees
 * off its own solves for a minute, below the 15 degrees that would have started it over again. false: as before.
 */
DEBUG_GET_ONCE_BOOL_OPTION(sensor_fusion_reset_biases, "T_CONSTELLATION_SENSOR_FUSION_RESET_BIASES", true)
/*
 * A device whose IMU says it lay still over an interval (turning slower than ZUPT_RATE rad/s, the accelerometer within
 * ZUPT_ACCEL m/s2 of gravity) is held to zero velocity at its end, ZUPT_SIGMA m/s (ZUPT_HEAD_SIGMA for the headset):
 * the camera solves alone leave a device at rest wandering by their per-LED errors. On recorded sessions the headset's
 * shake at rest at night 0.96 -> 0.93 mm and the left controller's 90th percentile 6.11 -> 4.78 mm, closer to the
 * Oculus runtime; by day the headset's position 0.01 mm further at the median. Devices: 1 headset, 2 controllers, 3
 * both; sigma 0: off. The headset only: on the controllers it left the left one more than 10 cm off for longer in
 * first starts (2.7 -> 3.8 % of the time).
 */
DEBUG_GET_ONCE_FLOAT_OPTION(sensor_fusion_zupt_sigma, "T_CONSTELLATION_SENSOR_FUSION_ZUPT_SIGMA", 0.02f)
DEBUG_GET_ONCE_FLOAT_OPTION(sensor_fusion_zupt_rate, "T_CONSTELLATION_SENSOR_FUSION_ZUPT_RATE", 0.1f)
DEBUG_GET_ONCE_FLOAT_OPTION(sensor_fusion_zupt_accel, "T_CONSTELLATION_SENSOR_FUSION_ZUPT_ACCEL", 0.6f)
DEBUG_GET_ONCE_NUM_OPTION(sensor_fusion_zupt_devices, "T_CONSTELLATION_SENSOR_FUSION_ZUPT_DEVICES", 1)
DEBUG_GET_ONCE_FLOAT_OPTION(sensor_fusion_zupt_head_sigma, "T_CONSTELLATION_SENSOR_FUSION_ZUPT_HEAD_SIGMA", 0.02f)
/*
 * How long the pose applications get for a device worn on the head is carried on from the last solve before it is
 * held, in milliseconds. Unseen by every sensor, the IMU alone carried the position off by tens of centimetres within
 * seconds (a metre a second in a recorded session, the view sliding away and jumping back when seen again), and once
 * the samples since the solve no longer fitted the IMU buffer, the last relation was extrapolated with its velocities
 * for good: a headset put down out of every sensor's view went on turning at 57 degrees a second and was 25 m away two
 * minutes later, still reported as tracked. Past this its position stays where it was, valid but not tracked, turning
 * about the neck, and its orientation follows the gyro alone: as the Oculus runtime's recorded output does, about 90 ms
 * after its last sight of the headset. 0 carries on as before.
 */
DEBUG_GET_ONCE_NUM_OPTION(sensor_fusion_hold_after_ms, "T_CONSTELLATION_SENSOR_FUSION_HOLD_AFTER_MS", 100)
/*
 * Held, the device turns about the neck: a point this far below and behind its origin, in millimetres (fitted to turns
 * and nods in recorded sessions: 117-125 below, 121-129 behind). 0 and 0 hold the origin itself.
 */
DEBUG_GET_ONCE_NUM_OPTION(sensor_fusion_neck_down_mm, "T_CONSTELLATION_SENSOR_FUSION_NECK_DOWN_MM", 120)
DEBUG_GET_ONCE_NUM_OPTION(sensor_fusion_neck_back_mm, "T_CONSTELLATION_SENSOR_FUSION_NECK_BACK_MM", 120)
/*
 * Which devices start their window over when seen again after a gap their IMU samples do not bridge, see
 * processCameraSampleLocked: 0 none, 1 the one worn on the head, 2 every device.
 */
DEBUG_GET_ONCE_NUM_OPTION(sensor_fusion_gap_restart, "T_CONSTELLATION_SENSOR_FUSION_GAP_RESTART", 2)
//! A controller seen again after longer than this starts its window over, see processCameraSampleLocked. 0: never.
DEBUG_GET_ONCE_NUM_OPTION(sensor_fusion_touch_gap_ms, "T_CONSTELLATION_SENSOR_FUSION_TOUCH_GAP_MS", 0)
/*!
 * A controller seen again after a gap > 500 ms whose IMU samples still bridge (<= 512 samples) starts its window over
 * only if the IMU-carried position disagrees with the new camera solve by more than this many millimetres (0: off).
 */
DEBUG_GET_ONCE_NUM_OPTION(sensor_fusion_touch_gap_disagree_mm, "T_CONSTELLATION_SENSOR_FUSION_TOUCH_GAP_DISAGREE_MM", 450)
/*
 * Whose queries at the latest solve's own time, or before an IMU sample has come in after it, get that solve as it is
 * (see getTrackedPose): 0 nobody's (the relation history, as before), 1 applications', 2 the tracker's too.
 */
DEBUG_GET_ONCE_NUM_OPTION(sensor_fusion_at_solve, "T_CONSTELLATION_SENSOR_FUSION_AT_SOLVE", 1)
/*
 * How much noisier than its datasheet the headset's accelerometer is taken to be in the fusion (1: as the datasheet
 * says, see kAccelNoiseDensity). The datasheet's is the white noise alone. At 1 the fusion followed the accelerometer
 * over one sensor's view of the headset's depth: in a recorded session the position ran 7-10 cm ahead of what that
 * sensor saw, its solves then left the prior and were rejected, and the view snapped 16 cm back. At 5 the snap is gone
 * (the biggest step 6 mm, at most 45-58 mm ahead), four sessions' jumps over 10 mm went 33 -> 24, the headset agrees
 * with the Oculus runtime's poses on its own frames as before, and its jitter there is unchanged but where one sensor
 * alone sees a moving head (p95 0.11 -> 0.17 mm). At 10 that rose to 0.22 mm; at 3 the still head's turn jitter rose
 * (p95 0.0055 -> 0.0094 degrees).
 */
DEBUG_GET_ONCE_FLOAT_OPTION(sensor_fusion_head_accel_noise, "T_CONSTELLATION_SENSOR_FUSION_HEAD_ACCEL_NOISE", 5.0f)
/*
 * The same for a Touch controller. At the datasheet's (1) the fusion followed the accelerometer through a fast punch
 * (to 100 m/s2, where its scale error alone is metres a second squared; the Oculus runtime's own accelerometer noise
 * grows with the acceleration) and left the camera's poses by 10-30 cm, which the app layer then held.
 */
// 5: against the Oculus captures the left controller's 90th percentile 21.2 -> 14.7 mm at night, 28.7 -> 21.3 by day,
// rotation about a degree better, the left's time more than 10 cm off 0.27 -> 0.15 % at night; the punch session's
// left held 1.80 -> 0.98 s. Cost: by day the right lost one 0.1 s bin (95.9 -> 95.7 %), resting shake +0.02-0.06 mm
// at the median on the right. 3 kept more >10 cm; 10 shook more.
DEBUG_GET_ONCE_FLOAT_OPTION(sensor_fusion_touch_accel_noise, "T_CONSTELLATION_SENSOR_FUSION_TOUCH_ACCEL_NOISE", 5.0f)
/*!
 * Where a non-headset (Touch) device's unmarginalized IMU bias anchor is centred when no marginalization prior covers
 * the oldest keyframe: 0 the window's latest solved bias (legacy), 1 the calibration bias.
 */
DEBUG_GET_ONCE_NUM_OPTION(sensor_fusion_bias_anchor, "T_CONSTELLATION_SENSOR_FUSION_BIAS_ANCHOR", 1)
/*!
 * Reset a non-headset (Touch) device's latest IMU biases back to calibration when a long unseen gap
 * (> kMaxTimeBetweenKeyframesSeconds) resets the window, or when a shorter gap drops the window while any bias/scale
 * sits near its clamp.
 */
DEBUG_GET_ONCE_BOOL_OPTION(sensor_fusion_reset_stale_biases,
                           "T_CONSTELLATION_SENSOR_FUSION_RESET_STALE_BIASES",
                           true)
/*!
 * Huber delta (in chi-squared standard deviations, 0: off) applied to a non-headset (Touch) multi-camera observation
 * whose ray-intersection epipolar miss exceeds T_CONSTELLATION_SENSOR_FUSION_TOUCH_EPIPOLAR_DEADZONE_PX. Caps
 * inter-camera rig torque on small constellations without weakening well-calibrated or single-camera observations.
 */
DEBUG_GET_ONCE_FLOAT_OPTION(sensor_fusion_touch_epipolar_huber,
                            "T_CONSTELLATION_SENSOR_FUSION_TOUCH_EPIPOLAR_HUBER",
                            3.0f)
/*!
 * Optional quadratic epipolar sigma scale for non-headset (Touch) observations (0: off, superseded by
 * TOUCH_EPIPOLAR_HUBER above).
 */
DEBUG_GET_ONCE_FLOAT_OPTION(sensor_fusion_touch_epipolar_sigma,
                            "T_CONSTELLATION_SENSOR_FUSION_TOUCH_EPIPOLAR_SIGMA",
                            0.0f)
//! Epipolar ray-miss noise floor in pixels below which normal stereo centroid noise is untouched.
DEBUG_GET_ONCE_FLOAT_OPTION(sensor_fusion_touch_epipolar_deadzone_px,
                            "T_CONSTELLATION_SENSOR_FUSION_TOUCH_EPIPOLAR_DEADZONE_PX",
                            2.0f)
/*!
 * A camera pose from this many LEDs or fewer weighs as if each LED's blob were this many times less sure (0: as any
 * other). Test switch: a pose from 3-5 LEDs jitters 4 cm and more in depth from one to the next.
 */
/*
 * How an observation's weight is spread over its LEDs, the observation as a whole weighing as before: bit 1 by how
 * squarely the LED faces the sensor (seen edge-on its blob is smaller and dimmer, and its centre is off where the LED
 * is: the per-LED error that makes a still device wander), bit 2 by the blob's pixel count against the observation's
 * median; plus 4: the headset only, 8: the controllers only. 0: every LED the same, as before.
 *
 * Against the Oculus runtime's poses, by both on every device: the headset's position by day 2.25 -> 1.96 mm at the
 * 90th percentile and its shake at rest 0.98 -> 0.93 mm; the left controller's rotation better, the right one up to
 * 0.2 mm worse, so the controllers keep the same weight for every LED. 7, the headset by both, with its iterations and
 * blend above: by day 0.90 -> 0.82 mm at the median, 2.25 -> 1.92 mm at the 90th percentile, shake 0.98 -> 0.92 mm;
 * at night 0.71 -> 0.69 mm; the controllers untouched.
 */
DEBUG_GET_ONCE_NUM_OPTION(sensor_fusion_led_weight, "T_CONSTELLATION_SENSOR_FUSION_LED_WEIGHT", 7)
//! An LED seen more edge-on than this (cosine of the angle to the sensor) weighs as one seen at it.
constexpr float kLedWeightMinFacing = 0.25f;
DEBUG_GET_ONCE_NUM_OPTION(sensor_fusion_few_led_count, "T_CONSTELLATION_SENSOR_FUSION_FEW_LED_COUNT", 5)
DEBUG_GET_ONCE_FLOAT_OPTION(sensor_fusion_few_led_sigma_scale, "T_CONSTELLATION_SENSOR_FUSION_FEW_LED_SIGMA_SCALE", 0.0f)
/*
 * The IMU -> model rotation stays what calibration gave it (identity for a Touch, whose factory matrix already turns
 * the gyro into the model's axes, within 0.5 degrees of what Oculus tracked). Left free in every window it wandered off
 * by tens of degrees on the left Touch of a recorded Windows session: what the window could not tell apart from a turn
 * of the device, it put there, and the fused orientation was 15-80 degrees from the solves.
 */
DEBUG_GET_ONCE_BOOL_OPTION(sensor_fusion_fixed_imu_extrinsics,
                           "T_CONSTELLATION_SENSOR_FUSION_FIXED_IMU_EXTRINSICS",
                           true)

#define SF_TRACE(sensor_fusion, ...) U_LOG_IFL_T(sensor_fusion->log_level, __VA_ARGS__)
#define SF_DEBUG(sensor_fusion, ...) U_LOG_IFL_D(sensor_fusion->log_level, __VA_ARGS__)
#define SF_INFO(sensor_fusion, ...) U_LOG_IFL_I(sensor_fusion->log_level, __VA_ARGS__)
#define SF_WARN(sensor_fusion, ...) U_LOG_IFL_W(sensor_fusion->log_level, __VA_ARGS__)
#define SF_ERROR(sensor_fusion, ...) U_LOG_IFL_E(sensor_fusion->log_level, __VA_ARGS__)

using namespace xrt::tracking;
using namespace xrt::tracking::constellation::sensor_fusion;

using Eigen::MatrixXd;
using Eigen::Vector;
using Eigen::Vector3;
using Eigen::VectorXd;

//! Ceres hands its jacobian blocks out row-major, which is not Eigen's default for a dynamically sized matrix.
typedef Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> RowMajorMatrixXd;

bool
constructObservation(SensorFusion *fusion,
                     const constellation::CameraSample &sample,
                     const constellation::DeviceState &device,
                     DeviceObservation &out_observation)
{
	const auto led_model = fusion->device.led_model;

	xrt_pose Tcv_world_cam = sample.Txr_world_cam.value();
	math_pose_convert_from_opencv(&Tcv_world_cam, &Tcv_world_cam);

	out_observation = {
	    .camera_idx = sample.camera_index,
	    .Tcv_world_cam = Tcv_world_cam,
	    .Tcv_cam_device_seed = device.found_pose->Tcv_cam_device,
	    .points2d = {},
	    .points3d = {},
	    .sigma_scale = {},
	    .num_points = 0,
	};

	int weight_mode = static_cast<int>(debug_get_num_option_sensor_fusion_led_weight());
	// 4: the headset only, 8: the controllers only.
	if (((weight_mode & 4) != 0 && !fusion->head) || ((weight_mode & 8) != 0 && fusion->head)) {
		weight_mode = 0;
	}
	weight_mode &= 3;
	std::array<float, XRT_CONSTELLATION_MAX_LEDS_PER_DEVICE> facing{};
	std::array<float, XRT_CONSTELLATION_MAX_LEDS_PER_DEVICE> area{};

	for (uint32_t bi = 0; bi < sample.blob_count; bi++) {
		const auto &blob = sample.blobs[bi];

		if (blob.matched_device_id == device.device_id) {
			int32_t led_idx = findLedIndexById(led_model, blob.matched_device_led_id);

			// Ignore blob
			if (led_idx == -1) {
				continue;
			}

			const uint32_t n = out_observation.num_points;
			if (kOptimizeUndistortedPoints) {
				out_observation.points2d[n] = blob.center_undistorted;
			} else {
				out_observation.points2d[n] = blob.center_distorted;
			}

			const auto &led = led_model->leds[led_idx];
			out_observation.points3d[n] = led.position;
			out_observation.sigma_scale[n] = 1.0f;

			if (weight_mode != 0) {
				// How squarely the LED faces the sensor, from the solve's pose of the device.
				xrt_vec3 p_cam;
				xrt_vec3 n_cam;
				math_pose_transform_point(&out_observation.Tcv_cam_device_seed, &led.position, &p_cam);
				math_quat_rotate_vec3(&out_observation.Tcv_cam_device_seed.orientation, &led.normal, &n_cam);
				const float dist = m_vec3_len(p_cam);
				facing[n] = dist > 0.0f ? -m_vec3_dot(p_cam, n_cam) / dist : 1.0f;
				area[n] = std::max(1.0f, blob.size.x * blob.size.y);
			}
			out_observation.num_points += 1;
		}
	}

	if (weight_mode != 0 && out_observation.num_points > 0) {
		const uint32_t count = out_observation.num_points;

		std::array<float, XRT_CONSTELLATION_MAX_LEDS_PER_DEVICE> sorted = area;
		std::nth_element(sorted.begin(), sorted.begin() + count / 2, sorted.begin() + count);
		const float median_area = sorted[count / 2];

		// Information weight per point, then normalised so the observation as a whole weighs as before.
		std::array<float, XRT_CONSTELLATION_MAX_LEDS_PER_DEVICE> w{};
		float sum = 0.0f;
		for (uint32_t i = 0; i < count; i++) {
			w[i] = 1.0f;
			if ((weight_mode & 1) != 0) {
				w[i] *= std::max(facing[i], kLedWeightMinFacing);
			}
			if ((weight_mode & 2) != 0) {
				w[i] *= std::clamp(area[i] / median_area, 0.4f, 2.0f);
			}
			sum += w[i];
		}
		const float mean = sum / static_cast<float>(count);
		for (uint32_t i = 0; i < count; i++) {
			out_observation.sigma_scale[i] *= std::sqrt(mean / w[i]);
		}
	}

	if (out_observation.num_points == 0) {
		SF_WARN(fusion, "Observation from camera %u has zero points?", sample.camera_index);

		assert(!"Unreachable."); // We should only be given samples with poses?
		return false;
	}

	return true;
}

void
writeSampleToKeyframe(SensorFusion *fusion,
                      Keyframe &keyframe,
                      const DeviceObservation &observation,
                      uint32_t camera_index)
{
	/*
	 * A keyframe has room for every camera of a mosaic to observe the device exactly once, which is all
	 * that can legitimately land in one. Should never happen, but overrunning would scribble straight over
	 * the rest of the fusion state.
	 */
	assert(keyframe.num_observations < keyframe.observations.size());
	if (keyframe.num_observations >= keyframe.observations.size()) {
		SF_WARN(fusion, "Keyframe at %" PRIi64 " is full at %zu observations, dropping camera %u's.",
		        keyframe.timestamp_ns, keyframe.observations.size(), camera_index);

		assert(!"Unreachable.");

		return;
	}

	keyframe.observations[keyframe.num_observations++] = observation;
}

//! How many times a collect will retry after being lapped by the IMU thread before it gives up.
constexpr uint32_t kImuCollectAttempts = 4;

/*!
 * Velocity seeds above this are taken as a failed PnP rather than a fast device, and dropped in favour of zero. A
 * tracked controller tops out a long way under this even when thrown (please don't try to prove me wrong).
 */
constexpr double kMaxSeedVelocityMetersPerSecond = 10.0;

//! The maximum gap between keyframes in seconds
constexpr double kMaxTimeBetweenKeyframesSeconds = 5.0;

constexpr bool kOptimizeWorldGravity = false;

/*!
 * Whether to exit early if we hit an RMS floor. Disabled for now since we don't have our noise model tweaked very well.
 */
constexpr bool kExitOnRmsFloor = false;

/*!
 * The residual RMS, in standard deviations, at which the solve is called good enough and stopped.
 *
 * Every residual in the problem is already divided through by its own noise model, so one RMS across all of them is
 * dimensionless and means the same thing whatever the window happens to hold.
 *
 * The camera factors carry a Huber loss, so what the callback compares against is the robustified cost rather than
 * the raw sum of squares.
 *
 * @todo Measure the real floor and set this from it. Too low and the solve never exits early, falling back on
 *       `max_num_iterations`; too high and it stops while the fit is still visibly wrong.
 */
constexpr double kTargetResidualRmsSigma = 0.5;

//! Most solver iterations a window solve gets, see T_CONSTELLATION_SENSOR_FUSION_HEAD_ITERATIONS for the headset.
constexpr int kWindowSolveIterations = 15;

enum class ImuCollectResult
{
	//! Samples were collected successfully.
	Ok,
	//! The IMU thread overwrote slots while we were reading them, so the collected samples are untrustworthy.
	Lapped,
	//! More samples fall in the range than the caller's staging buffer can hold.
	Overflow,
	//! No sample newer than `end_time_ns` has arrived yet, so the range is not closed off.
	NoSampleAfterEnd,
	//! The ring has already overwritten the start of the range, so the samples collected would leave a gap there.
	Truncated,
};

/*!
 * One attempt at collecting `device`'s buffered IMU samples falling in the range `(start_time_ns, end_time_ns]` into
 * `out_samples`, oldest first, along with the first sample newer than `end_time_ns`.
 *
 * @note Runs concurrently with `pushImuSample()`, so it can come back lapped; use `collectImuSamplesForRange()` rather
 *       than calling this directly.
 */
ImuCollectResult
tryCollectImuSamplesForRange(Device &device,
                             timepoint_ns start_time_ns,
                             timepoint_ns end_time_ns,
                             std::span<xrt_imu_sample> out_samples,
                             uint32_t &out_num_samples,
                             xrt_imu_sample &out_first_after)
{
	/*
	 * Acquire, pairing with the release store in pushImuSample(): every slot below this count has been fully
	 * written and is visible to us.
	 */
	const uint64_t write_count = device.imu_write_count.load(std::memory_order_acquire);

	/*
	 * Absolute index of the oldest sample the ring can still be trusted to hold. The next write, `write_count`, may
	 * already be overwriting absolute index `write_count - kImuBufferSize`, so a full ring holds one less than its
	 * size. Before the ring has filled for the first time this is 0, so we never read a slot that has not been
	 * written yet and the buffer needs no zero-initialization.
	 */
	const uint64_t oldest = write_count - std::min<uint64_t>(write_count, kImuBufferSize - 1);

	// The lowest absolute index we actually dereference, used to bound the lap check below.
	uint64_t lowest_read = write_count;

	const auto slot_at = [&](uint64_t abs) -> const RingImuSample & {
		lowest_read = std::min(lowest_read, abs);
		return device.imu_samples[abs % kImuBufferSize];
	};

	/*
	 * Samples ascend in time with their absolute index, so the window is a contiguous run of indices and its start
	 * can be found by bisection. This keeps us from touching thousands of slots we do not need, which matters less
	 * for speed than for the lap check: the fewer slots we read, the narrower the window in which the IMU thread
	 * can invalidate them.
	 */
	uint64_t lo = oldest;
	uint64_t hi = write_count;
	while (lo < hi) {
		const uint64_t mid = lo + ((hi - lo) / 2);

		/*
		 * Only the timestamp is needed to steer the bisection, and a probe that reads one word instead of the
		 * whole sample is one fewer chance for the writer to tear something underneath us.
		 */
		if (slot_at(mid).loadTimestamp() <= start_time_ns) {
			lo = mid + 1;
		} else {
			hi = mid;
		}
	}

	out_num_samples = 0;

	bool have_first_after = false;
	for (uint64_t abs = lo; abs < write_count; abs++) {
		const xrt_imu_sample sample = slot_at(abs).load();

		if (sample.timestamp_ns > end_time_ns) {
			/*
			 * Ascending timestamps mean the first sample past the end is the one preintegrate() wants to
			 * interpolate the tail of the range with.
			 */
			out_first_after = sample;
			have_first_after = true;
			break;
		}

		if (out_num_samples >= out_samples.size()) {
			out_num_samples = 0;
			return ImuCollectResult::Overflow;
		}

		out_samples[out_num_samples++] = sample;
	}

	/*
	 * The IMU thread writes slots without waiting for us, so anything read above may have been overwritten
	 * underneath us, possibly even a torn read, where some field are from a newer sample, since a sample is wider
	 * than a single store. Write `n` overwrites absolute index `n - kImuBufferSize`, and it starts once count `n`
	 * has been published, so a count of `lowest_read + kImuBufferSize` already means the oldest index we touched
	 * may have been overwritten. Then what we collected is garbage and has to be thrown away rather than fed to the
	 * optimizer.
	 */
	std::atomic_thread_fence(std::memory_order_acquire);
	const uint64_t write_count_after = device.imu_write_count.load(std::memory_order_relaxed);
	if (write_count_after >= lowest_read + kImuBufferSize) {
		return ImuCollectResult::Lapped;
	}

	/*
	 * The bisection only settles on `oldest` when even that sample is newer than the start of the range. Once the
	 * ring has wrapped, whatever came before it has been overwritten, so the head of the range is missing rather
	 * than empty, and integrating what is left would stretch the first retained sample over the whole gap.
	 */
	if (lo == oldest && oldest > 0) {
		out_num_samples = 0;
		return ImuCollectResult::Truncated;
	}

	if (!have_first_after) {
		return ImuCollectResult::NoSampleAfterEnd;
	}

	return ImuCollectResult::Ok;
}

/*!
 * Collects `device`'s buffered IMU samples falling in the range `(start_time_ns, end_time_ns]` into `out_samples`,
 * oldest first so that preintegration reads linearly forward, and returns the first sample newer than `end_time_ns` in
 * `out_first_after`.
 */
ImuCollectResult
collectImuSamplesForRange(Device &device,
                          timepoint_ns start_time_ns,
                          timepoint_ns end_time_ns,
                          std::span<xrt_imu_sample> out_samples,
                          uint32_t &out_num_samples,
                          xrt_imu_sample &out_first_after)
{
	/*
	 * Being lapped is caused by fresh samples landing mid-collect, which is transient: a retry reads a window that
	 * has just moved on slightly and succeeds. Only a stalled fusion thread would see this repeat.
	 */
	for (uint32_t attempt = 0; attempt < kImuCollectAttempts; attempt++) {
		const ImuCollectResult result = tryCollectImuSamplesForRange( //
		    device,                                                   //
		    start_time_ns,                                            //
		    end_time_ns,                                              //
		    out_samples,                                              //
		    out_num_samples,                                          //
		    out_first_after);

		if (result != ImuCollectResult::Lapped) {
			return result;
		}
	}

	return ImuCollectResult::Lapped;
}

/*!
 * Whether the IMU samples in `(start_time_ns, end_time_ns]` fit one interval between keyframes
 * (kMaxImuSamplesPerKeyframe): only then is a keyframe at the end tied to one at the start and solved with it. Samples
 * up to the end that have not come in yet are counted at the rate of those that have.
 */
bool
imuBridges(Device &device, timepoint_ns start_time_ns, timepoint_ns end_time_ns)
{
	std::array<xrt_imu_sample, kMaxImuSamplesPerKeyframe> samples_buf;
	uint32_t num_samples = 0;
	xrt_imu_sample first_after;

	switch (collectImuSamplesForRange(device, start_time_ns, end_time_ns, samples_buf, num_samples, first_after)) {
	case ImuCollectResult::Overflow:
	case ImuCollectResult::Truncated: return false;
	case ImuCollectResult::NoSampleAfterEnd: {
		if (num_samples < 2) {
			return true;
		}
		const timepoint_ns newest_ns = samples_buf[num_samples - 1].timestamp_ns;
		const double period_ns =
		    static_cast<double>(newest_ns - samples_buf[0].timestamp_ns) / static_cast<double>(num_samples - 1);
		if (period_ns <= 0.0) {
			return true;
		}
		const double to_come = static_cast<double>(end_time_ns - newest_ns) / period_ns;
		return static_cast<double>(num_samples) + to_come <= static_cast<double>(kMaxImuSamplesPerKeyframe);
	}
	case ImuCollectResult::Ok:
	case ImuCollectResult::Lapped: return true;
	}

	return true;
}

/*!
 * A keyframe's velocity held at zero, the device's own IMU having said it lay still over the interval
 * that ends there. A measurement, as a camera sample is one, not a delay.
 */
struct ZeroVelocityCostFunctor
{
	double sigma_m_s;

	template <typename T>
	bool
	operator()(const T *const keyframe_parameters, T *residuals) const
	{
		const PoseWithVelocity<T> state{
		    Map<const Vector<T, PoseWithVelocity<T>::kNumParameters>>(keyframe_parameters)};
		Map<Vector3<T>> residual(residuals);
		residual = state.velocity / T(this->sigma_m_s);
		return true;
	}
};

typedef ceres::AutoDiffCostFunction<ZeroVelocityCostFunctor, 3, PoseWithVelocity<double>::kNumParameters>
    ZeroVelocityCostFunction;

struct StaticCameraObservationCostFunctor
{
	camera_model params;
	DeviceObservation observation;
	Eigen::Transform<float, 3, Eigen::Isometry> Tcv_cam_world;
	double epipolar_sigma_px{0.0};

	template <typename T>
	bool
	operator()(const T *const keyframe_parameters,       //
	           const T *const imu_extrinsics_parameters, //
	           T *residuals) const                       //
	{
		const Pose<T> predicted_T_world_device{
		    Map<const Vector<T, Pose<T>::kNumParameters>>(keyframe_parameters)};

		const ImuExtrinsics<T> predicted_imu_extrinsics{
		    Map<const Vector<T, ImuExtrinsics<T>::kNumParameters>>(imu_extrinsics_parameters)};

		const auto predicted_T_camera_imu = Tcv_cam_world.cast<T>() * predicted_T_world_device.toTransform();

		const Quaternion<T> Q_cam_model =
		    Quaternion<T>(predicted_T_camera_imu.rotation()) * predicted_imu_extrinsics.Q_imu_model;

		const double few_scale = debug_get_float_option_sensor_fusion_few_led_sigma_scale();
		const double base_sigma_px =
		    few_scale > 0.0 && observation.num_points <= (size_t)debug_get_num_option_sensor_fusion_few_led_count()
		        ? kBlobPositionSigmaPixels * few_scale
		        : kBlobPositionSigmaPixels;
		const double sigma_px =
		    this->epipolar_sigma_px > 0.0 ? std::hypot(base_sigma_px, this->epipolar_sigma_px) : base_sigma_px;
		for (size_t i = 0; i < observation.num_points; i++) {
			const auto blob_position_2d = map_vec2(this->observation.points2d[i]).cast<T>();
			const auto T_model_led = map_vec3(this->observation.points3d[i]).cast<T>();

			Map<Vector2<T>> residual(residuals + (i * kNumLedResiduals));
			computeLedResidual<T>(params,                               //
			                      predicted_T_camera_imu.translation(), //
			                      Q_cam_model,                          //
			                      blob_position_2d,                     //
			                      T_model_led,                          //
			                      residual);                            //

			residual /= T(sigma_px * static_cast<double>(this->observation.sigma_scale[i]));
		}

		return true;
	}
};

typedef ceres::AutoDiffCostFunction<StaticCameraObservationCostFunctor,       //
                                    ceres::DYNAMIC,                           //
                                    PoseWithVelocity<double>::kNumParameters, //
                                    ImuExtrinsics<double>::kNumParameters>    //
    StaticCameraObservationCostFunction;

/*!
 * Evaluates @p inner's residuals where the states actually are, but its jacobians at the points those states are
 * anchored at.
 *
 * Only the states a prior has covered are anchored. Everything else linearizes where it is, because nothing frozen
 * disagrees with it.
 *
 * Evaluating twice is the price: the residuals have to come from where the states are, since that is the error the
 * solve is there to drive down, while the jacobians have to come from the anchor, since that is the whole point.
 * What it buys is every factor over an anchored state agreeing with the prior about which linearization they are
 * all talking about, at the cost of jacobians a little staler than the ones a re-linearizing factor would use.
 */
class FirstEstimateJacobianCostFunction final : public ceres::CostFunction
{
public:
	//! The most parameter blocks any factor in this problem touches.
	static constexpr size_t kMaxParameterBlocks = 8;

	//! The widest ambient parameter block in this problem, @ref PoseWithVelocity.
	static constexpr int kMaxAmbientSize = 10;

	//! What one parameter block of the wrapped factor is linearized at.
	struct Anchor
	{
		//! The point to linearize this block at, or null to linearize it wherever it currently is.
		const double *linearization_point{nullptr};

		/*!
		 * The manifold the block is added to the problem with, or null for a block that lives in a plain
		 * Euclidean space.
		 *
		 * Has to be that same manifold: the lift in @ref Evaluate only cancels against its own plus
		 * jacobian.
		 */
		const ceres::Manifold *manifold{nullptr};
	};

	/*!
	 * @param inner   The factor to evaluate. Ownership is taken.
	 * @param anchors One per parameter block of @p inner, in the same order.
	 */
	FirstEstimateJacobianCostFunction(ceres::CostFunction *inner, std::vector<Anchor> anchors)
	    : inner(inner), anchors(std::move(anchors))
	{
		assert(this->anchors.size() == this->inner->parameter_block_sizes().size());
		assert(this->anchors.size() <= kMaxParameterBlocks);

		this->set_num_residuals(this->inner->num_residuals());
		*this->mutable_parameter_block_sizes() = this->inner->parameter_block_sizes();
	}

	bool
	Evaluate(double const *const *parameters, double *residuals, double **jacobians) const override
	{
		if (jacobians == nullptr) {
			return this->inner->Evaluate(parameters, residuals, nullptr);
		}

		std::array<const double *, kMaxParameterBlocks> anchored{};
		for (size_t i = 0; i < this->anchors.size(); i++) {
			anchored[i] = this->anchors[i].linearization_point != nullptr
			                  ? this->anchors[i].linearization_point
			                  : parameters[i];
		}

		/*
		 * The jacobian pass goes first and its residuals land straight in the output, where the pass below
		 * overwrites them with the ones taken where the states actually are. Saves keeping a scratch buffer in
		 * a function Ceres calls from several threads at once.
		 */
		if (!this->inner->Evaluate(anchored.data(), residuals, jacobians)) {
			return false;
		}

		for (size_t i = 0; i < this->anchors.size(); i++) {
			const Anchor &anchor = this->anchors[i];

			if (anchor.linearization_point == nullptr || anchor.manifold == nullptr ||
			    jacobians[i] == nullptr) {
				continue;
			}

			/*
			 * Ceres turns an ambient jacobian into the tangent one the solver actually uses by multiplying
			 * it by the manifold's plus jacobian *at the point the block currently holds*. An ambient
			 * derivative taken at the anchor comes back expressed in the wrong tangent basis, off by
			 * however far the block has rotated since, which is not a small error and does not show up as
			 * anything except the tracking coming apart.
			 *
			 * Lifting through the anchor's own plus jacobian and back down through the current point's
			 * minus jacobian leaves Ceres holding exactly the tangent jacobian at the anchor, since the
			 * minus jacobian is the left inverse of the plus one at the same point.
			 */
			const int ambient_size = anchor.manifold->AmbientSize();
			const int tangent_size = anchor.manifold->TangentSize();

			SmallRowMajorMatrix plus(ambient_size, tangent_size);
			SmallRowMajorMatrix minus(tangent_size, ambient_size);

			if (!anchor.manifold->PlusJacobian(anchor.linearization_point, plus.data()) ||
			    !anchor.manifold->MinusJacobian(parameters[i], minus.data())) {
				return false;
			}

			Map<RowMajorMatrixXd> jacobian(jacobians[i], this->num_residuals(), ambient_size);
			jacobian = jacobian * (plus * minus);
		}

		return this->inner->Evaluate(parameters, residuals, nullptr);
	}

private:
	//! Big enough for any manifold jacobian in this problem, so the lift never leaves the stack.
	typedef Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor, kMaxAmbientSize, kMaxAmbientSize>
	    SmallRowMajorMatrix;

	std::unique_ptr<ceres::CostFunction> inner;

	std::vector<Anchor> anchors;
};

/*!
 * Names one parameter block in a way that stays valid even after the window has moved past it.
 *
 * The raw `double *` is only good for as long as the build that handed it out. The ring slot it points into is
 * reused by the next keyframe to take that slot, and whether the block is in the problem at all comes out of masks
 * that are recomputed from scratch every build. A marginalization prior outlives both of those and has to be able
 * to ask "is the block I was linearized around still in the solve, and where is it now", which a pointer cannot
 * answer and this can.
 */
struct ParameterBlockRef
{
	enum class Kind
	{
		WorldGravity,
		ImuExtrinsics,
		DeviceKeyframe,
		KeyframeImuBias,
	};

	Kind kind;

	//! Ring slot, as @ref SensorFusion::keyframeIdxLocked hands out. Only meaningful for the per-keyframe kinds.
	uint32_t ring_slot;
};

/*!
 * The marginalization prior carried from one solve to the next.
 */
struct MarginalizationPrior
{
	/*!
	 * Whether there is a prior to add to the problem at all.
	 *
	 * False both before one has ever been computed and after one has been discarded for no longer describing
	 * anything the solve still holds, see @ref SensorFusionProblem::dropPriorIfBlocksMissingLocked.
	 */
	bool valid{false};

	//! One retained block, and what it held at the moment the prior was linearized around it.
	struct Block
	{
		/*!
		 * Which block this is.
		 *
		 * Held as a reference rather than a pointer precisely because it has to outlive the build it came
		 * from. @ref ParameterBlocks::resolve turns it back into the pointer Ceres wants.
		 */
		ParameterBlockRef ref;

		/*!
		 * The ambient values the block held when it was marginalized.
		 *
		 * The factor is a statement about how far the block has moved from here, so this has to be a copy: the
		 * storage it came out of is reused by the next keyframe to take that slot.
		 */
		std::vector<double> linearization_point;
	};

	/*!
	 * The retained blocks the prior is a distribution over, in the order its information matrix is laid out in.
	 */
	std::vector<Block> blocks{};

	//! `J^*`, the square root of the marginalized Hessian, laid out over the tangent spaces of @ref blocks.
	MatrixXd j{};

	//! `r^*`, what the factor evaluates to with every block still sitting at its linearization point.
	VectorXd e0{};

	/*!
	 * The residual block the current build added for this prior, or null if the current problem does not hold it.
	 *
	 * Only good for as long as the build that handed it out, which is exactly the window in which the next
	 * marginalization asks whether this factor is among the residuals it is about to fold in.
	 */
	ceres::ResidualBlockId residual{nullptr};
};

/*!
 * The linear factor a marginalization leaves behind, `|J^* dx + r^*|^2`, evaluated against however far the blocks it
 * was linearized around have moved since.
 *
 * @ref marginalize() produces the `J^*` and the `r^*` this carries. The blocks have to be handed over in the order
 * their tangent spaces were laid out in `J^*`'s columns, which is the order @ref MarginalizationPrior::blocks holds
 * them in.
 */
class MarginalizationPriorCostFunction final : public ceres::CostFunction
{
public:
	//! One of the blocks the prior is a distribution over, frozen at what it held when it was linearized.
	struct Block
	{
		//! The ambient values of the block at the moment of marginalization.
		std::vector<double> linearization_point{};

		/*!
		 * The manifold the block sits on, or null for one that lives in a plain Euclidean space.
		 *
		 * Has to stay the manifold the block is added to the problem with: the lift in @ref Evaluate is only
		 * the inverse of that same manifold's plus jacobian.
		 */
		const ceres::Manifold *manifold{nullptr};
	};

	MarginalizationPriorCostFunction(MatrixXd j, VectorXd e0, std::vector<Block> blocks)
	    : j(std::move(j)), e0(std::move(e0)), blocks(std::move(blocks))
	{
		assert(this->j.rows() == this->e0.rows());
		// The states `J^*` was laid out over and the blocks named here have to be the same set.
		assert(totalTangentSize(this->blocks) == this->j.cols());

		this->set_num_residuals(static_cast<int>(this->e0.rows()));

		for (const Block &block : this->blocks) {
			assert(block.manifold == nullptr || block.manifold->AmbientSize() == ambientSize(block));

			this->mutable_parameter_block_sizes()->push_back(ambientSize(block));
		}
	}

	bool
	Evaluate(double const *const *parameters, double *residuals, double **jacobians) const override
	{
		// How far each block has moved from its linearization point, stacked in the column order of `J^*`.
		VectorXd delta_chi(this->j.cols());

		int tangent_offset = 0;
		for (size_t i = 0; i < this->blocks.size(); i++) {
			const Block &block = this->blocks[i];
			const int tangent_size = tangentSize(block);

			if (block.manifold != nullptr) {
				if (!block.manifold->Minus(parameters[i], block.linearization_point.data(),
				                           delta_chi.data() + tangent_offset)) {
					return false;
				}
			} else {
				delta_chi.segment(tangent_offset, tangent_size) =
				    Map<const VectorXd>(parameters[i], tangent_size) -
				    Map<const VectorXd>(block.linearization_point.data(), tangent_size);
			}

			tangent_offset += tangent_size;
		}

		Map<VectorXd>(residuals, this->num_residuals()) = this->e0 + (this->j * delta_chi);

		if (jacobians == nullptr) {
			return true;
		}

		tangent_offset = 0;
		for (size_t i = 0; i < this->blocks.size(); i++) {
			const Block &block = this->blocks[i];
			const int tangent_size = tangentSize(block);
			const int block_tangent_offset = tangent_offset;

			tangent_offset += tangent_size;

			if (jacobians[i] == nullptr) {
				continue;
			}

			Map<RowMajorMatrixXd> block_jacobian(jacobians[i], this->num_residuals(), ambientSize(block));

			if (block.manifold == nullptr) {
				block_jacobian = this->j.middleCols(block_tangent_offset, tangent_size);
				continue;
			}

			/*
			 * Ceres asks for the derivative against the ambient parameters and multiplies it by the
			 * manifold's plus jacobian itself. The minus jacobian is the left inverse of the plus one at
			 * the same point, so lifting with it here leaves the solver holding exactly the tangent-space
			 * `J^*` this was linearized as, wherever the block has drifted to since.
			 *
			 * Holding it fixed is the point rather than a shortcut: the exact derivative of `Minus`
			 * against a block that has moved off its linearization point picks up a right-jacobian
			 * term, first order in how far it moved, and a prior that re-linearized itself would stop
			 * being the factor the marginalization solved for. OKVIS and VINS both freeze it the same
			 * way.
			 */
			RowMajorMatrixXd minus_jacobian(tangent_size, ambientSize(block));
			if (!block.manifold->MinusJacobian(parameters[i], minus_jacobian.data())) {
				return false;
			}

			block_jacobian = this->j.middleCols(block_tangent_offset, tangent_size) * minus_jacobian;
		}

		return true;
	}

private:
	static int
	ambientSize(const Block &block)
	{
		return static_cast<int>(block.linearization_point.size());
	}

	static int
	tangentSize(const Block &block)
	{
		return block.manifold != nullptr ? block.manifold->TangentSize() : ambientSize(block);
	}

	static int
	totalTangentSize(const std::vector<Block> &blocks)
	{
		int total = 0;
		for (const Block &block : blocks) {
			total += tangentSize(block);
		}

		return total;
	}

	//! `J^*`, the square root of the marginalized Hessian, laid out over the tangent spaces of @ref blocks.
	MatrixXd j;

	//! `r^*`, what the factor evaluates to with every block still sitting at its linearization point.
	VectorXd e0;

	std::vector<Block> blocks;
};

struct ParameterBlocks
{
	// The world has a single magnitude of gravity (static parameter if kOptimizeWorldGravity)
	SeedableVector<double, WorldGravity<double>::kNumParameters> world_gravity;

	//! The IMU extrinsics for the device.
	SeedableVector<double, ImuExtrinsics<double>::kNumParameters> imu_extrinsics;

	std::array<         // Each keyframe an IMU bias
	    SeedableVector< // Each IMU bias has some parameters
	        double,
	        ImuBias<double>::kNumParameters>,
	    kSlidingWindowSize>
	    keyframe_imu_biases;

	std::array<         // Each keyframe has a pose with velocity
	    SeedableVector< // Each pose with velocity has some parameters
	        double,
	        PoseWithVelocity<double>::kNumParameters>,
	    kSlidingWindowSize>
	    keyframes;

	//! All the residuals whose oldest keyframe is this one.
	std::array< // Each keyframe has some list of marginalization parameters attached to it
	    std::vector<ceres::ResidualBlockId>,
	    kSlidingWindowSize>
	    keyframe_marginalization_residuals{};

	/*!
	 * All the parameters that are part of a specific keyframe. These are the parameters that are going to be
	 * marginalized when this keyframe gets dropped.
	 */
	std::array<std::vector<double *>, kSlidingWindowSize> per_keyframe_marginalization_parameters{};

	/*!
	 * The build that filled each ring slot's two marginalization lists above, checked against
	 * @ref SensorFusionProblem::build_generation before an eviction reads them.
	 *
	 * Zero once a slot's lists have been folded into a prior, so that a slot can never be folded twice from the
	 * same build. Folding it twice would count its residuals into the prior a second time.
	 */
	std::array<uint64_t, kSlidingWindowSize> marginalization_list_generation{};

	/*!
	 * Reverse lookup from the pointer Ceres knows a block by to what that block actually is, rebuilt as the
	 * blocks are added each build.
	 *
	 * Ceres hands back raw `double *` when asked what a residual touches, and marginalization has to turn those
	 * back into something that still means anything a build later.
	 */
	std::map<const double *, ParameterBlockRef> block_refs{};

	ParameterBlocks() = default;

	/*!
	 * The live storage for the block @p ref names, or null when that block is not currently seeded and so has
	 * nothing meaningful in it.
	 */
	double *
	resolve(const ParameterBlockRef &ref)
	{
		switch (ref.kind) {
		case ParameterBlockRef::Kind::WorldGravity:
			return this->world_gravity.seeded ? this->world_gravity.vec.data() : nullptr;

		case ParameterBlockRef::Kind::ImuExtrinsics: {
			auto &block = this->imu_extrinsics;
			return block.seeded ? block.vec.data() : nullptr;
		}

		case ParameterBlockRef::Kind::DeviceKeyframe: {
			auto &block = this->keyframes[ref.ring_slot];
			return block.seeded ? block.vec.data() : nullptr;
		}

		case ParameterBlockRef::Kind::KeyframeImuBias: {
			auto &block = this->keyframe_imu_biases[ref.ring_slot];
			return block.seeded ? block.vec.data() : nullptr;
		}
		}

		assert(!"Unreachable");
		return nullptr;
	}

	/*!
	 * Freezes the block @p ref names at its current value as the point everything linearizes it at, and hands
	 * that point back.
	 *
	 * Null for a block that is not currently seeded, and for the states that outlive the window.
	 */
	const double *
	anchor(const ParameterBlockRef &ref)
	{
		switch (ref.kind) {
		/*
		 * The states that outlive the window are left to re-linearize where they are, and to be
		 * re-snapshotted as the prior's linearization point at every marginalization.
		 *
		 * Anchoring is only a good trade for a state that stays near its anchor. These are static parameters
		 * seeded once and solved for across the whole session, so a point picked at the first marginalization
		 * is one they spend the rest of the run moving away from, while every factor that touches them would
		 * go on linearizing about it.
		 *
		 * In `Optimization-based VINS: Consistency, Marginalization, and FEJ`
		 * https://pgeneva.com/downloads/papers/Chen2023IROS.pdf
		 * Chen et al. finds that biases and auxiliary variables are safe to re-linearize, "This analytical
		 * nullspace also shows that only orientation, position, velocity, and features affect the
		 * dimensionality, and therefore, there is no need to FEJ the biases or auxiliary variables".
		 */
		case ParameterBlockRef::Kind::WorldGravity:
		case ParameterBlockRef::Kind::ImuExtrinsics:
		case ParameterBlockRef::Kind::KeyframeImuBias: return nullptr;

		case ParameterBlockRef::Kind::DeviceKeyframe: return anchorBlock(this->keyframes[ref.ring_slot]);
		}

		assert(!"Unreachable");
		return nullptr;
	}

private:
	template <typename Block>
	static const double *
	anchorBlock(Block &block)
	{
		if (!block.seeded) {
			return nullptr;
		}

		block.anchor();

		return block.anchorData();
	}
};

/*!
 * The observation-derived world pose of the device at `keyframe`, or `false` if the keyframe holds no
 * observation of it.
 *
 * Where several cameras of the mosaic saw the device, the one with the most blobs wins: its PnP seed is the
 * best-conditioned of the set, and averaging across cameras would need a rotation mean this has no use for elsewhere.
 */
bool
observedDevicePoseLocked(const Keyframe &keyframe, xrt_pose &out_Tcv_world_device)
{
	const DeviceObservation *best = nullptr;

	for (uint32_t i = 0; i < keyframe.num_observations; i++) {
		const DeviceObservation &observation = keyframe.observations[i];

		if (best == nullptr || observation.num_points > best->num_points) {
			best = &observation;
		}
	}

	if (best == nullptr) {
		return false;
	}

	math_pose_transform(&best->Tcv_world_cam, &best->Tcv_cam_device_seed, &out_Tcv_world_device);

	return true;
}

/*!
 * Seeds the world-frame velocity of the device at keyframe age `keyframe_age`, whose own pose seed is
 * `Tcv_world_device`, by differencing the observation-derived positions of the nearest keyframe on either side that
 * also saw it.
 *
 * Zero is a poor seed: it disagrees with what the IMU preintegrated by the whole of the device's actual motion, and
 * the preintegration factor has to spend its first steps absorbing that before it can say anything about bias. A
 * difference of two PnP seeds is noisy, but it is centred on the right answer, which is all a seed has to be.
 */
Vector3d
seedVelocityLocked(const SensorFusion &fusion, uint32_t keyframe_age, const xrt_pose &Tcv_world_device)
{
	/*
	 * Age counts backwards from the newest keyframe, so the newer of any pair is the one with the smaller age.
	 * Both endpoints start collapsed onto the keyframe being seeded, which is what makes a one-sided difference
	 * fall out of the same arithmetic as a central one.
	 */
	const Keyframe &keyframe = fusion.keyframeLocked(keyframe_age);

	xrt_pose Tcv_world_device_newer = Tcv_world_device;
	xrt_pose Tcv_world_device_older = Tcv_world_device;
	timepoint_ns newer_timestamp_ns = keyframe.timestamp_ns;
	timepoint_ns older_timestamp_ns = keyframe.timestamp_ns;
	bool have_neighbour = false;

	for (uint32_t age = keyframe_age; age-- > 0;) {
		const Keyframe &newer = fusion.keyframeLocked(age);

		if (!observedDevicePoseLocked(newer, Tcv_world_device_newer)) {
			continue;
		}

		newer_timestamp_ns = newer.timestamp_ns;
		have_neighbour = true;
		break;
	}

	for (uint32_t age = keyframe_age + 1; age < fusion.num_keyframes; age++) {
		const Keyframe &older = fusion.keyframeLocked(age);

		if (!observedDevicePoseLocked(older, Tcv_world_device_older)) {
			continue;
		}

		older_timestamp_ns = older.timestamp_ns;
		have_neighbour = true;
		break;
	}

	// The only keyframe in the window that sees this device, so there is nothing to difference against.
	if (!have_neighbour) {
		return Vector3d::Zero();
	}

	const time_duration_ns dt_ns = newer_timestamp_ns - older_timestamp_ns;

	/*
	 * Keyframes closer together than the tolerance that groups an exposure are the same instant as far as this is
	 * concerned, and dividing by that interval turns blob noise into an arbitrarily large velocity.
	 */
	if (dt_ns < kKeyframeGroupingToleranceNs) {
		return Vector3d::Zero();
	}

	Vector3d velocity = (map_vec3(Tcv_world_device_newer.position).cast<double>() -
	                     map_vec3(Tcv_world_device_older.position).cast<double>()) /
	                    (static_cast<double>(dt_ns) * 1e-9);

	/*
	 * One bad PnP seed is enough to produce a velocity that leaves the solve worse off than starting it at rest.
	 * We really don't want devices flying off.
	 */
	if (velocity.norm() > kMaxSeedVelocityMetersPerSecond) {
		return Vector3d::Zero();
	}

	return velocity;
}

/*!
 * The RMS of the problem's residuals in standard deviations, recovered from a Ceres cost.
 *
 * Ceres reports cost as one half of the sum of the squared residuals, so the factor of two undoes that before the
 * mean. Dividing by the residual count is what makes the number comparable between solves: the window holds a
 * different set of keyframes and blobs every tick, and a raw cost moves with all of them.
 */
double
residualRmsSigma(double cost, int num_residuals)
{
	if (num_residuals <= 0) {
		return 0.0;
	}

	return std::sqrt((2.0 * cost) / static_cast<double>(num_residuals));
}

/*!
 * Stops the solve the moment its residuals reach @ref kTargetResidualRmsSigma, rather than letting it spend the rest
 * of the iteration budget polishing a fit that is already inside the noise.
 *
 * The threshold is held as a cost so that the check is a comparison rather than a square root per iteration. Nothing
 * here reads parameter state, which is what lets the solve run without `update_state_every_iteration`.
 */
class ResidualRmsTargetCallback final : public ceres::IterationCallback
{
public:
	ResidualRmsTargetCallback(int num_residuals, double target_rms_sigma)
	    /*
	     * The inverse of `residualRmsSigma`. A problem with no residuals gets a target no cost can meet, so an
	     * empty solve runs its course instead of being reported as an instant success.
	     */
	    : target_cost(num_residuals > 0
	                      ? 0.5 * static_cast<double>(num_residuals) * target_rms_sigma * target_rms_sigma
	                      : -1.0)
	{}

	ceres::CallbackReturnType
	operator()(const ceres::IterationSummary &summary) override
	{
		/*
		 * We always want to compute one full iteration so that it takes into account all cameras, not just the
		 * seed that is "good enough".
		 */
		if (summary.iteration < 2) {
			return ceres::SOLVER_CONTINUE;
		}

		/*
		 * Ceres carries the last accepted cost through an unsuccessful step, so this never mistakes a
		 * rejected trust region step for progress.
		 */
		if (summary.cost <= this->target_cost) {
			return ceres::SOLVER_TERMINATE_SUCCESSFULLY;
		}

		return ceres::SOLVER_CONTINUE;
	}

private:
	double target_cost;
};

/*!
 * The farthest the IMU may have carried the position from the last solve by the time it is held. Further than that is
 * the fusion running off rather than the device moving, and the solved position is held instead.
 */
constexpr double kUnseenHoldMaxCarryM = 0.3;

/*
 * Lying still while held, the gyro's own reading is its bias. The last solve's bias estimate can be off: a headset put
 * down out of view turned 2 degrees every 10 s on it while its gyro read 0.45 degrees. A window of a second counts as
 * lying still when its mean is no larger than the bias left after factory calibration (0.04-0.09 degrees a second in
 * recordings), the accelerometer is as quiet as lying still (0.045-0.075 m/s^2), and the means of its 50 ms blocks
 * stay within a narrow range: lying down they spanned 0.19-0.36 degrees a second, worn on a head held as still as it
 * could be 1.35-2.2 (the gyro's noise alone does not tell those apart). Kept 10 minutes for later holds.
 */
constexpr timepoint_ns kRestWindowNs = U_TIME_1S_IN_NS;
constexpr uint32_t kRestMinSamples = 500;
constexpr timepoint_ns kRestBlockNs = 50 * U_TIME_1MS_IN_NS;
constexpr uint32_t kRestMinBlockSamples = 20;
constexpr uint32_t kRestMinBlocks = 15;
constexpr double kRestBlockRangeRadS = 0.5 * M_PI / 180.0;
constexpr double kRestGyroMeanRadS = 0.15 * M_PI / 180.0;
constexpr double kRestAccelStdMS2 = 0.12;
constexpr timepoint_ns kRestBiasKeepNs = static_cast<timepoint_ns>(10 * 60) * U_TIME_1S_IN_NS;

/*!
 * The longest a single gyro sample turns the held orientation for. Samples come a millisecond apart; a longer step is
 * a gap in them (a fusion that starts over drops the samples it had), and stretching one reading over it would turn
 * the view by however fast the device happened to turn at that one moment.
 */
constexpr timepoint_ns kUnseenHoldMaxStepNs = 20 * U_TIME_1MS_IN_NS;

//! How far back a hold that fell behind the IMU buffer turns from: the newest samples it still holds (it holds 5 s).
constexpr timepoint_ns kUnseenHoldRecollectNs = static_cast<timepoint_ns>(4500) * U_TIME_1MS_IN_NS;

/*
 * The clock a solve's correction is taken in on: the monotonic one, or the recording's in a replay, which runs at any
 * speed: on the monotonic clock its scores depended on how fast the machine happened to run it (the same build, 0.3 mm at
 * the median), which no live session does.
 */
static std::atomic<timepoint_ns> g_blend_clock_ns{0};

static timepoint_ns
blendNowNs()
{
	const timepoint_ns replay_ns = g_blend_clock_ns.load(std::memory_order_relaxed);
	return replay_ns != 0 ? replay_ns : static_cast<timepoint_ns>(os_monotonic_get_ns());
}


//! What is left at @p now_ns of a blend offset set at @p set_ns.
static xrt_vec3
decayedBlendOffset(const xrt_vec3 &offset, timepoint_ns set_ns, timepoint_ns now_ns, bool head)
{
	const int64_t head_ms = debug_get_num_option_sensor_fusion_head_blend_ms();
	const int64_t ms = head && head_ms >= 0 ? head_ms : debug_get_num_option_sensor_fusion_blend_ms();
	const double tau_ns = static_cast<double>(ms) * U_TIME_1MS_IN_NS;
	if (tau_ns <= 0.0 || set_ns == 0) {
		return xrt_vec3{0.0f, 0.0f, 0.0f};
	}
	const double factor = std::exp(-static_cast<double>(std::max<timepoint_ns>(now_ns - set_ns, 0)) / tau_ns);
	return offset * static_cast<float>(factor);
}

extern "C" void *
thread_runner(void *ptr)
{
	SensorFusion *fusion = static_cast<SensorFusion *>(ptr);

	std::vector<constellation::CameraSample> pending;

	// Reserve the maximum amount of samples up front, so we don't keep allocating over time
	pending.reserve(kMaxQueuedCameraSamples);

	const timepoint_ns exposure_wait_ns =
	    static_cast<timepoint_ns>(debug_get_num_option_sensor_fusion_exposure_wait_ms()) * U_TIME_1MS_IN_NS;
	// Camera samples taken in while the solve waited for the rest of their exposure.
	bool deferred_input = false;
	// When the wait for the rest of the exposure gives up, on the monotonic clock; 0 while not waiting.
	timepoint_ns exposure_deadline_ns = 0;

	os_thread_helper_lock(&fusion->thread);
	while (os_thread_helper_is_running_locked(&fusion->thread)) {
		if (fusion->sample_queue.empty() && !fusion->absent_wake_pending) {
			if (exposure_deadline_ns != 0 && !fusion->deterministic) {
				// The condition variable runs on the realtime clock.
				const timepoint_ns left_ns = MAX(exposure_deadline_ns - os_monotonic_get_ns(), 0);
				struct timespec until;
				clock_gettime(CLOCK_REALTIME, &until);
				const timepoint_ns until_ns =
				    static_cast<timepoint_ns>(until.tv_sec) * U_TIME_1S_IN_NS + until.tv_nsec + left_ns;
				until.tv_sec = static_cast<time_t>(until_ns / U_TIME_1S_IN_NS);
				until.tv_nsec = static_cast<long>(until_ns % U_TIME_1S_IN_NS);
				pthread_cond_timedwait(&fusion->thread.cond, &fusion->thread.mutex, &until);
			} else {
				os_thread_helper_wait_locked(&fusion->thread);
			}

			// Shutdown wakes us the same way work does, so just exit out if we're no longer supposed to run
			if (!os_thread_helper_is_running_locked(&fusion->thread)) {
				break;
			}
		}

		/*
		 * One swap rather than a pop per sample, and it leaves the queue empty before any of the work below
		 * starts, so a camera thread pushing into it never waits behind the fold.
		 */
		pending.clear();
		// Swap while we have it locked
		std::swap(pending, fusion->sample_queue);
		fusion->busy = true;
		fusion->absent_wake_pending = false;

		/*
		 * Camera samples are the only thing a solve is worth running for. A pass with none of them was woken
		 * by pushImuSample() to unpark a preintegration, and only needs to get as far as integrating it.
		 */
		const bool have_new_input = !pending.empty() || deferred_input;

		for (const auto &sample : pending) {
			fusion->processCameraSampleLocked(sample);
		}

		/*
		 * Solve an exposure once all of it is in: its samples arrive from each camera's thread, and solved in
		 * between, the newest keyframe fits the camera that came first, then jumps when the next one lands.
		 * Waited on only for a camera that saw the device in the exposure before, and only briefly, the output
		 * runs on from the last solve on the IMU meanwhile.
		 */
		if (have_new_input && exposure_wait_ns > 0 && fusion->newestKeyframeMissingCameraLocked()) {
			const timepoint_ns now_ns = os_monotonic_get_ns();
			if (exposure_deadline_ns == 0) {
				exposure_deadline_ns = now_ns + exposure_wait_ns;
			}
			if (fusion->deterministic || now_ns < exposure_deadline_ns) {
				deferred_input = true;
				fusion->busy = false;
				continue;
			}
		}
		deferred_input = false;
		exposure_deadline_ns = 0;

		if (fusion->tickLocked(have_new_input)) {
			fusion->runFusionLocked();
		}

		fusion->busy = false;
	}
	os_thread_helper_unlock(&fusion->thread);

	return nullptr;
}

//! Does a single IMU sample integration and updates the passed state parameters
static void
integrateOnce(timepoint_ns &pose_ns,
              const xrt_imu_sample &sample,
              Vector3d &T_world_device,
              Quaterniond &Q_world_device,
              Vector3d &world_velocity,
              const Vector3d &gravity_vec,
              const Vector3d &accel_bias,
              const Vector3d &gyro_bias,
              const Vector3d &accel_scale)
{
	double dt = time_ns_to_s(sample.timestamp_ns - pose_ns);
	// @todo: Handle this properly
	// assert(dt >= 0);
	dt = MAX(0.0, dt);

	Vector3d cur_accel = (map_vec3_f64(sample.accel_m_s2) - accel_bias).cwiseProduct(accel_scale);
	auto cur_gyro = map_vec3_f64(sample.gyro_rad_secs) - gyro_bias;

	auto world_accel = Q_world_device * cur_accel;

	// Cancel out the force of gravity that is being applied
	world_accel += gravity_vec;

	T_world_device += (world_velocity * dt) + (0.5 * world_accel * dt * dt);
	world_velocity += world_accel * dt;

	Q_world_device *= quat_exp_so3(cur_gyro * dt);

	pose_ns = sample.timestamp_ns;
}

static void
integrateToTimestampHistory(const double world_gravity_mag,
                            const timepoint_ns solve_time_ns,
                            const xrt_pose &Tcv_world_device_solve,
                            const xrt_vec3_f64 &solve_world_velocity,
                            const xrt_vec3_f64 &solve_accel_bias,
                            const xrt_vec3_f64 &solve_gyro_bias,
                            const xrt_vec3_f64 &solve_accel_scale,
                            const std::span<const xrt_imu_sample> imu_samples,
                            m_relation_history *relation_history)
{
	assert(imu_samples.size() > 0);

	const Vector3d gravity_vec = {0, world_gravity_mag, 0};

	timepoint_ns pose_ns = solve_time_ns;
	Vector3d T_world_device = map_vec3(Tcv_world_device_solve.position).cast<double>();
	Quaterniond Q_world_device = map_quat(Tcv_world_device_solve.orientation).cast<double>();

	const auto accel_bias = map_vec3_f64(solve_accel_bias);
	const auto gyro_bias = map_vec3_f64(solve_gyro_bias);
	const auto accel_scale = map_vec3_f64(solve_accel_scale);

	Vector3d world_velocity = map_vec3_f64(solve_world_velocity);
	for (const auto &sample : imu_samples) {
		integrateOnce(pose_ns,        //
		              sample,         //
		              T_world_device, //
		              Q_world_device, //
		              world_velocity, //
		              gravity_vec,    //
		              accel_bias,     //
		              gyro_bias,      //
		              accel_scale);   //

		// Normalize the orientation
		Q_world_device.normalize();

		xrt_space_relation relation = {
		    .relation_flags = static_cast<xrt_space_relation_flags>(
		        XRT_SPACE_RELATION_ORIENTATION_VALID_BIT | XRT_SPACE_RELATION_POSITION_VALID_BIT |
		        XRT_SPACE_RELATION_LINEAR_VELOCITY_VALID_BIT | XRT_SPACE_RELATION_ANGULAR_VELOCITY_VALID_BIT |
		        XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT | XRT_SPACE_RELATION_POSITION_TRACKED_BIT),
		    .pose = XRT_POSE_IDENTITY,
		    .linear_velocity = XRT_VEC3_ZERO,
		    .angular_velocity = XRT_VEC3_ZERO,
		};
		map_vec3(relation.pose.position) = T_world_device.cast<float>();
		map_quat(relation.pose.orientation) = Q_world_device.cast<float>();
		map_vec3(relation.linear_velocity) = world_velocity.cast<float>();
		map_vec3(relation.angular_velocity) =
		    (Q_world_device * (map_vec3_f64(sample.gyro_rad_secs) - gyro_bias)).cast<float>();

		m_relation_history_push(relation_history, &relation, pose_ns);
	}
}

static void
integrateToTimestamp(const double world_gravity_mag,
                     const timepoint_ns solve_time_ns,
                     const xrt_pose &Tcv_world_device_solve,
                     const xrt_vec3_f64 &solve_world_velocity,
                     const xrt_vec3_f64 &solve_accel_bias,
                     const xrt_vec3_f64 &solve_gyro_bias,
                     const xrt_vec3_f64 &solve_accel_scale,
                     const std::span<const xrt_imu_sample> imu_samples,
                     const std::optional<xrt_imu_sample> &first_imu_sample_after,
                     xrt_space_relation &relation)
{
	assert(imu_samples.size() > 0);

	Vector3d gravity_vec = {0, world_gravity_mag, 0};

	timepoint_ns pose_ns = solve_time_ns;
	Vector3d T_world_device = map_vec3(Tcv_world_device_solve.position).cast<double>();
	Quaterniond Q_world_device = map_quat(Tcv_world_device_solve.orientation).cast<double>();

	const auto accel_bias = map_vec3_f64(solve_accel_bias);
	const auto gyro_bias = map_vec3_f64(solve_gyro_bias);
	const auto accel_scale = map_vec3_f64(solve_accel_scale);

	xrt_imu_sample end_sample = first_imu_sample_after.value_or(imu_samples.back());

	Vector3d world_velocity = map_vec3_f64(solve_world_velocity);
	for (const auto &sample : imu_samples) {
		integrateOnce(pose_ns,        //
		              sample,         //
		              T_world_device, //
		              Q_world_device, //
		              world_velocity, //
		              gravity_vec,    //
		              accel_bias,     //
		              gyro_bias,      //
		              accel_scale);   //
	}

	// Normalize the orientation
	Q_world_device.normalize();

	relation = {
	    .relation_flags = static_cast<xrt_space_relation_flags>(
	        XRT_SPACE_RELATION_ORIENTATION_VALID_BIT | XRT_SPACE_RELATION_POSITION_VALID_BIT |
	        XRT_SPACE_RELATION_LINEAR_VELOCITY_VALID_BIT | XRT_SPACE_RELATION_ANGULAR_VELOCITY_VALID_BIT |
	        XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT | XRT_SPACE_RELATION_POSITION_TRACKED_BIT),
	    .pose = XRT_POSE_IDENTITY,
	    .linear_velocity = XRT_VEC3_ZERO,
	    .angular_velocity = XRT_VEC3_ZERO,
	};
	map_vec3(relation.pose.position) = T_world_device.cast<float>();
	map_quat(relation.pose.orientation) = Q_world_device.cast<float>();
	map_vec3(relation.linear_velocity) = world_velocity.cast<float>();
	map_vec3(relation.angular_velocity) =
	    (Q_world_device * (map_vec3_f64(end_sample.gyro_rad_secs) - gyro_bias)).cast<float>();
}

}; // namespace

namespace xrt::tracking::constellation::optimizer::sensor_fusion {

void
sensorFusionSetReplayClock(timepoint_ns now_ns)
{
	g_blend_clock_ns.store(now_ns, std::memory_order_relaxed);
}

/*
 *
 * SensorFusionProblem
 *
 */

struct SensorFusionProblem
{
	ParameterBlocks parameter_blocks;

	/*!
	 * The camera losses, keyed by the residual count they were sized for. Borrowed by the problem rather than
	 * owned by it, so they have to outlive it.
	 */
	std::map<int, ceres::HuberLoss> camera_losses;
	std::map<int, ceres::HuberLoss> epipolar_losses;

	ceres::Problem problem;

	QuaternionManifold quaternion_manifold;
	PoseWithVelocityManifold pose_with_velocity_manifold;

	/*!
	 * The ring slot each keyframe age mapped to when the snapshot was taken, so that the solved blocks can be
	 * found again after the lock has been dropped. Only meaningful for ages below `snapshot.keyframes.size()`.
	 */
	std::array<uint32_t, kSlidingWindowSize> snapshot_block_idx{};

	//! The marginalization prior for the device.
	MarginalizationPrior prior{};

	/*!
	 * Counts builds, so the marginalization lists can be tied to the build that filled them.
	 * Zero before the first.
	 */
	uint64_t build_generation{0};

	/*!
	 * Set once an eviction has marginalized against the current problem, and cleared by the next build.
	 *
	 * An eviction folds part of this problem into a prior that the problem itself does not hold, and consumes that
	 * slot's lists. A second eviction against the same problem would build its prior without the first one, losing
	 * everything it carried, and once the ring wraps it would fold a slot's residuals a second time.
	 * @ref SensorFusion::pushKeyframeLocked rebuilds before evicting whenever this is set.
	 */
	bool marginalization_lists_stale{false};

	SensorFusionProblem()
	    : parameter_blocks(),           //
	      quaternion_manifold(),        //
	      pose_with_velocity_manifold() //
	{}

	/*!
	 * The ambient size a block of this kind is added with.
	 *
	 * A prior outlives the pointer it was built from, so recovering the size a block later has to go through
	 * what the block *is*. @ref addParameterBlockLocked checks the parameter passes against this.
	 */
	static int
	ambientSizeForKind(ParameterBlockRef::Kind kind)
	{
		switch (kind) {
		case ParameterBlockRef::Kind::WorldGravity: return WorldGravity<double>::kNumParameters;
		case ParameterBlockRef::Kind::ImuExtrinsics: return ImuExtrinsics<double>::kNumParameters;
		case ParameterBlockRef::Kind::DeviceKeyframe: return PoseWithVelocity<double>::kNumParameters;
		case ParameterBlockRef::Kind::KeyframeImuBias: return ImuBias<double>::kNumParameters;
		}

		assert(!"Unreachable");
		return 0;
	}

	//! The manifold a block of this kind is added with, or null for one that lives in a plain Euclidean space.
	ceres::Manifold *
	manifoldForKind(ParameterBlockRef::Kind kind)
	{
		switch (kind) {
		case ParameterBlockRef::Kind::WorldGravity: return nullptr;
		case ParameterBlockRef::Kind::ImuExtrinsics: return &this->quaternion_manifold;
		case ParameterBlockRef::Kind::DeviceKeyframe: return &this->pose_with_velocity_manifold;
		case ParameterBlockRef::Kind::KeyframeImuBias: return nullptr;
		}

		assert(!"Unreachable");
		return nullptr;
	}

	/*!
	 * Wraps @p cost so its jacobians are taken at the anchored linearization points of @p anchors.
	 *
	 * The blocks have to be given in the order @p cost takes them, which is the order they are handed to
	 * `AddResidualBlock` below.
	 */
	static ceres::CostFunction *
	anchorJacobians(ceres::CostFunction *cost, std::vector<FirstEstimateJacobianCostFunction::Anchor> anchors)
	{
		return new FirstEstimateJacobianCostFunction(cost, std::move(anchors));
	}

	/*!
	 * Adds a parameter block and records what it is, so that marginalization can name it again once the pointer
	 * on its own is no longer valid.
	 *
	 * Every block in the problem goes in through here. A block added behind its back would be one a residual can
	 * reach and @ref ParameterBlocks::block_refs cannot explain, which is exactly the case marginalization has no
	 * way to handle, anyway.
	 */
	void
	addParameterBlockLocked(double *values, int size, ceres::Manifold *manifold, const ParameterBlockRef &ref)
	{
		// A prior rebuilds its factor from the kind alone, so the two have to agree about every block.
		assert(size == ambientSizeForKind(ref.kind));
		assert(manifold == this->manifoldForKind(ref.kind));

		if (manifold != nullptr) {
			this->problem.AddParameterBlock(values, size, manifold);
		} else {
			this->problem.AddParameterBlock(values, size);
		}

		this->parameter_blocks.block_refs.insert_or_assign(values, ref);
	}

	//! Throws the prior away, for the cases where what it was linearized around has stopped being true.
	void
	invalidatePriorLocked()
	{
		auto &prior = this->prior;

		prior.valid = false;
		prior.blocks.clear();
		prior.residual = nullptr;
	}

	/*!
	 * Whether the build that is computing @p device_keyframe_mask is going to instantiate the block @p ref
	 * names.
	 *
	 * Mirrors the conditions the parameter passes below actually add blocks under, so the two cannot disagree
	 * about which states exist.
	 */
	static bool
	blockWillBeInstantiatedLocked(const SensorFusion &fusion,
	                              uint32_t device_keyframe_mask,
	                              const ParameterBlockRef &ref)
	{
		switch (ref.kind) {
		case ParameterBlockRef::Kind::WorldGravity:
			// Added unconditionally, every build.
			return true;

		case ParameterBlockRef::Kind::ImuExtrinsics:
			// Added for any device holding at least one state in the window.
			return device_keyframe_mask != 0;

		case ParameterBlockRef::Kind::DeviceKeyframe:
		case ParameterBlockRef::Kind::KeyframeImuBias: {
			uint32_t age = 0;
			if (!fusion.keyframeAgeForIdxLocked(ref.ring_slot, age)) {
				// The keyframe that held this slot has fallen out of the window entirely.
				return false;
			}

			return (device_keyframe_mask & (1u << age)) != 0;
		}
		}

		assert(!"Unreachable");
		return false;
	}

	/*!
	 * Discards the prior unless this build is going to instantiate every block it was linearized around.
	 */
	void
	dropPriorIfBlocksMissingLocked(const SensorFusion &fusion, uint32_t device_keyframe_mask)
	{
		auto &prior = this->prior;

		if (!prior.valid) {
			return;
		}

		for (const MarginalizationPrior::Block &block : prior.blocks) {
			const ParameterBlockRef &ref = block.ref;

			if (blockWillBeInstantiatedLocked(fusion, device_keyframe_mask, ref)) {
				continue;
			}

			SF_DEBUG((&fusion),
			         "Marginalization prior names a block (kind %d, slot %u) this build does "
			         "not instantiate, dropping the prior.",
			         static_cast<int>(ref.kind), ref.ring_slot);

			this->invalidatePriorLocked();
			break;
		}
	}

	/*!
	 * Whether the device's prior is one this build is going to add, and it is a distribution over the block that
	 * @p kind and @p ring_slot name.
	 *
	 * Only meaningful once the prior pass has run, which is why that pass goes first.
	 */
	bool
	priorNamesBlockLocked(ParameterBlockRef::Kind kind, uint32_t ring_slot) const
	{
		if (!this->prior.valid) {
			return false;
		}

		for (const MarginalizationPrior::Block &block : this->prior.blocks) {
			if (block.ref.kind == kind && block.ref.ring_slot == ring_slot) {
				return true;
			}
		}

		return false;
	}

	/*!
	 * Releases the anchor of every keyframe state the prior does not cover.
	 */
	void
	releaseAnchorsOutsidePriorLocked()
	{
		for (uint32_t slot = 0; slot < kSlidingWindowSize; slot++) {
			if (this->priorNamesBlockLocked(ParameterBlockRef::Kind::DeviceKeyframe, slot)) {
				continue;
			}

			this->parameter_blocks.keyframes[slot].releaseAnchor();
		}
	}

	/*!
	 * The Huber loss for a camera factor carrying `num_residuals` residuals, allocating it on first use.
	 */
	ceres::LossFunction &
	cameraLossForResidualCount(int num_residuals)
	{
		const auto it = this->camera_losses.find(num_residuals);
		if (it != this->camera_losses.end()) {
			return it->second;
		}

		const double dof = static_cast<double>(num_residuals);
		const double threshold =
		    std::sqrt(dof + (debug_get_float_option_sensor_fusion_camera_huber() * std::sqrt(2.0 * dof)));

		return this->camera_losses.try_emplace(num_residuals, threshold).first->second;
	}

	ceres::LossFunction &
	epipolarLossForResidualCount(int num_residuals)
	{
		const auto it = this->epipolar_losses.find(num_residuals);
		if (it != this->epipolar_losses.end()) {
			return it->second;
		}

		const double dof = static_cast<double>(num_residuals);
		const double threshold =
		    std::sqrt(dof + (debug_get_float_option_sensor_fusion_touch_epipolar_huber() * std::sqrt(2.0 * dof)));

		return this->epipolar_losses.try_emplace(num_residuals, threshold).first->second;
	}

	/*!
	 * Rebuilds the problem from the window. Call with `fusion`'s lock held.
	 *
	 * @return `true` when the problem has something to solve. A window that observes no tracked device produces
	 *         nothing but the constant gravity block, and handing that to Ceres is pure overhead.
	 */
	bool
	buildLocked(SensorFusion &fusion)
	{
		ceres::Problem::Options options{};
		options.manifold_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
		options.loss_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
		options.enable_fast_removal = true;

		this->problem = ceres::Problem(options);

		// A fresh problem, so the next eviction has a whole build to marginalize against again.
		this->build_generation += 1;
		this->marginalization_lists_stale = false;

		ParameterBlocks &blocks = this->parameter_blocks;

		/*
		 * Parameters
		 */

		// Clear all the old parameter blocks
		for (auto &parameter_blocks : blocks.per_keyframe_marginalization_parameters) {
			parameter_blocks.clear();
		}

		/*
		 * The pointers these mapped belonged to the problem that was just thrown away. They are refilled as the
		 * blocks go back in below.
		 */
		blocks.block_refs.clear();

		// World gravity
		{
			// Seed before adding as parameter
			if (!blocks.world_gravity.seeded) {
				// @todo Pull the calibrated world gravity from the rig calibration
				WorldGravity<double>().pack(blocks.world_gravity.seedVec());
			}

			this->addParameterBlockLocked(blocks.world_gravity.data(),          //
			                              WorldGravity<double>::kNumParameters, //
			                              nullptr,                              //
			                              {ParameterBlockRef::Kind::WorldGravity, 0});

			if constexpr (kOptimizeWorldGravity) {
				/*
				 * Gravity varies by a few tenths of a percent over latitude and altitude, so a solve
				 * that wants more than a percent is using it to absorb something else. This keeps it a
				 * free parameter without letting it become a fudge factor.
				 */
				problem.SetParameterLowerBound(blocks.world_gravity.data(),
				                               WorldGravity<double>::kGravityMagIndex, kMinGravity);
				problem.SetParameterUpperBound(blocks.world_gravity.data(),
				                               WorldGravity<double>::kGravityMagIndex, kMaxGravity);
			} else {
				// Stays at whatever it was seeded with, and the IMU factors read it as a constant.
				problem.SetParameterBlockConstant(blocks.world_gravity.data());
			}
		}

		/*
		 * Which keyframe ages hold a state for the device, as a bit per age.
		 */
		static_assert(kSlidingWindowSize <= 32, "the device state masks have a bit per keyframe age");
		uint32_t keyframe_mask = 0;

		auto &device = fusion.device;

		for (uint32_t age = 0; (age + 1) < fusion.num_keyframes; age++) {
			const auto &preintegration = fusion.preintegrationLocked(age);

			// Skip preintegrations that have no real data
			if (preintegration.state == DevicePreintegrationState::Dirty ||
			    preintegration.state == DevicePreintegrationState::Empty) {
				continue;
			}

			/*
			 * Both ends of a usable interval observe the device, so this never marks a keyframe
			 * that holds no observation of it.
			 */
			keyframe_mask |= 1u << age;
			keyframe_mask |= 1u << (age + 1);
		}

		/*
		 * The keyframe masks are now final, so we can drop the prior if we're now missing something the prior
		 * *was* referencing.
		 */
		this->dropPriorIfBlocksMissingLocked(fusion, keyframe_mask);

		if (keyframe_mask != 0) {
			auto &imu_extrinsics_block = blocks.imu_extrinsics;

			if (!imu_extrinsics_block.seeded) {
				ImuExtrinsics<double>(map_quat(fusion.device.latest_Qcv_imu_model).cast<double>())
				    .pack(imu_extrinsics_block.seedVec());
			}

			// IMU extrinsics
			this->addParameterBlockLocked(imu_extrinsics_block.data(),                  //
			                              ImuExtrinsics<double>::kNumParameters,        //
			                              &this->quaternion_manifold,                   //
			                              {ParameterBlockRef::Kind::ImuExtrinsics, 0}); //
			if (debug_get_bool_option_sensor_fusion_fixed_imu_extrinsics()) {
				problem.SetParameterBlockConstant(imu_extrinsics_block.data());
			}

			// Add one device keyframe for each state the IMU chain reaches
			auto &device_keyframe_blocks = blocks.keyframes;
			for (uint32_t keyframe_age = 0; keyframe_age < fusion.num_keyframes; keyframe_age++) {
				const auto &keyframe = fusion.keyframeLocked(keyframe_age);
				const auto keyframe_idx = fusion.keyframeIdxLocked(keyframe_age);

				auto &keyframe_block = device_keyframe_blocks[keyframe_idx];
				auto &imu_bias_block = blocks.keyframe_imu_biases[keyframe_idx];

				if ((keyframe_mask & (1u << keyframe_age)) == 0) {
					// This keyframe is not in the solve
					continue;
				}

				if (!imu_bias_block.seeded) {
					ImuBias<double>(map_vec3_f64(device.latest_accel_bias),
					                map_vec3_f64(device.latest_gyro_bias),
					                map_vec3_f64(device.latest_accel_scale))
					    .pack(imu_bias_block.seedVec());
				}

				// IMU bias for this keyframe
				this->addParameterBlockLocked(                 //
				    imu_bias_block.data(),                     //
				    ImuBias<double>::kNumParameters,           //
				    nullptr,                                   //
				    {ParameterBlockRef::Kind::KeyframeImuBias, //
				     static_cast<uint32_t>(keyframe_idx)});    //
				blocks.per_keyframe_marginalization_parameters[keyframe_idx].push_back(
				    imu_bias_block.data());

				// Set the bounds
				for (int i = 0; i < 3; i++) {
					problem.SetParameterLowerBound(imu_bias_block.data(),
					                               ImuBias<double>::kAccelScaleIndex + i,
					                               kMinAccelScale);
					problem.SetParameterUpperBound(imu_bias_block.data(),
					                               ImuBias<double>::kAccelScaleIndex + i,
					                               kMaxAccelScale);

					problem.SetParameterLowerBound(imu_bias_block.data(),
					                               ImuBias<double>::kAccelBiasIndex + i,
					                               -kMaxAccelBias);
					problem.SetParameterUpperBound(
					    imu_bias_block.data(), ImuBias<double>::kAccelBiasIndex + i, kMaxAccelBias);

					problem.SetParameterLowerBound(
					    imu_bias_block.data(), ImuBias<double>::kGyroBiasIndex + i, -kMaxGyroBias);
					problem.SetParameterUpperBound(
					    imu_bias_block.data(), ImuBias<double>::kGyroBiasIndex + i, kMaxGyroBias);
				}

				if (!keyframe_block.seeded) {
					xrt_pose Tcv_world_device;
					if (observedDevicePoseLocked(keyframe, Tcv_world_device)) {
						const Vector3d velocity =
						    seedVelocityLocked(fusion, keyframe_age, Tcv_world_device);

						xrt_pose Tcv_device_imu = {
						    .orientation = fusion.device.latest_Qcv_imu_model,
						    .position = XRT_VEC3_ZERO,
						};
						math_pose_invert(&Tcv_device_imu, &Tcv_device_imu);

						xrt_pose Tcv_world_imu;
						math_pose_transform(&Tcv_world_device, &Tcv_device_imu, &Tcv_world_imu);

						// Seed the pose
						PoseWithVelocity<double>(Tcv_world_imu, velocity)
						    .pack(keyframe_block.seedVec());
					}
				}

				// Pose
				this->addParameterBlockLocked(                //
				    keyframe_block.data(),                    //
				    PoseWithVelocity<double>::kNumParameters, //
				    &this->pose_with_velocity_manifold,       //
				    {ParameterBlockRef::Kind::DeviceKeyframe, //
				     static_cast<uint32_t>(keyframe_idx)});   //
				blocks.per_keyframe_marginalization_parameters[keyframe_idx].push_back(
				    keyframe_block.data());
			}
		}

		/*
		 * Residuals
		 */

		// Clear all the old residual blocks
		for (auto &keyframe_residual_blocks : blocks.keyframe_marginalization_residuals) {
			keyframe_residual_blocks.clear();
		}

		// Both lists of every slot are now empty, and everything added to them from here on belongs to this
		// build.
		blocks.marginalization_list_generation.fill(this->build_generation);

		// Marginalization priors
		auto &prior = this->prior;

		// Whatever id it held belonged to the problem that was just thrown away.
		prior.residual = nullptr;

		if (prior.valid) {
			std::vector<double *> prior_parameters;
			std::vector<MarginalizationPriorCostFunction::Block> prior_blocks;
			prior_parameters.reserve(prior.blocks.size());
			prior_blocks.reserve(prior.blocks.size());

			/*
			 * The oldest keyframe the prior reaches, so that it is folded into the next marginalization at
			 * the same point the residuals it was built from would have been.
			 */
			uint32_t oldest_age = 0;
			bool has_keyframe_block = false;

			for (const MarginalizationPrior::Block &block : prior.blocks) {
				double *values = blocks.resolve(block.ref);

				/*
				 * dropPriorIfBlocksMissingLocked() has already thrown away any prior naming a block
				 * this build does not instantiate, and the parameter passes seed a block before adding
				 * it.
				 */
				assert(values != nullptr);
				if (values == nullptr) {
					this->invalidatePriorLocked();
					break;
				}

				prior_parameters.push_back(values);
				prior_blocks.push_back(
				    {block.linearization_point, this->manifoldForKind(block.ref.kind)});

				const bool per_keyframe = block.ref.kind == ParameterBlockRef::Kind::DeviceKeyframe ||
				                          block.ref.kind == ParameterBlockRef::Kind::KeyframeImuBias;

				uint32_t age = 0;
				if (per_keyframe && fusion.keyframeAgeForIdxLocked(block.ref.ring_slot, age) &&
				    (!has_keyframe_block || age > oldest_age)) {
					// Age counts backwards from the newest keyframe, so the oldest is the largest.
					oldest_age = age;
					has_keyframe_block = true;
				}
			}

			prior.residual = problem.AddResidualBlock(
			    new MarginalizationPriorCostFunction(prior.j, prior.e0, std::move(prior_blocks)), //
			    nullptr,                                                                          //
			    prior_parameters);                                                                //

			/*
			 * A prior over nothing but states the window cannot move out from under has no keyframe to be
			 * folded in at. Nothing can invalidate it either, so it rides along until it is replaced.
			 */
			if (has_keyframe_block) {
				blocks.keyframe_marginalization_residuals[fusion.keyframeIdxLocked(oldest_age)]
				    .push_back(prior.residual);
			}
		}

		/*
		 * The prior is final for this build, so any anchor it no longer covers goes before a factor can pick it
		 * up.
		 */
		this->releaseAnchorsOutsidePriorLocked();

		/*
		 * LED residuals, one factor per observation with every LED correspondence of it stacked in, so that
		 * the loss applies to the observation as a whole.
		 */
		for (uint32_t keyframe_age = 0; keyframe_age < fusion.num_keyframes; keyframe_age++) {
			const auto &keyframe = fusion.keyframeLocked(keyframe_age);

			/*
			 * When multiple cameras see a small constellation (Touch) on the same exposure, any
			 * transverse/epipolar rig calibration mismatch between their viewing rays cannot be absorbed
			 * by translation alone. Without accounting for that irreducible epipolar spread, tight 0.16 px
			 * LED residuals on opposite sides of the ring create a large torque that twists the fused
			 * orientation away from all cameras and drives accelerometer bias to its clamp.
			 */
			std::array<double, XRT_TRACKING_MAX_CAMS> epipolar_sigma_px{};
			std::array<bool, XRT_TRACKING_MAX_CAMS> epipolar_use_huber{};
			const double epipolar_scale =
			    !fusion.head ? debug_get_float_option_sensor_fusion_touch_epipolar_sigma() : 0.0;
			const double epipolar_huber =
			    !fusion.head ? debug_get_float_option_sensor_fusion_touch_epipolar_huber() : 0.0;
			if ((epipolar_scale > 0.0 || epipolar_huber > 0.0) && keyframe.num_observations >= 2 &&
			    (keyframe_mask & (1u << keyframe_age)) != 0) {
				std::array<Vector3d, XRT_TRACKING_MAX_CAMS> cam_pos{};
				std::array<Vector3d, XRT_TRACKING_MAX_CAMS> ray_dir{};
				std::array<double, XRT_TRACKING_MAX_CAMS> ray_dist{};
				Eigen::Matrix3d A = Eigen::Matrix3d::Zero();
				Vector3d b = Vector3d::Zero();
				uint32_t valid_rays = 0;

				for (uint32_t obs_i = 0; obs_i < keyframe.num_observations; obs_i++) {
					const auto &obs = keyframe.observations[obs_i];
					xrt_vec3 p_world_f;
					math_pose_transform_point(&obs.Tcv_world_cam, &obs.Tcv_cam_device_seed.position,
					                          &p_world_f);
					const Vector3d c_i = map_vec3(obs.Tcv_world_cam.position).cast<double>();
					const Vector3d d_i = map_vec3(p_world_f).cast<double>() - c_i;
					const double dist = d_i.norm();
					if (dist < 0.05) {
						continue;
					}
					const Vector3d u_i = d_i / dist;
					const Eigen::Matrix3d P = Eigen::Matrix3d::Identity() - (u_i * u_i.transpose());
					cam_pos[obs_i] = c_i;
					ray_dir[obs_i] = u_i;
					ray_dist[obs_i] = dist;
					A += P;
					b += P * c_i;
					valid_rays++;
				}

				if (valid_rays >= 2) {
					Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(A);
					if (eig.info() == Eigen::Success && eig.eigenvalues().minCoeff() > 1e-3) {
						const Vector3d p_star = A.ldlt().solve(b);
						const double deadzone_px =
						    debug_get_float_option_sensor_fusion_touch_epipolar_deadzone_px();
						for (uint32_t obs_i = 0; obs_i < keyframe.num_observations; obs_i++) {
							if (ray_dist[obs_i] < 0.05) {
								continue;
							}
							const auto &obs = keyframe.observations[obs_i];
							const auto &cam = fusion.cameras[keyframe.mosaic_idx][obs.camera_idx];
							const t_camera_model_params &dist_model =
							    kOptimizeUndistortedPoints ? cam.params.calib_pinhole
							                               : cam.params.calib_true;
							const double f_px = 0.5 * (dist_model.fx + dist_model.fy);
							const Vector3d delta = p_star - cam_pos[obs_i];
							const Vector3d perp = delta - (delta.dot(ray_dir[obs_i]) * ray_dir[obs_i]);
							const double raw_epipolar_px =
							    (perp.norm() / std::max(0.1, ray_dist[obs_i])) * f_px;
							if (raw_epipolar_px > deadzone_px) {
								if (epipolar_huber > 0.0) {
									epipolar_use_huber[obs_i] = true;
								}
								if (epipolar_scale > 0.0) {
									epipolar_sigma_px[obs_i] =
									    epipolar_scale * (raw_epipolar_px - deadzone_px);
								}
							}
						}
					}
				}
			}

			for (uint32_t obs_i = 0; obs_i < keyframe.num_observations; obs_i++) {
				const auto &observation = keyframe.observations[obs_i];
				const auto &camera = fusion.cameras[keyframe.mosaic_idx][observation.camera_idx];

				/*
				 * The solve holds no state for this device at this keyframe to attach the observation
				 * to, so there is nothing for it to constrain.
				 */
				if ((keyframe_mask & (1u << keyframe_age)) == 0) {
					continue;
				}

				const auto keyframe_idx = fusion.keyframeIdxLocked(keyframe_age);

				auto &keyframe_block = parameter_blocks.keyframes[keyframe_idx];
				auto &device_imu_extrinsics_block = parameter_blocks.imu_extrinsics;

				xrt_pose Tcv_cam_world;
				math_pose_invert(&observation.Tcv_world_cam, &Tcv_cam_world);

				const int num_residuals = static_cast<int>(observation.num_points) * kNumLedResiduals;
				ceres::LossFunction &camera_loss =
				    epipolar_use_huber[obs_i] ? this->epipolarLossForResidualCount(num_residuals)
				                              : this->cameraLossForResidualCount(num_residuals);

				blocks.keyframe_marginalization_residuals[keyframe_idx].push_back(
				    problem.AddResidualBlock(                        //
				        anchorJacobians(                             //
				            new StaticCameraObservationCostFunction( //
				                new StaticCameraObservationCostFunctor{
				                    camera.params, observation, isometryFromPose(Tcv_cam_world),
				                    epipolar_sigma_px[obs_i]},                                    //
				                num_residuals),                                                   //
				            {{keyframe_block.anchorData(), &this->pose_with_velocity_manifold},
				             {device_imu_extrinsics_block.anchorData(), &this->quaternion_manifold}}),
				        &camera_loss,                         //
				        keyframe_block.data(),                //
				        device_imu_extrinsics_block.data())); //
			}
		}

		// IMU preintegration residuals

		// Only do this if the device is in the solve at all
		if (keyframe_mask != 0) {
			for (uint32_t age = 0; (age + 1) < fusion.num_keyframes; age++) {
				const auto &preintegration = fusion.preintegrationLocked(age);

				// Skip preintegrations that have no real data
				if (preintegration.state == DevicePreintegrationState::Dirty ||
				    preintegration.state == DevicePreintegrationState::Empty) {
					continue;
				}

				const uint32_t start_age = age + 1;

				/*
				 * Both ends were instantiated off this same set of intervals, so a factor can never
				 * reach a state the parameter pass did not add, which Ceres would paper over by
				 * adding it itself, without the manifold this block needs.
				 */
				assert((keyframe_mask & (1u << age)) != 0);
				assert((keyframe_mask & (1u << start_age)) != 0);

				const auto start_age_idx = fusion.keyframeIdxLocked(start_age);
				const auto end_age_idx = fusion.keyframeIdxLocked(age);

				auto &start_keyframe_block = blocks.keyframes[start_age_idx];
				auto &end_keyframe_block = blocks.keyframes[end_age_idx];

				auto &start_imu_bias_block = blocks.keyframe_imu_biases[start_age_idx];
				auto &end_imu_bias_block = blocks.keyframe_imu_biases[end_age_idx];

				// Zero velocity at the end of an interval the device lay still over, see the ZUPT
				// options.
				const double zupt_head_sigma = debug_get_float_option_sensor_fusion_zupt_head_sigma();
				const double zupt_sigma = fusion.head && zupt_head_sigma > 0.0
				                              ? zupt_head_sigma
				                              : debug_get_float_option_sensor_fusion_zupt_sigma();
				const int64_t zupt_devices = debug_get_num_option_sensor_fusion_zupt_devices();
				if (zupt_sigma > 0.0 && ((fusion.head && (zupt_devices & 1) != 0) ||
				                         (!fusion.head && (zupt_devices & 2) != 0))) {
					const PreintegratedImuSamples &pi = preintegration.imu_preintegration;
					const double w = std::min(1.0, std::abs(pi.Q_start_end.w()));
					const double rate = pi.dt > 0.0 ? 2.0 * std::acos(w) / pi.dt : 1e9;
					const double force = pi.dt > 0.0 ? pi.delta_velocity.norm() / pi.dt : 0.0;
					if (rate < debug_get_float_option_sensor_fusion_zupt_rate() &&
					    std::abs(force - MATH_GRAVITY_M_S2) <
					        debug_get_float_option_sensor_fusion_zupt_accel()) {
						blocks.keyframe_marginalization_residuals[end_age_idx].push_back(
						    problem.AddResidualBlock(
						        anchorJacobians(new ZeroVelocityCostFunction(
						                            new ZeroVelocityCostFunctor{zupt_sigma}),
						                        {{end_keyframe_block.anchorData(),
						                          &this->pose_with_velocity_manifold}}),
						        nullptr, end_keyframe_block.data()));
					}
				}

				// Preintegration residual
				blocks.keyframe_marginalization_residuals[start_age_idx].push_back(
				    problem.AddResidualBlock(
				        anchorJacobians( //
				            new ImuCostFunction(
				                new ImuCostFunctor({preintegration.imu_preintegration})), //
				            {{blocks.world_gravity.anchorData(), nullptr},
				             {start_imu_bias_block.anchorData(), nullptr},
				             {start_keyframe_block.anchorData(), &this->pose_with_velocity_manifold},
				             {end_keyframe_block.anchorData(), &this->pose_with_velocity_manifold}}),
				        nullptr,
				        blocks.world_gravity.data(), //
				        // Preintegrate with the IMU bias of the *start* keyframe
				        start_imu_bias_block.data(), //
				        start_keyframe_block.data(), //
				        end_keyframe_block.data())); //

				// IMU bias random walk residual
				blocks.keyframe_marginalization_residuals[start_age_idx].push_back(
				    problem.AddResidualBlock(
				        anchorJacobians(
				            new ImuBiasRandomWalkCostFunction(new ImuBiasRandomWalkCostFunctor(
				                {preintegration.imu_preintegration.dt})), //
				            {{start_imu_bias_block.anchorData(), nullptr},
				             {end_imu_bias_block.anchorData(), nullptr}}),
				        nullptr,                     //
				        start_imu_bias_block.data(), //
				        end_imu_bias_block.data())); //
			}

			{ // Oldest keyframe anchor residuals
				const uint32_t oldest_keyframe_age = std::bit_width(keyframe_mask) - 1;

				const auto keyframe_idx = fusion.keyframeIdxLocked(oldest_keyframe_age);

				auto &oldest_bias = blocks.keyframe_imu_biases[keyframe_idx];

				/*
				 * IMU bias anchor residual, without marginalization IMU becomes unconstrained
				 * except by observation, this constrains it.
				 */
				const bool prior_carries_bias =
				    this->priorNamesBlockLocked(ParameterBlockRef::Kind::KeyframeImuBias, keyframe_idx);

				if (!prior_carries_bias) {
					const bool fixed_anchor =
					    !fusion.head && debug_get_num_option_sensor_fusion_bias_anchor() == 1;
					const xrt_vec3_f64 &anchor_accel_bias =
					    fixed_anchor ? device.calibrated_accel_bias : device.latest_accel_bias;
					const xrt_vec3_f64 &anchor_gyro_bias =
					    fixed_anchor ? device.calibrated_gyro_bias : device.latest_gyro_bias;
					const xrt_vec3_f64 &anchor_accel_scale =
					    fixed_anchor ? device.calibrated_accel_scale : device.latest_accel_scale;
					blocks.keyframe_marginalization_residuals[keyframe_idx].push_back(
					    problem.AddResidualBlock(
					        anchorJacobians(
					            new ImuBiasAnchorCostFunction(new ImuBiasAnchorCostFunctor(
					                {ImuBias<double>(map_vec3_f64(anchor_accel_bias),
					                                 map_vec3_f64(anchor_gyro_bias),
					                                 map_vec3_f64(anchor_accel_scale))})),
					            {{oldest_bias.anchorData(), nullptr}}), //
					        nullptr,                                    //
					        oldest_bias.data()));                       //
				}
			}
		}

		/*
		 * Last thing the build does, so the snapshot describes the problem exactly as it is about to be handed
		 * to the solver.
		 */
		this->captureSnapshotLocked(fusion, keyframe_mask);

		return this->problem.NumResidualBlocks() > 0;
	}

	/*!
	 * Copies the window out for the logger while the fusion lock is still held.
	 *
	 * The solved half of the snapshot is left alone here, there is nothing solved yet. That part is filled by @ref
	 * fillSolvedSnapshot once Ceres has returned. What this does have to record is the ring slot each keyframe age
	 * maps to, because recovering that later would mean reading `keyframe_head` without the lock.
	 */
	void
	captureSnapshotLocked(SensorFusion &fusion, uint32_t device_keyframe_mask)
	{
		SolveSnapshot &snapshot = fusion.snapshot;

		snapshot.num_late_samples_dropped = fusion.num_late_samples_dropped;

		const Device &device = fusion.device;
		SnapshotDevice &out = snapshot.device;

		out.keyframe_mask = device_keyframe_mask;
		out.id = device.id;
		// Overwritten from the solved extrinsics block, and left identity for a device the solve
		// skipped.
		out.Qcv_imu_model = XRT_QUAT_IDENTITY;
		out.calibrated_Qcv_imu_model = device.calibrated_Qcv_imu_model;

		snapshot.num_keyframes = fusion.num_keyframes;
		for (uint32_t age = 0; age < fusion.num_keyframes; age++) {
			const Keyframe &keyframe = fusion.keyframeLocked(age);
			SnapshotKeyframe &out = snapshot.keyframes[age];

			this->snapshot_block_idx[age] = static_cast<uint32_t>(fusion.keyframeIdxLocked(age));

			out.timestamp_ns = keyframe.timestamp_ns;
			out.mosaic_idx = keyframe.mosaic_idx;
			out.sealed = keyframe.sealed;
			out.device = {};

			out.num_observations = keyframe.num_observations;
			for (uint32_t i = 0; i < keyframe.num_observations; i++) {
				const DeviceObservation &observation = keyframe.observations[i];
				const CameraDescription &camera =
				    fusion.cameras[keyframe.mosaic_idx][observation.camera_idx];

				SnapshotObservation snapshot_observation{};
				snapshot_observation.mosaic_idx = keyframe.mosaic_idx;
				snapshot_observation.camera_idx = observation.camera_idx;
				snapshot_observation.Tcv_world_cam = observation.Tcv_world_cam;
				snapshot_observation.Tcv_cam_device_seed = observation.Tcv_cam_device_seed;
				snapshot_observation.params = camera.params;
				snapshot_observation.num_points = observation.num_points;
				snapshot_observation.points2d = observation.points2d;
				snapshot_observation.points3d = observation.points3d;

				out.observations[i] = snapshot_observation;
			}
		}
	}

	/*!
	 * Reads the solved parameter blocks back into the snapshot.
	 *
	 * Takes no lock and needs none: the blocks belong to this problem, and the ring indices they are reached
	 * through were recorded by @ref captureSnapshotLocked while the lock was held.
	 */
	void
	fillSolvedSnapshot(SolveSnapshot &snapshot)
	{
		const ParameterBlocks &blocks = this->parameter_blocks;

		snapshot.world_gravity_mag =
		    blocks.world_gravity.seeded ? WorldGravity<double>(blocks.world_gravity.vec).gravity_mag : 0.0;

		SnapshotDevice &device = snapshot.device;

		const auto &extrinsics_block = blocks.imu_extrinsics;
		if (extrinsics_block.seeded) {
			map_quat(device.Qcv_imu_model) =
			    ImuExtrinsics<double>(extrinsics_block.vec).Q_imu_model.coeffs().cast<float>();
		}

		for (uint32_t age = 0; age < snapshot.keyframes.size(); age++) {
			SolvedDeviceKeyframe &out = snapshot.keyframes[age].device;

			if ((device.keyframe_mask & (1u << age)) == 0) {
				continue;
			}

			const uint32_t block_idx = this->snapshot_block_idx[age];
			const auto &pose_block = blocks.keyframes[block_idx];
			const auto &bias_block = blocks.keyframe_imu_biases[block_idx];

			/*
			 * The mask says the solve reached this state, so both blocks were seeded on the way in.
			 * Checking anyway keeps a logging path from being the thing that trips an assert.
			 */
			if (!pose_block.seeded || !bias_block.seeded) {
				continue;
			}

			const PoseWithVelocity<double> pose{pose_block.vec};
			const ImuBias<double> bias{bias_block.vec};

			out.Tcv_world_device = pose.toXrtPose();
			map_vec3_f64(out.velocity) = pose.velocity;
			map_vec3_f64(out.accel_bias) = bias.accel_bias;
			map_vec3_f64(out.gyro_bias) = bias.gyro_bias;
			map_vec3_f64(out.accel_scale) = bias.accel_scale;
		}
	}

	/*!
	 * Drops everything seeded from a device's calibration, so the next build re-seeds it.
	 *
	 * The keyframe poses are deliberately left alone: they are seeded from observations, which a change of IMU
	 * intrinsics says nothing about, and throwing away a converged pose would cost the solve its warm start.
	 */
	void
	resetDeviceCalibrationSeedsLocked()
	{
		/*
		 * The prior was linearized against the biases this is throwing out, and there is no correcting it
		 * across a change that large.
		 */
		this->invalidatePriorLocked();

		this->parameter_blocks.imu_extrinsics.unseed();

		for (auto &bias : this->parameter_blocks.keyframe_imu_biases) {
			bias.unseed();
		}
	}

	void
	reset()
	{
		// The marginalization lists describe that same window, so the next eviction has to rebuild before it
		// folds any.
		this->marginalization_lists_stale = true;

		this->resetDeviceCalibrationSeedsLocked();

		for (auto &keyframe : this->parameter_blocks.keyframes) {
			keyframe.unseed();
		}
	}

	void
	evictLocked(SensorFusion &fusion, uint32_t age)
	{
		/*
		 * No lock of its own, and none needed: eviction reaches this from the fusion thread's fold pass, which
		 * is the same thread that builds and solves. Nothing else can be looking at the problem.
		 */
		uint32_t idx = fusion.keyframeIdxLocked(age);

		/*
		 * The lists have to come from a build that no earlier eviction has marginalized against yet, see
		 * @ref marginalization_lists_stale. SensorFusion::pushKeyframeLocked rebuilds before calling this to
		 * make sure of that, so this only trips if that guarantee has been broken.
		 */
		const bool lists_current =
		    !this->marginalization_lists_stale &&
		    this->parameter_blocks.marginalization_list_generation[idx] == this->build_generation;
		assert(lists_current);

		if (!lists_current) {
			SF_ERROR((&fusion),
			         "Evicting keyframe %u (slot %u) against marginalization lists from an earlier build, "
			         "dropping the prior rather than folding them.",
			         age, idx);

			/*
			 * Folding these lists would lose what the prior carries, or count a slot's residuals
			 * into it a second time. An emptier prior is better than an overconfident one.
			 */
			this->invalidatePriorLocked();
		} else {
			const auto &marginalized_residuals =
			    this->parameter_blocks.keyframe_marginalization_residuals[idx];
			const auto &full_marginalized_parameters_vec =
			    this->parameter_blocks.per_keyframe_marginalization_parameters[idx];

			//! The base parameters of this marginalization (M)
			std::set<double *> base_parameters;

			for (const auto marginalized_parameter : full_marginalized_parameters_vec) {
				// Skip constant parameter blocks
				if (this->problem.IsParameterBlockConstant(marginalized_parameter)) {
					continue;
				}

				base_parameters.emplace(marginalized_parameter);
			}

			std::set<double *> connected_parameters_set{};
			if (!base_parameters.empty()) {
				for (const auto marginalization_residual : marginalized_residuals) {
					std::vector<double *> connected_parameters_vec;
					this->problem.GetParameterBlocksForResidualBlock(marginalization_residual,
					                                                 &connected_parameters_vec);

					for (const auto connected_parameter : connected_parameters_vec) {
						// This parameter is a base parameter.
						if (base_parameters.count(connected_parameter) != 0) {
							continue;
						}

						// Skip constant parameter blocks
						if (this->problem.IsParameterBlockConstant(connected_parameter)) {
							continue;
						}

						connected_parameters_set.emplace(connected_parameter);
					}
				}
			}

			if (connected_parameters_set.empty() && !base_parameters.empty()) {
				/*
				 * Everything those residuals touched is being marginalized away, so there is no
				 * state left for a factor to be a statement about.
				 */
				this->invalidatePriorLocked();
			}

			if (!connected_parameters_set.empty()) {
				ceres::Problem::EvaluateOptions options;
				options.apply_loss_function = true;
				options.num_threads = 1; // @todo Figure out if multi-threading is needed or not.
				options.parameter_blocks.insert(options.parameter_blocks.end(), base_parameters.begin(),
				                                base_parameters.end());
				options.parameter_blocks.insert(options.parameter_blocks.end(),
				                                connected_parameters_set.begin(),
				                                connected_parameters_set.end());
				options.residual_blocks = marginalized_residuals;

				std::vector<double> residual_vec;
				ceres::CRSMatrix jacobian_crs;
				this->problem.Evaluate(options, nullptr, &residual_vec, nullptr, &jacobian_crs);

				auto residuals =
				    Eigen::Map<VectorXd, Eigen::Unaligned>(residual_vec.data(), residual_vec.size());

				MatrixXd jacobian;
				matrixCrsToEigen(jacobian_crs, jacobian);

				/*
				 * The Jacobian's columns are the tangent sizes of the parameter blocks, in the order
				 * they were put into options.parameter_blocks, so the base/remainder split has to be
				 * counted in tangent dimensions rather than in parameter blocks.
				 */
				int num_base_states = 0;
				for (double *base_parameter : base_parameters) {
					num_base_states += this->problem.ParameterBlockTangentSize(base_parameter);
				}

				VectorXd e0_marg;
				MatrixXd j_marg;
				marginalize(residuals, jacobian, num_base_states, e0_marg, j_marg);

				/*
				 * Whether the factor the device already carries is one of the residuals being folded
				 * in here.
				 */
				const bool had_prior = this->prior.valid;
				const auto previous_residual = this->prior.residual;
				const bool folded_in =
				    had_prior && previous_residual != nullptr &&
				    std::find(marginalized_residuals.begin(), marginalized_residuals.end(),
				              previous_residual) != marginalized_residuals.end();

				/*
				 * Replaced wholesale: whatever this device carried before is either folded into the
				 * factor being built here, or was dropped along with the residuals that are going away.
				 */
				this->invalidatePriorLocked();

				bool blocks_resolved = true;
				for (double *connected_parameter : connected_parameters_set) {
					const auto it = this->parameter_blocks.block_refs.find(connected_parameter);

					/*
					 * Every block in the problem went in through addParameterBlockLocked(), so a
					 * residual cannot reach one that is not in here.
					 */
					assert(it != this->parameter_blocks.block_refs.end());
					if (it == this->parameter_blocks.block_refs.end()) {
						blocks_resolved = false;
						break;
					}

					const ParameterBlockRef &ref = it->second;

					/*
					 * Anchoring the state here is what keeps this factor and the residuals that
					 * outlive it talking about the same linearization, and a state already anchored
					 * by an earlier marginalization keeps the point it was anchored at rather than
					 * being walked forward.
					 *
					 * Without first-estimate jacobians there is no anchor, and the factor is
					 * linearized around wherever the solve has just left the state.
					 */
					const double *anchored = this->parameter_blocks.anchor(ref);
					const double *linearization_point =
					    anchored != nullptr ? anchored : connected_parameter;

					this->prior.blocks.push_back(
					    {ref,
					     {linearization_point,
					      linearization_point + ambientSizeForKind(ref.kind)}});
				}

				if (!blocks_resolved) {
					this->invalidatePriorLocked();
				} else {
					this->prior.j = std::move(j_marg);
					this->prior.e0 = std::move(e0_marg);
					this->prior.valid = true;

					/*
					 * `r^*` is what the new factor evaluates to with every block still where it is
					 * right now, so a healthy one starts out near zero: the states it is a
					 * distribution over are the ones the solve just settled on. A large norm means
					 * the marginalized residuals disagreed with the solved estimate, and the prior
					 * is about to pull the window towards something it was never at.
					 */
					SF_DEBUG((&fusion),
					         "Marginalized keyframe %u into a %u state prior, |r*| %f, %s.", age,
					         static_cast<uint32_t>(prior.e0.rows()), prior.e0.norm(),
					         !had_prior ? "first one it has held"
					                    : (folded_in ? "folding in the one it held"
					                                 : "replacing the one it held"));

					if (had_prior && !folded_in) {
						SF_WARN((&fusion),
						        "Device's previous marginalization prior was not among the "
						        "residuals folded in here, so everything it carried is lost.");
					}
				}
			}
		}

		/*
		 * This slot's lists have been folded in, and the above built prior lives outside the problem. See
		 * @ref marginalization_lists_stale: nothing may marginalize against this problem again before the next
		 * build.
		 */
		this->parameter_blocks.per_keyframe_marginalization_parameters[idx].clear();
		this->parameter_blocks.marginalization_list_generation[idx] = 0;
		this->marginalization_lists_stale = true;

		/*
		 * Mark as needing seeding. The slot is about to be handed to a keyframe of its own, so whatever the
		 * state living here was anchored at stops meaning anything.
		 */
		this->parameter_blocks.keyframes[idx].unseed();
		this->parameter_blocks.keyframe_imu_biases[idx].unseed();
	}
};

/*
 *
 * Device
 *
 */

Device::Device(t_constellation_device_id_t id, const t_constellation_tracker_led_model *led_model)
    : id(id),                                      //
      led_model(led_model),                        //
      calibrated_accel_bias({0.0, 0.0, 0.0}),      //
      calibrated_gyro_bias({0.0, 0.0, 0.0}),       //
      calibrated_accel_scale({1.0, 1.0, 1.0}),     //
      calibrated_Qcv_imu_model(XRT_QUAT_IDENTITY), //
      imu_write_count(0),                          //
      imu_samples()                                //
{
	m_relation_history_create(&this->relation_history);

	this->latest_accel_bias = this->calibrated_accel_bias;
	this->latest_gyro_bias = this->calibrated_gyro_bias;
	this->latest_accel_scale = this->calibrated_accel_scale;
	this->latest_Qcv_imu_model = this->calibrated_Qcv_imu_model;

	this->resetLocked();
}

Device::~Device()
{
	m_relation_history_destroy(&this->relation_history);
}

void
Device::resetLocked()
{
	m_relation_history_clear(this->relation_history);

	this->has_latest_solve = false;
	this->blend_offset = xrt_vec3{0.0f, 0.0f, 0.0f};
	this->blend_offset_ns = 0;

	for (auto &preintegration : this->preintegrations) {
		preintegration = DevicePreintegration::Identity(DevicePreintegrationState::Dirty);
	}

	// Wipe the amount of IMU writes
	this->imu_write_count.store(0, std::memory_order_relaxed);
}

/*
 *
 * Helper functions
 *
 */

size_t
SensorFusion::keyframeIdxLocked(uint32_t age) const
{
	return (this->keyframe_head - 1 - age) % kSlidingWindowSize;
}

bool
SensorFusion::keyframeAgeForIdxLocked(size_t idx, uint32_t &out_age) const
{
	// Bounded by the window, so a scan is easier than the real math to reason about and is cheap anyway.
	for (uint32_t age = 0; age < this->num_keyframes; age++) {
		if (this->keyframeIdxLocked(age) == idx) {
			out_age = age;
			return true;
		}
	}

	return false;
}

Keyframe &
SensorFusion::keyframeLocked(uint32_t age)
{
	assert(age < this->num_keyframes);

	return this->keyframe_storage[this->keyframeIdxLocked(age)];
}

const Keyframe &
SensorFusion::keyframeLocked(uint32_t age) const
{
	assert(age < this->num_keyframes);

	return this->keyframe_storage[this->keyframeIdxLocked(age)];
}

DevicePreintegration &
SensorFusion::preintegrationLocked(uint32_t age)
{
	assert(age < this->num_keyframes);

	return this->device.preintegrations[this->keyframeIdxLocked(age)];
}

Keyframe &
SensorFusion::pushKeyframeLocked(const constellation::CameraSample &sample)
{
	/*
	 * The slot about to be reused holds the keyframe falling out of the window, so evict it.
	 */
	if (this->num_keyframes == kSlidingWindowSize) {
		uint32_t evicted_age = kSlidingWindowSize - 1;

		/*
		 * Marginalization may only ever fold in sealed keyframes, and this is the last moment one is
		 * reachable. `kKeyframeSealLagKeyframes < kSlidingWindowSize` is what guarantees it.
		 */
		assert(this->keyframeLocked(evicted_age).sealed);

		/*
		 * The thread folds every queued sample before it builds, so when it has fallen behind, one pass can
		 * push several keyframes. Only the first of those evictions has a whole build to marginalize against.
		 */
		if (this->problem->marginalization_lists_stale) {
			this->rebuildForEvictionLocked();
		}

		// Evict the age for the fusion problem
		this->problem->evictLocked(*this, evicted_age);
	} else {
		this->num_keyframes += 1;
	}

	const uint64_t slot = this->keyframe_head % kSlidingWindowSize;
	this->keyframe_head += 1;

	Keyframe &keyframe = this->keyframe_storage[slot];
	keyframe.mosaic_idx = sample.mosaic_index;
	keyframe.timestamp_ns = sample.timestamp_ns;
	keyframe.sealed = false;
	/*
	 * Deliberately not clearing `observations`, would be very expensive.
	 */
	keyframe.num_observations = 0;

	/*
	 * Nothing has integrated the interval ending at this keyframe yet, and the slot still holds the preintegration
	 * belonging to the keyframe that just fell out of it.
	 */
	this->device.preintegrations[slot] = DevicePreintegration::Identity(DevicePreintegrationState::Dirty);

	this->sealAgedKeyframesLocked();

	return keyframe;
}

void
SensorFusion::sealAgedKeyframesLocked()
{
	for (uint32_t age = kKeyframeSealLagKeyframes; age < this->num_keyframes; age++) {
		Keyframe &keyframe = this->keyframeLocked(age);

		if (keyframe.sealed) {
			continue;
		}

		SF_DEBUG(this, "Sealing keyframe (mosaic %u) with age %u at ts %" PRIi64 ", cameras %u reported.",
		         keyframe.mosaic_idx, age, keyframe.timestamp_ns, keyframe.num_observations);

		keyframe.sealed = true;
	}
}

void
SensorFusion::markDirtyLocked()
{
	this->dirty = true;
	os_thread_helper_signal_locked(&this->thread);
}

bool
SensorFusion::buildFusionLocked()
{
	const bool has_something_to_solve = this->problem->buildLocked(*this);

	SF_TRACE(this, "Built sensor fusion optimization problem, %s to solve",
	         has_something_to_solve ? "something" : "nothing");

	return has_something_to_solve;
}

void
SensorFusion::rebuildForEvictionLocked()
{
	SF_DEBUG(this, "Rebuilding the problem to evict another keyframe in the same pass.");

	/*
	 * The flags are the end-of-pass tick's business, since it integrates whatever is still dirty and records
	 * what is left, so they are thrown away here.
	 */
	bool work_remaining = false;
	bool wants_imu_wakeup = false;

	this->preintegrateDeviceLocked(work_remaining, wants_imu_wakeup);

	(void)this->buildFusionLocked();
	// We aren't doing a solve here, just making sure our marginalization is up to date
}

void
SensorFusion::runFusionLocked()
{
	ceres::Problem &problem = this->problem->problem;

	/*
	 * Fixed for the life of this solve since this thread is the only ones to add residuals and we aren't doing that
	 * here.
	 */
	const int num_residuals = problem.NumResiduals();

	ceres::Solver::Options options{};
	const int64_t head_iters = debug_get_num_option_sensor_fusion_head_iterations();
	options.max_num_iterations = this->head && head_iters > 0 ? static_cast<int>(head_iters) : kWindowSolveIterations;
	/*
	 * The problem is block sparse: a keyframe only touches its own camera observations and the two IMU factors
	 * either side of it.
	 */
	options.linear_solver_type = ceres::LinearSolverType::SPARSE_NORMAL_CHOLESKY;
	// Eigen's sparse backend is the one this Ceres is built with, see CERES_USE_EIGEN_SPARSE.
	options.sparse_linear_algebra_library_type = ceres::SparseLinearAlgebraLibraryType::EIGEN_SPARSE;
	options.minimizer_progress_to_stdout = false;
	options.logging_type = ceres::LoggingType::PER_MINIMIZER_ITERATION;
	// One thread for a deterministic run (a replay): with several, the cost's sums come in an order of their own each
	// run, and a far controller's few LEDs turned the last bits into a different track (293 frames of a recording).
	options.num_threads = this->deterministic ? 1 : static_cast<int>(std::thread::hardware_concurrency());
	// @todo Tune the tolerances to actual numbers.

	// Ceres does not take ownership, and the callback only has to outlive the `Solve` below.
	ResidualRmsTargetCallback rms_target{num_residuals, kTargetResidualRmsSigma};

	if constexpr (kExitOnRmsFloor) {
		options.callbacks.push_back(&rms_target);
		/*
		 * The callback reads nothing but the cost Ceres has already computed, so the solve is spared pushing
		 * parameter state back out to the blocks every iteration.
		 */
		options.update_state_every_iteration = false;
	}

	ceres::Solver::Summary summary;

	/*
	 * Unlock the fusion thread, since we've built our Ceres problem and nothing else will touch it or the parameter
	 * pointers.
	 */
	os_thread_helper_unlock(&this->thread);
	ceres::Solve(options, &problem, &summary);
	os_thread_helper_lock(&this->thread);

	SolveSnapshot &snapshot = this->snapshot;
	this->problem->fillSolvedSnapshot(snapshot);


	bool device_updated = false;
	for (uint32_t i = 0; i < snapshot.num_keyframes; i++) {
		const auto &keyframe = snapshot.keyframes[i];

		// Device has already been updated
		if (device_updated) {
			continue;
		}

		// If the device isn't in this keyframe, skip it
		if (!(snapshot.device.keyframe_mask & (1 << i))) {
			continue;
		}

		bool have_carried = false;
		xrt_vec3 carried_position{0.0f, 0.0f, 0.0f};

		// we have a previous solve and it's older than the new one
		if (this->device.has_latest_solve && keyframe.timestamp_ns > this->device.latest_solve_time_ns) {
			std::array<xrt_imu_sample, kImuBufferSize> samples_buf;
			uint32_t num_samples = 0;
			xrt_imu_sample first_after;

			// Get the IMU samples
			const ImuCollectResult result = collectImuSamplesForRange(this->device,                      //
			                                                          this->device.latest_solve_time_ns, //
			                                                          keyframe.timestamp_ns,             //
			                                                          samples_buf,                       //
			                                                          num_samples,                       //
			                                                          first_after);                      //

			/*
			 * If we got it OK, or there's no sample *after*, that's fine, we're integrating
			 * until the last IMU sample *before* the stop time.
			 */
			if ((result == ImuCollectResult::Ok || result == ImuCollectResult::NoSampleAfterEnd) //
			    && num_samples > 0) {
				integrateToTimestampHistory(
				    this->snapshot.world_gravity_mag,                                 //
				    this->device.latest_solve_time_ns,                                //
				    this->device.Tcv_world_device_latest,                             //
				    this->device.latest_world_velocity,                               //
				    this->device.latest_accel_bias,                                   //
				    this->device.latest_gyro_bias,                                    //
				    this->device.latest_accel_scale,                                  //
				    std::span<const xrt_imu_sample>(samples_buf.data(), num_samples), //
				    this->device.relation_history);                                   //

				SF_DEBUG(this, "Filled relation history for device %d from %" PRIi64 " to %" PRIi64,
				         this->device.id, this->device.latest_solve_time_ns, keyframe.timestamp_ns);

				// Where the last solve, carried on by the IMU, had the device when this one was taken.
				xrt_space_relation carried = XRT_SPACE_RELATION_ZERO;
				m_relation_history_get(this->device.relation_history, keyframe.timestamp_ns, &carried);
				if ((carried.relation_flags & XRT_SPACE_RELATION_POSITION_VALID_BIT) != 0) {
					have_carried = true;
					carried_position = carried.pose.position;
				}
			}
		} else if (this->device.has_latest_solve && keyframe.timestamp_ns == this->device.latest_solve_time_ns) {
			/*
			 * The same exposure solved again (another sensor's view of it came in): what it moves is a correction
			 * like any other, blended. Taken as none, it threw the blend away and what was left of the last
			 * correction jumped.
			 */
			have_carried = true;
			carried_position = this->device.Tcv_world_device_latest.position;
		}

		/*
		 * The correction this solve makes goes into the blend offset, so the blended pose carries on from where
		 * it was and catches up; a large one, a jump to a different place, is taken at once.
		 */
		{
			const timepoint_ns now_ns = blendNowNs();
			xrt_vec3 offset{0.0f, 0.0f, 0.0f};
			/*
			 * Seen again after applications were handed the held pose: it goes straight to the solve, as the
			 * Oculus runtime's does. Carried on from the last solve instead, it would blend from where the IMU had
			 * taken it, not from where it was shown.
			 */
			bool was_held = false;
			{
				std::lock_guard<std::mutex> lock(this->unseen_hold.mutex);
				was_held = this->unseen_hold.app_holding;
			}
			if (have_carried && !was_held) {
				offset = decayedBlendOffset(this->device.blend_offset, this->device.blend_offset_ns,
				                            now_ns, this->head) -
				         (keyframe.device.Tcv_world_device.position - carried_position);
				const float snap_m =
				    static_cast<float>(debug_get_num_option_sensor_fusion_blend_snap_mm()) / 1000.0f;
				if (m_vec3_len(offset) > snap_m) {
					offset = xrt_vec3{0.0f, 0.0f, 0.0f};
				}
			}
			SF_DEBUG(this,
			         "Device %d keyframe %" PRIi64 " (latest %" PRIi64
			         "): solved (%.4f %.4f %.4f), carried (%.4f %.4f %.4f) %s, blend (%.4f %.4f %.4f) -> (%.4f %.4f %.4f)%s",
			         this->device.id, keyframe.timestamp_ns, this->device.latest_solve_time_ns,
			         keyframe.device.Tcv_world_device.position.x, keyframe.device.Tcv_world_device.position.y,
			         keyframe.device.Tcv_world_device.position.z, carried_position.x, carried_position.y,
			         carried_position.z, have_carried ? "yes" : "no", this->device.blend_offset.x,
			         this->device.blend_offset.y, this->device.blend_offset.z, offset.x, offset.y, offset.z,
			         was_held ? ", was held" : "");
			this->device.blend_offset = offset;
			this->device.blend_offset_ns = now_ns;
		}

		this->device.has_latest_solve = true;
		this->device.latest_solve_time_ns = keyframe.timestamp_ns;
		this->device.Tcv_world_device_latest = keyframe.device.Tcv_world_device;
		this->device.latest_world_velocity = keyframe.device.velocity;

		this->device.latest_accel_bias = keyframe.device.accel_bias;
		this->device.latest_gyro_bias = keyframe.device.gyro_bias;
		this->device.latest_accel_scale = keyframe.device.accel_scale;
		this->device.latest_Qcv_imu_model = snapshot.device.Qcv_imu_model;

		device_updated = true;

		SF_DEBUG(this, "Got new solved pose for device %d at %" PRIi64, this->device.id, keyframe.timestamp_ns);
		// What the window has made of the IMU's biases, now and then.
		if (keyframe.timestamp_ns - this->bias_logged_ns > static_cast<timepoint_ns>(10) * U_TIME_1S_IN_NS) {
			this->bias_logged_ns = keyframe.timestamp_ns;
			SF_DEBUG(this,
			         "Device %d at %" PRIi64
			         ": accelerometer bias (%.3f %.3f %.3f) scale (%.4f %.4f %.4f), gyro bias (%.4f %.4f %.4f)",
			         this->device.id, keyframe.timestamp_ns, this->device.latest_accel_bias.x,
			         this->device.latest_accel_bias.y, this->device.latest_accel_bias.z,
			         this->device.latest_accel_scale.x, this->device.latest_accel_scale.y,
			         this->device.latest_accel_scale.z, this->device.latest_gyro_bias.x,
			         this->device.latest_gyro_bias.y, this->device.latest_gyro_bias.z);
		}
	}

	SF_DEBUG(this, "Solved system in %zu iterations, %.3f -> %.3f sigma RMS over %d residuals (%s). Report: %s",
	         summary.iterations.size(),                                //
	         residualRmsSigma(summary.initial_cost, num_residuals),    //
	         residualRmsSigma(summary.final_cost, num_residuals),      //
	         num_residuals,                                            //
	         ceres::TerminationTypeToString(summary.termination_type), //
	         summary.FullReport().c_str());                            //
}

/*
 *
 * "Exported" functions
 *
 */

SensorFusion::SensorFusion(t_constellation_device_id_t id, const t_constellation_tracker_led_model *led_model)
    : log_level(debug_get_log_option_sensor_fusion_log()), //
      device(id, led_model),                               //
      sample_queue()                                       //
{
	this->problem = new SensorFusionProblem();

	// Everything the fusion thread touches has to exist before it is let loose on it.
	os_thread_helper_init(&this->thread);
	os_thread_helper_start(&this->thread, thread_runner, this);
}

SensorFusion::~SensorFusion()
{
	// Joins the fusion thread, so nothing can be mid-solve by the time the problem and the stream go away.
	os_thread_helper_destroy(&this->thread);

	delete this->problem;
}

void
SensorFusion::addCamera(const CameraDescription &camera_description)
{
	os_thread_helper_lock(&this->thread);

	// Copy the camera description in
	this->cameras[camera_description.mosaic_idx][camera_description.camera_idx] = camera_description;

	os_thread_helper_unlock(&this->thread);
}

void
SensorFusion::setDeviceImuCalibration(const DeviceImuCalibration &calibration)
{
	os_thread_helper_lock(&this->thread);

	this->device.calibrated_accel_bias = calibration.accel_bias;
	this->device.calibrated_gyro_bias = calibration.gyro_bias;
	this->device.calibrated_accel_scale = calibration.accel_scale;
	this->device.calibrated_Qcv_imu_model = calibration.Qcv_imu_model;

	this->device.latest_accel_bias = calibration.accel_bias;
	this->device.latest_gyro_bias = calibration.gyro_bias;
	this->device.latest_accel_scale = calibration.accel_scale;
	this->device.latest_Qcv_imu_model = calibration.Qcv_imu_model;

	/*
	 * Blocks seeded from the old values, and the anchor built out of them, both belong to a calibration that no
	 * longer applies.
	 */
	this->problem->resetDeviceCalibrationSeedsLocked();

	/*
	 * Every interval this device holds was integrated at the old linearization point, so it has to be walked
	 * again rather than corrected across a gap this large.
	 */
	for (auto &preintegration : this->device.preintegrations) {
		preintegration.state = DevicePreintegrationState::Dirty;
	}

	SF_INFO(this,
	        "Device %d IMU calibration set. Accel bias [%f, %f, %f] m/s^2, gyro bias [%f, %f, %f] rad/s, accel "
	        "scale [%f, %f, %f].",
	        this->device.id,                                                                  //
	        calibration.accel_bias.x, calibration.accel_bias.y, calibration.accel_bias.z,     //
	        calibration.gyro_bias.x, calibration.gyro_bias.y, calibration.gyro_bias.z,        //
	        calibration.accel_scale.x, calibration.accel_scale.y, calibration.accel_scale.z); //

	this->markDirtyLocked();

	os_thread_helper_unlock(&this->thread);
}

void
SensorFusion::pushCameraSample(constellation::ConstellationTracker *tracker, const constellation::CameraSample &sample)
{
	/*
	 * Only ever needed `tracker` to act as a "badge" to make sure the caller actually holds the lock on the
	 * tracker, so let's just mark it unused.
	 */
	(void)tracker;

	// Ignore samples with no camera position
	if (!sample.Txr_world_cam.has_value()) {
		return;
	}

	SF_TRACE(this, "Camera sample %u/%u at %" PRIi64 " pushed.", sample.mosaic_index, sample.camera_index,
	         sample.timestamp_ns);

	os_thread_helper_lock(&this->thread);

	if (this->sample_queue.size() >= kMaxQueuedCameraSamples) {
		this->num_queued_samples_dropped += 1;
		const uint64_t num_dropped = this->num_queued_samples_dropped;

		os_thread_helper_unlock(&this->thread);

		SF_WARN(this,
		        "Fusion thread is %u camera samples behind, dropping %u/%u at %" PRIi64 ". (%" PRIu64
		        " dropped so far)",
		        kMaxQueuedCameraSamples, sample.mosaic_index, sample.camera_index, sample.timestamp_ns,
		        num_dropped);
		return;
	}

	this->sample_queue.push_back(sample);

	this->markDirtyLocked();

	os_thread_helper_unlock(&this->thread);

	// The solve as handed over, for the hold (UnseenHold::pushed_ns): the fusion may fold it in only later.
	for (uint32_t i = 0; i < sample.device_count; i++) {
		const constellation::DeviceState &state = sample.device_states[i];
		if (state.device_id != this->device.id || !state.found_pose.has_value()) {
			continue;
		}
		xrt_pose Tcv_world_cam = sample.Txr_world_cam.value();
		math_pose_convert_from_opencv(&Tcv_world_cam, &Tcv_world_cam);
		xrt_pose Tcv_world_device;
		math_pose_transform(&Tcv_world_cam, &state.found_pose->Tcv_cam_device, &Tcv_world_device);
		std::lock_guard<std::mutex> lock(this->unseen_hold.mutex);
		if (sample.timestamp_ns > this->unseen_hold.pushed_ns) {
			this->unseen_hold.pushed_ns = sample.timestamp_ns;
			this->unseen_hold.pushed_T = map_vec3(Tcv_world_device.position).cast<double>();
			this->unseen_hold.pushed_Q_model = map_quat(Tcv_world_device.orientation).cast<double>();
		}
		break;
	}
}

void
SensorFusion::requestReset()
{
	this->reset_requested.store(true);
}

void
SensorFusion::pushCameraAbsent(uint32_t mosaic_idx, uint32_t camera_idx, timepoint_ns timestamp_ns)
{
	if (!debug_get_bool_option_sensor_fusion_absent_notice() || mosaic_idx >= this->camera_absent_ns.size() ||
	    camera_idx >= this->camera_absent_ns[mosaic_idx].size()) {
		return;
	}

	os_thread_helper_lock(&this->thread);
	this->camera_absent_ns[mosaic_idx][camera_idx] = timestamp_ns;
	// Wakes a solve that is waiting for the rest of this exposure.
	this->absent_wake_pending = true;
	os_thread_helper_signal_locked(&this->thread);
	os_thread_helper_unlock(&this->thread);
}

void
SensorFusion::processCameraSampleLocked(const constellation::CameraSample &sample)
{
	Keyframe *keyframe = nullptr;

	if (this->reset_requested.exchange(false) && this->num_keyframes > 0) {
		const bool reset_biases = debug_get_bool_option_sensor_fusion_reset_biases();
		SF_WARN(this,
		        "Device %d: the fusion starts over, asked by the tracker; the window had the accelerometer bias "
		        "(%.3f %.3f %.3f) scale (%.4f %.4f %.4f), gyro bias (%.4f %.4f %.4f)%s",
		        this->device.id, this->device.latest_accel_bias.x, this->device.latest_accel_bias.y,
		        this->device.latest_accel_bias.z, this->device.latest_accel_scale.x, this->device.latest_accel_scale.y,
		        this->device.latest_accel_scale.z, this->device.latest_gyro_bias.x, this->device.latest_gyro_bias.y,
		        this->device.latest_gyro_bias.z, reset_biases ? ", back to the calibration's." : ".");
		if (reset_biases) {
			this->device.latest_accel_bias = this->device.calibrated_accel_bias;
			this->device.latest_gyro_bias = this->device.calibrated_gyro_bias;
			this->device.latest_accel_scale = this->device.calibrated_accel_scale;
		}
		this->dropWindowLocked();
		this->num_resets_requested++;
	}

	const constellation::DeviceState *device_state = nullptr;
	for (uint32_t i = 0; i < sample.device_count; i++) {
		const auto &sample_device = sample.device_states[i];

		if (sample_device.device_id != this->device.id) {
			continue;
		}

		if (sample_device.found_pose.has_value()) {
			device_state = &sample_device;

			// This pose has already been handled.
			if (sample_device.found_pose->handled) {
				assert(!"Unreachable"); // The tracker never pushes already handled samples.

				// Early exit in release modes
				return;
			}

			break;
		}
	}

	if (device_state == nullptr) {
		assert(!"Unreachable."); // We should only be given samples with poses?
		return;
	}

	DeviceObservation observation;
	if (!constructObservation(this, sample, *device_state, observation)) {
		// Something's gone wrong.
		return;
	}

	/*
	 * Look for the exposure this sample belongs to. The cameras of a mosaic expose together but finish at
	 * different times, so a sample routinely arrives after a keyframe has already been opened for its exposure -
	 * and with per-camera capture threads, occasionally after a newer exposure has opened one too.
	 */
	for (uint32_t age = 0; age < this->num_keyframes; age++) {
		Keyframe &candidate = this->keyframeLocked(age);

		if (sample.mosaic_index != candidate.mosaic_idx) {
			continue;
		}

		if (std::abs(sample.timestamp_ns - candidate.timestamp_ns) >= kKeyframeGroupingToleranceNs) {
			continue;
		}

		if (candidate.sealed) {
			/*
			 * Too late to take it. Its neighbours may already have been folded into a marginalization
			 * prior, and adding a factor to it now would count this exposure's information twice.
			 */
			this->num_late_samples_dropped += 1;

			SF_DEBUG(this,
			         "Camera sample %u/%u at %" PRIi64
			         " arrived after its keyframe was sealed, dropping it. (%" PRIu64 " dropped so far)",
			         sample.mosaic_index, sample.camera_index, sample.timestamp_ns,
			         this->num_late_samples_dropped);

			return;
		}

		keyframe = &candidate;
		break;
	}

	// Device was found, but this is a new keyframe
	if (keyframe == nullptr) {
		/*
		 * Nothing in the window wants it and it predates the newest keyframe, so it belongs somewhere
		 * in the middle of the window, which we cannot open a keyframe in without reordering everything
		 * after it.
		 */
		if (this->num_keyframes > 0 && sample.timestamp_ns < this->keyframeLocked(0).timestamp_ns) {
			this->num_late_samples_dropped += 1;

			SF_DEBUG(this,
			         "Camera sample %u/%u at %" PRIi64
			         " is older than the newest keyframe and matches none, dropping it. (%" PRIu64
			         " dropped so far)",
			         sample.mosaic_index, sample.camera_index, sample.timestamp_ns,
			         this->num_late_samples_dropped);

			return;
		}

		/*
		 * A headset seen again after a gap its IMU samples do not bridge: a keyframe tied to none before it is left out
		 * of every solve, so the fusion went on from its last solve before the gap, and the tracker's prior with it.
		 * After a 4 s blackout in a recorded session the headset was then found only by the slow search, about every
		 * 520 ms, each find again a gap too long to bridge, for as long as that lasted. Started over from the new
		 * solve, as after a gap past kMaxTimeBetweenKeyframesSeconds, the next frame finds it again (see
		 * getTrackedPose).
		 */
		auto resetBiasesIfStale = [&]() {
			if (this->head || !debug_get_bool_option_sensor_fusion_reset_stale_biases() ||
			    !debug_get_bool_option_sensor_fusion_reset_biases()) {
				return;
			}
			const auto &ab = this->device.latest_accel_bias;
			const auto &gb = this->device.latest_gyro_bias;
			const auto &sc = this->device.latest_accel_scale;
			const bool at_bound =
			    std::abs(ab.x) >= 0.8 * kMaxAccelBias || std::abs(ab.y) >= 0.8 * kMaxAccelBias ||
			    std::abs(ab.z) >= 0.8 * kMaxAccelBias || std::abs(gb.x) >= 0.8 * kMaxGyroBias ||
			    std::abs(gb.y) >= 0.8 * kMaxGyroBias || std::abs(gb.z) >= 0.8 * kMaxGyroBias ||
			    sc.x <= kMinAccelScale + 0.04 || sc.x >= kMaxAccelScale - 0.05 ||
			    sc.y <= kMinAccelScale + 0.04 || sc.y >= kMaxAccelScale - 0.05 ||
			    sc.z <= kMinAccelScale + 0.04 || sc.z >= kMaxAccelScale - 0.05;
			if (at_bound) {
				this->device.latest_accel_bias = this->device.calibrated_accel_bias;
				this->device.latest_gyro_bias = this->device.calibrated_gyro_bias;
				this->device.latest_accel_scale = this->device.calibrated_accel_scale;
			}
		};

		const int64_t gap_restart = debug_get_num_option_sensor_fusion_gap_restart();
		if ((gap_restart >= 2 || (gap_restart == 1 && this->head)) && this->num_keyframes > 0 &&
		    !imuBridges(this->device, this->keyframeLocked(0).timestamp_ns, sample.timestamp_ns)) {
			SF_DEBUG(this, "Device %d seen again after %.0f ms, longer than its IMU samples bridge: the window starts over.",
			         this->device.id, time_ns_to_s(sample.timestamp_ns - this->keyframeLocked(0).timestamp_ns) * 1000.0);
			resetBiasesIfStale();
			this->dropWindowLocked();
			this->num_gap_restarts++;
		}

		/*
		 * A controller seen again after a gap > 500 ms whose IMU samples still bridge (<= 512 samples): keep
		 * the window when IMU dead reckoning still matches the new solve (avoiding unnecessary resets during
		 * brief single-sensor occlusions), but drop it when the carried pose has already diverged past the
		 * threshold so Ceres does not slam biases to their clamps to explain a large gap error.
		 */
		const int64_t touch_gap_disagree_mm = debug_get_num_option_sensor_fusion_touch_gap_disagree_mm();
		if (!this->head && touch_gap_disagree_mm > 0 && this->num_keyframes > 0 &&
		    this->device.has_latest_solve &&
		    sample.timestamp_ns - this->keyframeLocked(0).timestamp_ns > 500 * U_TIME_1MS_IN_NS &&
		    sample.timestamp_ns > this->device.latest_solve_time_ns) {
			std::array<xrt_imu_sample, kImuBufferSize> samples_buf;
			uint32_t num_samples = 0;
			xrt_imu_sample raw_first_after;
			const ImuCollectResult res = collectImuSamplesForRange(this->device,
			                                                       this->device.latest_solve_time_ns,
			                                                       sample.timestamp_ns,
			                                                       samples_buf,
			                                                       num_samples,
			                                                       raw_first_after);
			if ((res == ImuCollectResult::Ok || res == ImuCollectResult::NoSampleAfterEnd) && num_samples > 0) {
				std::optional<xrt_imu_sample> first_after =
				    res == ImuCollectResult::Ok ? std::optional<xrt_imu_sample>(raw_first_after)
				                                : std::nullopt;
				xrt_space_relation predicted = XRT_SPACE_RELATION_ZERO;
				const double grav = this->snapshot.world_gravity_mag > 0.0
				                        ? this->snapshot.world_gravity_mag
				                        : MATH_GRAVITY_M_S2;
				integrateToTimestamp(grav,
				                     this->device.latest_solve_time_ns,
				                     this->device.Tcv_world_device_latest,
				                     this->device.latest_world_velocity,
				                     this->device.latest_accel_bias,
				                     this->device.latest_gyro_bias,
				                     this->device.latest_accel_scale,
				                     std::span<const xrt_imu_sample>(samples_buf.data(), num_samples),
				                     first_after,
				                     predicted);
				xrt_vec3 obs_world_pos;
				math_pose_transform_point(&observation.Tcv_world_cam,
				                          &observation.Tcv_cam_device_seed.position,
				                          &obs_world_pos);
				const float off_mm = m_vec3_len(predicted.pose.position - obs_world_pos) * 1000.0f;
				if (off_mm > static_cast<float>(touch_gap_disagree_mm)) {
					SF_DEBUG(this,
					         "Device %d seen again after %.0f ms with %.0f mm IMU disagreement: the window starts over.",
					         this->device.id,
					         time_ns_to_s(sample.timestamp_ns - this->keyframeLocked(0).timestamp_ns) * 1000.0,
					         off_mm);
					resetBiasesIfStale();
					this->dropWindowLocked();
					this->num_gap_restarts++;
				}
			}
		}

		/*
		 * A controller seen again after longer than its IMU can carry it: its samples bridge the gap, but what they make of
		 * seconds is far from the new solve (in a recording 2.1 m after 3.7 s out of view), which held the app back and
		 * sent the tracker's next frames looking in the wrong place, the controller found only by the next slow search.
		 * Started over from the new solve, the next frame finds it.
		 */
		const int64_t touch_gap_ms = debug_get_num_option_sensor_fusion_touch_gap_ms();
		if (!this->head && touch_gap_ms > 0 && this->num_keyframes > 0 &&
		    sample.timestamp_ns - this->keyframeLocked(0).timestamp_ns >
		        static_cast<timepoint_ns>(touch_gap_ms) * U_TIME_1MS_IN_NS) {
			resetBiasesIfStale();
			this->dropWindowLocked();
			this->num_gap_restarts++;
		}

		// If the gap is too wide, just reset fusion.
		if (this->num_keyframes > 0 &&
		    time_ns_to_s(sample.timestamp_ns - this->keyframeLocked(0).timestamp_ns) >
		        kMaxTimeBetweenKeyframesSeconds) {
			if (!this->head && debug_get_bool_option_sensor_fusion_reset_stale_biases() &&
			    debug_get_bool_option_sensor_fusion_reset_biases()) {
				this->device.latest_accel_bias = this->device.calibrated_accel_bias;
				this->device.latest_gyro_bias = this->device.calibrated_gyro_bias;
				this->device.latest_accel_scale = this->device.calibrated_accel_scale;
			}
			this->resetLocked();
		}

		keyframe = &this->pushKeyframeLocked(sample);
	}

	// Write the sample of the found device
	writeSampleToKeyframe(this, *keyframe, observation, sample.camera_index);
}

bool
SensorFusion::newestKeyframeMissingCameraLocked() const
{
	if (this->num_keyframes < 2) {
		return false;
	}

	const Keyframe &newest = this->keyframeLocked(0);
	const Keyframe &previous = this->keyframeLocked(1);

	// Only the exposure right before says which cameras to expect, about one frame period back.
	if (newest.sealed || newest.mosaic_idx != previous.mosaic_idx ||
	    newest.timestamp_ns - previous.timestamp_ns > 30 * U_TIME_1MS_IN_NS) {
		return false;
	}

	for (uint32_t i = 0; i < previous.num_observations; i++) {
		bool found = false;
		for (uint32_t j = 0; j < newest.num_observations; j++) {
			if (newest.observations[j].camera_idx == previous.observations[i].camera_idx) {
				found = true;
				break;
			}
		}
		// That camera has already finished this exposure without the device: nothing more is coming from it.
		const uint32_t cam = previous.observations[i].camera_idx;
		if (!found && newest.mosaic_idx < this->camera_absent_ns.size() &&
		    cam < this->camera_absent_ns[newest.mosaic_idx].size()) {
			const timepoint_ns absent_ns = this->camera_absent_ns[newest.mosaic_idx][cam];
			found =
			    absent_ns != 0 && std::abs(absent_ns - newest.timestamp_ns) <= kKeyframeGroupingToleranceNs;
		}
		if (!found) {
			return true;
		}
	}

	return false;
}

void
SensorFusion::pushImuSample(const xrt_imu_sample &xr_sample)
{
	/*
	 * @note This deliberately runs without taking `this->thread`. We *really* do not want a heavy lock on the IMU
	 *       path, so the ring is a single-producer/single-consumer structure instead: we fill the slot first and
	 *       then publish it by bumping the count, and the fusion thread reads in the mirrored order. See
	 *       `imu_write_count` for more details.
	 */

	SF_TRACE(this, "IMU sample %" PRIi64 " for %d pushed.", xr_sample.timestamp_ns, this->device.id);

	// Convert from OpenXR to OpenCV coordinate space for the IMU sample
	xrt_imu_sample cv_sample = xr_sample;
	math_vec3_f64_convert_from_opencv(&cv_sample.accel_m_s2, &cv_sample.accel_m_s2);
	math_vec3_f64_convert_from_opencv(&cv_sample.gyro_rad_secs, &cv_sample.gyro_rad_secs);

	// Relaxed is enough to read the count back: this thread is its only writer.
	const uint64_t count = this->device.imu_write_count.load(std::memory_order_relaxed);

	/*
	 * Release fence, pairing with the acquire fence a reader takes before re-checking the count: a reader
	 * that sees any word of the store below also sees `count` itself, published by the previous push, and
	 * so notices that the slot it read was being overwritten.
	 */
	std::atomic_thread_fence(std::memory_order_release);

	this->device.imu_samples[count % kImuBufferSize].store(cv_sample);

	/*
	 * Release, so that a reader acquiring the new count is guaranteed to see the slot we just filled and
	 * never an older or half-written one.
	 */
	this->device.imu_write_count.store(count + 1, std::memory_order_release);

	/*
	 * The fusion thread parked a preintegration because the IMU had not reached the end of its interval
	 * yet, and this sample may be the one that closes it. Signalled *without* the mutex on purpose: taking
	 * it here would put the IMU thread behind whatever the fusion thread is chewing on, which is the one
	 * thing this path must never do. The cost is that a wakeup can be lost to that race, which just means
	 * waiting for the next sample at most a couple milliseconds later.
	 */
	if (this->waiting_on_imu.load(std::memory_order_relaxed)) {
		os_thread_helper_signal_locked(&this->thread);
	}

	return;
}

void
SensorFusion::waitIdle()
{
	while (true) {
		os_thread_helper_lock(&this->thread);
		const bool idle = this->sample_queue.empty() && !this->busy && !this->absent_wake_pending;
		os_thread_helper_unlock(&this->thread);

		if (idle) {
			return;
		}

		os_nanosleep(100 * U_TIME_1US_IN_NS);
	}
}

/*!
 * Turns a running hold's orientation on by the gyro samples since it was last turned, up to @p requested_time_ns, and
 * runs the lying-still test over them. Called with the hold's lock held, by every query of the pose, whichever kind:
 * only applications get the held pose, but while none asks (a headset lying dark, nothing running), the tracker's
 * own queries at the sensors' rate keep it turning, so it never falls behind the samples the IMU buffer still has.
 */
static void
turnUnseenHold(SensorFusion &fusion, const timepoint_ns requested_time_ns, std::span<xrt_imu_sample> samples_buf)
{
	SensorFusion::UnseenHold &hold = fusion.unseen_hold;
	uint32_t num_samples = 0;
	xrt_imu_sample first_after;

	if (requested_time_ns <= hold.anchor_ns) {
		return;
	}
	ImuCollectResult result = collectImuSamplesForRange(fusion.device, hold.anchor_ns, requested_time_ns,
	                                                    samples_buf, num_samples, first_after);
	if (result == ImuCollectResult::Truncated) {
		// The samples since it was last turned are gone already: it turns on by the newest still buffered.
		hold.anchor_ns = requested_time_ns - kUnseenHoldRecollectNs;
		result = collectImuSamplesForRange(fusion.device, hold.anchor_ns, requested_time_ns, samples_buf,
		                                   num_samples, first_after);
		if (result == ImuCollectResult::Truncated) {
			hold.anchor_ns = requested_time_ns;
			return;
		}
	}
	if ((result != ImuCollectResult::Ok && result != ImuCollectResult::NoSampleAfterEnd) || num_samples == 0) {
		return;
	}
	for (uint32_t i = 0; i < num_samples; i++) {
		const xrt_imu_sample &sample = samples_buf[i];
		const Vector3d raw_gyro = map_vec3_f64(sample.gyro_rad_secs);
		const double dt = time_ns_to_s(
		    std::clamp<timepoint_ns>(sample.timestamp_ns - hold.anchor_ns, 0, kUnseenHoldMaxStepNs));
		hold.gyro = raw_gyro - hold.gyro_bias;
		hold.Q_world_device *= quat_exp_so3(hold.gyro * dt);
		hold.anchor_ns = sample.timestamp_ns;

		// The lying-still test, over windows of kRestWindowNs.
		const double accel = map_vec3_f64(sample.accel_m_s2).norm();
		if (hold.rest_count == 0) {
			hold.rest_start_ns = sample.timestamp_ns;
			hold.rest_gyro_sum = Vector3d::Zero();
			hold.rest_accel_sum = 0.0;
			hold.rest_accel_sq = 0.0;
			hold.rest_block_start_ns = sample.timestamp_ns;
			hold.rest_block_count = 0;
			hold.rest_blocks = 0;
			hold.rest_block_sum = Vector3d::Zero();
		}
		hold.rest_count++;
		hold.rest_gyro_sum += raw_gyro;
		hold.rest_accel_sum += accel;
		hold.rest_accel_sq += accel * accel;
		hold.rest_block_count++;
		hold.rest_block_sum += raw_gyro;
		if (sample.timestamp_ns - hold.rest_block_start_ns >= kRestBlockNs) {
			if (hold.rest_block_count >= kRestMinBlockSamples) {
				const Vector3d block = hold.rest_block_sum / hold.rest_block_count;
				hold.rest_block_min = hold.rest_blocks == 0 ? block : hold.rest_block_min.cwiseMin(block);
				hold.rest_block_max = hold.rest_blocks == 0 ? block : hold.rest_block_max.cwiseMax(block);
				hold.rest_blocks++;
			}
			hold.rest_block_start_ns = sample.timestamp_ns;
			hold.rest_block_count = 0;
			hold.rest_block_sum = Vector3d::Zero();
		}
		if (sample.timestamp_ns - hold.rest_start_ns < kRestWindowNs) {
			continue;
		}
		const double n = static_cast<double>(hold.rest_count);
		hold.rest_count = 0;
		if (n < kRestMinSamples || hold.rest_blocks < kRestMinBlocks) {
			continue;
		}
		const Vector3d mean = hold.rest_gyro_sum / n;
		const double block_range = (hold.rest_block_max - hold.rest_block_min).maxCoeff();
		const double accel_mean = hold.rest_accel_sum / n;
		const double accel_var = MAX(0.0, hold.rest_accel_sq / n - accel_mean * accel_mean);
		if (block_range <= kRestBlockRangeRadS && mean.norm() <= kRestGyroMeanRadS &&
		    std::sqrt(accel_var) <= kRestAccelStdMS2) {
			if (hold.rest_bias_ns == 0 || hold.rest_bias_ns < hold.solve_time_ns) {
				const SensorFusion *const sf = &fusion;
				SF_INFO(sf,
				        "Device %d lies still out of view: gyro bias %.3f degrees a second "
				        "(the last solve's was %.3f).",
				        fusion.device.id, mean.norm() * 180.0 / M_PI,
				        hold.start_gyro_bias.norm() * 180.0 / M_PI);
			}
			hold.gyro_bias = mean;
			hold.rest_bias = mean;
			hold.rest_bias_ns = sample.timestamp_ns;
		}
	}
	hold.Q_world_device.normalize();
}

//! The device's origin from its neck, in the IMU's frame for a model turned by @p Qcv_imu_model (UnseenHold::lever).
static Vector3d
neckLever(const xrt_quat &Qcv_imu_model)
{
	// In the model's OpenCV axes the origin sits above (-y) and in front (+z) of the neck.
	const Vector3d lever_model(0.0, -0.001 * static_cast<double>(debug_get_num_option_sensor_fusion_neck_down_mm()),
	                           0.001 * static_cast<double>(debug_get_num_option_sensor_fusion_neck_back_mm()));
	return map_quat(Qcv_imu_model).cast<double>() * lever_model;
}

//! A hold starts where its pose is now: the neck stays there, the device turns about it.
static void
startNeck(SensorFusion::UnseenHold &hold, const xrt_quat &Qcv_imu_model)
{
	hold.lever = neckLever(Qcv_imu_model);
	hold.pivot = hold.T_world_device - hold.Q_world_device * hold.lever;
}

/*!
 * The pose of a device unseen since @p solve_time_ns for longer than the hold time, see @ref
 * SensorFusion::UnseenHold: in the OpenCV world, of the IMU, as the solve.
 *
 * The first call of a hold carries the solve on to @p hold_start_ns as the pose was handed out until then (not at all
 * when that is the solve's own time: a solve that came alone), every call turns the orientation on by the gyro samples
 * since the one before, and the position with it about the neck. Nothing is ever extrapolated: past the newest sample
 * the caller predicts with the gyro's rate.
 *
 * With @p solve_time_ns -1 the fusion has started over and has no solve yet (the solve arguments are unused): a hold
 * already running carries on, otherwise one starts from the last pose handed out. @return false when there is
 * neither.
 */
static bool
getUnseenPose(SensorFusion &fusion,
              const double world_gravity_mag,
              const timepoint_ns solve_time_ns,
              const xrt_pose &Tcv_world_device_solve,
              const xrt_vec3_f64 &solve_world_velocity,
              const xrt_vec3_f64 &solve_accel_bias,
              const xrt_vec3_f64 &solve_gyro_bias,
              const xrt_vec3_f64 &solve_accel_scale,
              const xrt_quat &Qcv_imu_model,
              const timepoint_ns hold_start_ns,
              const timepoint_ns requested_time_ns,
              std::span<xrt_imu_sample> samples_buf,
              timepoint_ns &out_time_ns,
              xrt_space_relation &out_relation)
{
	SensorFusion::UnseenHold &hold = fusion.unseen_hold;
	std::lock_guard<std::mutex> lock(hold.mutex);

	const Vector3d gyro_bias = map_vec3_f64(solve_gyro_bias);
	uint32_t num_samples = 0;
	xrt_imu_sample first_after;

	if (solve_time_ns < 0) {
		/*
		 * A hold is running while it has turned on past the last pose handed out from a solve, recently: one left
		 * from long ago has an orientation the gyro samples since no longer reach (the IMU buffer holds 5 s).
		 */
		const bool running = hold.solve_time_ns != 0 && hold.anchor_ns >= hold.last_ns &&
		                     requested_time_ns - hold.anchor_ns < kUnseenHoldRecollectNs;
		if (!running) {
			if (!hold.have_last || requested_time_ns - hold.last_ns >= kUnseenHoldRecollectNs) {
				return false;
			}
			hold.anchor_ns = hold.last_ns;
			hold.base_ns = hold.last_ns;
			hold.T_world_device = hold.last_T_world_device;
			hold.Q_world_device = hold.last_Q_world_device;
			hold.gyro = Vector3d::Zero();
			const bool rest_bias_recent =
			    hold.rest_bias_ns != 0 && hold.last_ns - hold.rest_bias_ns < kRestBiasKeepNs;
			hold.gyro_bias = rest_bias_recent ? hold.rest_bias : hold.last_gyro_bias;
			hold.start_gyro_bias = hold.last_gyro_bias;
			hold.rest_count = 0;
			startNeck(hold, hold.last_Qcv_imu_model);
		}
		if (hold.solve_time_ns != solve_time_ns) {
			const SensorFusion *const sf = &fusion;
			SF_INFO(sf,
			        "Device %d: the fusion started over and has no pose yet; its position is held where it "
			        "was %.0f ms ago, turning about the neck, its orientation follows the gyro until it is "
			        "solved again.",
			        fusion.device.id, time_ns_to_s(requested_time_ns - hold.anchor_ns) * 1000.0);
		}
		hold.solve_time_ns = solve_time_ns;
	} else if (solve_time_ns >= 0 && hold.solve_time_ns != solve_time_ns) {
		hold.solve_time_ns = solve_time_ns;
		hold.anchor_ns = solve_time_ns;
		hold.base_ns = solve_time_ns;
		hold.T_world_device = map_vec3(Tcv_world_device_solve.position).cast<double>();
		hold.Q_world_device = map_quat(Tcv_world_device_solve.orientation).cast<double>();
		hold.gyro = Vector3d::Zero();
		const bool rest_bias_recent =
		    hold.rest_bias_ns != 0 && solve_time_ns - hold.rest_bias_ns < kRestBiasKeepNs;
		hold.gyro_bias = rest_bias_recent ? hold.rest_bias : gyro_bias;
		hold.start_gyro_bias = gyro_bias;
		hold.rest_count = 0;

		const ImuCollectResult result =
		    hold_start_ns > solve_time_ns
		        ? collectImuSamplesForRange(fusion.device, solve_time_ns, hold_start_ns, samples_buf, num_samples,
		                                    first_after)
		        : ImuCollectResult::Ok;
		if ((result == ImuCollectResult::Ok || result == ImuCollectResult::NoSampleAfterEnd) && num_samples > 0) {
			const Vector3d gravity_vec = {0, world_gravity_mag, 0};
			const Vector3d accel_bias = map_vec3_f64(solve_accel_bias);
			const Vector3d accel_scale = map_vec3_f64(solve_accel_scale);
			Vector3d T_world_device = hold.T_world_device;
			Vector3d world_velocity = map_vec3_f64(solve_world_velocity);
			timepoint_ns pose_ns = solve_time_ns;
			for (uint32_t i = 0; i < num_samples; i++) {
				integrateOnce(pose_ns, samples_buf[i], T_world_device, hold.Q_world_device, world_velocity,
				              gravity_vec, accel_bias, gyro_bias, accel_scale);
			}
			hold.Q_world_device.normalize();
			if ((T_world_device - hold.T_world_device).norm() <= kUnseenHoldMaxCarryM) {
				hold.T_world_device = T_world_device;
			}
			hold.anchor_ns = pose_ns;
			hold.base_ns = pose_ns;
			hold.gyro = map_vec3_f64(samples_buf[num_samples - 1].gyro_rad_secs) - hold.gyro_bias;
		} else if (hold_start_ns > solve_time_ns) {
			// Nobody asked for a pose since well before the samples still buffered: it starts from the solve.
			hold.anchor_ns = requested_time_ns;
		}
		startNeck(hold, Qcv_imu_model);

		// Said once in a while: at the edge of every sensor's view a headset is held and found many times over.
		const timepoint_ns now_ns = os_monotonic_get_ns();
		if (hold.logged_ns == 0 || now_ns - hold.logged_ns > static_cast<timepoint_ns>(5) * U_TIME_1S_IN_NS) {
			const SensorFusion *const sf = &fusion;
			SF_INFO(sf,
			        "Device %d not seen for %.0f ms: its position is held, turning about the neck, its orientation "
			        "follows the gyro until it is seen again (gyro bias %.3f degrees a second, %s; %u more holds "
			        "since the last said).",
			        fusion.device.id, time_ns_to_s(requested_time_ns - solve_time_ns) * 1000.0,
			        hold.gyro_bias.norm() * 180.0 / M_PI,
			        rest_bias_recent ? "as read lying still" : "the last solve's", hold.unlogged);
			hold.logged_ns = now_ns;
			hold.unlogged = 0;
		} else {
			hold.unlogged++;
		}
	}

	/*
	 * A solve the tracker handed over since the time the hold's pose stands for, and the fusion has not folded in
	 * (it lags, or started over): seen there, so the hold stands on it, turning on from it, rather than keeping the
	 * device where it was for as long as the fusion takes.
	 */
	if (hold.pushed_ns > hold.base_ns && requested_time_ns - hold.pushed_ns < kUnseenHoldRecollectNs) {
		const xrt_quat &Qcv_imu_model_now = solve_time_ns < 0 ? hold.last_Qcv_imu_model : Qcv_imu_model;
		const Eigen::Quaterniond Q_imu_model = map_quat(Qcv_imu_model_now).cast<double>();
		hold.anchor_ns = hold.pushed_ns;
		hold.base_ns = hold.pushed_ns;
		hold.T_world_device = hold.pushed_T;
		hold.Q_world_device = (hold.pushed_Q_model * Q_imu_model.conjugate()).normalized();
		hold.gyro = Vector3d::Zero();
		startNeck(hold, Qcv_imu_model_now);
	}

	turnUnseenHold(fusion, requested_time_ns, samples_buf);

	out_relation = xrt_space_relation{
	    .relation_flags = static_cast<xrt_space_relation_flags>(
	        XRT_SPACE_RELATION_ORIENTATION_VALID_BIT | XRT_SPACE_RELATION_POSITION_VALID_BIT |
	        XRT_SPACE_RELATION_LINEAR_VELOCITY_VALID_BIT | XRT_SPACE_RELATION_ANGULAR_VELOCITY_VALID_BIT |
	        XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT),
	    .pose = XRT_POSE_IDENTITY,
	    .linear_velocity = XRT_VEC3_ZERO,
	    .angular_velocity = XRT_VEC3_ZERO,
	};
	const Vector3d lever_world = hold.Q_world_device * hold.lever;
	const Vector3d angular_world = hold.Q_world_device * hold.gyro;
	map_vec3(out_relation.pose.position) = (hold.pivot + lever_world).cast<float>();
	map_quat(out_relation.pose.orientation) = hold.Q_world_device.cast<float>();
	map_vec3(out_relation.angular_velocity) = angular_world.cast<float>();
	map_vec3(out_relation.linear_velocity) = angular_world.cross(lever_world).cast<float>();
	out_time_ns = hold.anchor_ns;
	return true;
}

//! Keeps the pose just handed out from a solve (OpenCV world, of the IMU) for a hold after the fusion starts over.
static void
keepLastPose(SensorFusion &fusion,
             const xrt_space_relation &relation,
             timepoint_ns pose_ns,
             const xrt_vec3_f64 &gyro_bias,
             const xrt_quat &Qcv_imu_model)
{
	SensorFusion::UnseenHold &hold = fusion.unseen_hold;
	std::lock_guard<std::mutex> lock(hold.mutex);
	hold.have_last = true;
	hold.last_ns = pose_ns;
	hold.last_T_world_device = map_vec3(relation.pose.position).cast<double>();
	hold.last_Q_world_device = map_quat(relation.pose.orientation).cast<double>();
	hold.last_gyro_bias = map_vec3_f64(gyro_bias);
	hold.last_Qcv_imu_model = Qcv_imu_model;
}

void
SensorFusion::getTrackedPose(timepoint_ns requested_time_ns,
                             timepoint_ns &out_time_ns,
                             xrt_space_relation &out_relation,
                             bool for_app)
{
	out_relation = XRT_SPACE_RELATION_ZERO;

	// Only a device worn on the head is held; a controller's pose is the driver's to hold (rift_radio.c).
	const timepoint_ns hold_after_ns =
	    this->head ? static_cast<timepoint_ns>(debug_get_num_option_sensor_fusion_hold_after_ms()) * U_TIME_1MS_IN_NS
	               : 0;
	std::array<xrt_imu_sample, kImuBufferSize> samples_buf;

	os_thread_helper_lock(&this->thread);

	if (!device.has_latest_solve) {
		os_thread_helper_unlock(&this->thread);
		// Started over (or never solved): applications get the held pose rather than none.
		xrt_quat last_Qcv_imu_model;
		{
			std::lock_guard<std::mutex> lock(this->unseen_hold.mutex);
			last_Qcv_imu_model = this->unseen_hold.last_Qcv_imu_model;
		}
		if (for_app && hold_after_ns > 0 &&
		    getUnseenPose(*this, 0.0, -1, xrt_pose{}, xrt_vec3_f64{}, xrt_vec3_f64{}, xrt_vec3_f64{},
		                  xrt_vec3_f64{}, last_Qcv_imu_model, 0, requested_time_ns, samples_buf, out_time_ns,
		                  out_relation)) {
			{
				std::lock_guard<std::mutex> lock(this->unseen_hold.mutex);
				this->unseen_hold.app_holding = true;
			}
			math_quat_rotate(&out_relation.pose.orientation, &last_Qcv_imu_model, &out_relation.pose.orientation);
			math_pose_convert_from_opencv(&out_relation.pose, &out_relation.pose);
			math_vec3_convert_from_opencv(&out_relation.linear_velocity, &out_relation.linear_velocity);
			math_vec3_convert_from_opencv(&out_relation.angular_velocity, &out_relation.angular_velocity);
		} else if (!for_app && hold_after_ns > 0) {
			/*
			 * The tracker's own query keeps a running hold turning, and gets it once it stands on a solve handed over
			 * since the fusion started over: where the device was just found, turned on by the gyro, so the next frames
			 * find it near and the fusion has its next keyframe. Given nothing, as before, the tracker found a headset
			 * seen again after a blackout only by the slow search.
			 */
			xrt_space_relation held = XRT_SPACE_RELATION_ZERO;
			timepoint_ns held_ns = 0;
			bool on_solve = false;
			if (getUnseenPose(*this, 0.0, -1, xrt_pose{}, xrt_vec3_f64{}, xrt_vec3_f64{}, xrt_vec3_f64{},
			                  xrt_vec3_f64{}, last_Qcv_imu_model, 0, requested_time_ns, samples_buf, held_ns,
			                  held)) {
				std::lock_guard<std::mutex> lock(this->unseen_hold.mutex);
				on_solve = this->unseen_hold.pushed_ns != 0 &&
				           this->unseen_hold.base_ns == this->unseen_hold.pushed_ns;
			}
			if (on_solve) {
				out_relation = held;
				out_time_ns = held_ns;
				math_quat_rotate(&out_relation.pose.orientation, &last_Qcv_imu_model, &out_relation.pose.orientation);
				math_pose_convert_from_opencv(&out_relation.pose, &out_relation.pose);
				math_vec3_convert_from_opencv(&out_relation.linear_velocity, &out_relation.linear_velocity);
				math_vec3_convert_from_opencv(&out_relation.angular_velocity, &out_relation.angular_velocity);
			}
		}
		return;
	}

	double world_gravity_mag = this->snapshot.world_gravity_mag;
	timepoint_ns latest_solve_time_ns = this->device.latest_solve_time_ns;
	xrt_pose Tcv_world_device = this->device.Tcv_world_device_latest;
	xrt_vec3_f64 world_velocity = this->device.latest_world_velocity;
	xrt_vec3_f64 accel_bias = this->device.latest_accel_bias;
	xrt_vec3_f64 gyro_bias = this->device.latest_gyro_bias;
	xrt_vec3_f64 accel_scale = this->device.latest_accel_scale;
	xrt_quat Qcv_imu_model = this->device.latest_Qcv_imu_model;
	const xrt_vec3 blend_offset = this->device.blend_offset;
	const timepoint_ns blend_offset_ns = this->device.blend_offset_ns;

	os_thread_helper_unlock(&this->thread);

	/*
	 * Held once unseen past the hold time; and on, re-placed rather than carried, by a solve that came alone while
	 * held: one solve after a gap the IMU no longer tied to the last one has no velocity worth carrying the pose with
	 * (in a recorded session the view went on sliding at a metre a second from one, the wrong way).
	 */
	bool hold_now = false;
	bool alone = false;
	if (hold_after_ns > 0) {
		std::lock_guard<std::mutex> lock(this->unseen_hold.mutex);
		SensorFusion::UnseenHold &hold = this->unseen_hold;
		if (latest_solve_time_ns != hold.seen_latest_ns) {
			hold.seen_prev_ns = hold.seen_latest_ns;
			hold.seen_latest_ns = latest_solve_time_ns;
		}
		alone = hold.seen_prev_ns == 0 || latest_solve_time_ns - hold.seen_prev_ns > hold_after_ns;
		/*
		 * Held from the fusion's newest solve: carried on from one far older, the pose runs off (the IMU alone, then
		 * the extrapolated relation). While held, solves the tracker hands over before the fusion has folded them in
		 * are followed (see getUnseenPose).
		 */
		hold_now = requested_time_ns - latest_solve_time_ns > hold_after_ns || (alone && hold.app_holding);
	}
	const timepoint_ns hold_start_ns = alone ? latest_solve_time_ns : latest_solve_time_ns + hold_after_ns;
	if (!for_app && hold_now) {
		/*
		 * The tracker's own query starts and turns the hold, so the hold keeps up with the IMU while no application
		 * asks (a headset lying dark with nothing running). It gets the pose it always got (below), carried on from the
		 * last solve by the IMU, for as long as the IMU samples since still bridge to a new keyframe; past that the
		 * carried pose runs off (a metre a second in a recorded session), and the held one is where the next frames
		 * find a headset seen again: turned back to the sensors, it stood about where it was lost.
		 */
		xrt_space_relation held = XRT_SPACE_RELATION_ZERO;
		timepoint_ns held_ns = 0;
		getUnseenPose(*this, world_gravity_mag, latest_solve_time_ns, Tcv_world_device, world_velocity,
		              accel_bias, gyro_bias, accel_scale, Qcv_imu_model, hold_start_ns, requested_time_ns,
		              samples_buf, held_ns, held);
		if (!imuBridges(this->device, latest_solve_time_ns, requested_time_ns)) {
			out_relation = held;
			out_time_ns = held_ns;
			math_quat_rotate(&out_relation.pose.orientation, &Qcv_imu_model, &out_relation.pose.orientation);
			math_pose_convert_from_opencv(&out_relation.pose, &out_relation.pose);
			math_vec3_convert_from_opencv(&out_relation.linear_velocity, &out_relation.linear_velocity);
			math_vec3_convert_from_opencv(&out_relation.angular_velocity, &out_relation.angular_velocity);
			return;
		}
	}
	if (for_app && hold_now) {
		getUnseenPose(*this, world_gravity_mag, latest_solve_time_ns, Tcv_world_device, world_velocity,
		              accel_bias, gyro_bias, accel_scale, Qcv_imu_model, hold_start_ns, requested_time_ns,
		              samples_buf, out_time_ns, out_relation);
		{
			std::lock_guard<std::mutex> lock(this->unseen_hold.mutex);
			this->unseen_hold.app_holding = true;
		}
		math_quat_rotate(&out_relation.pose.orientation, &Qcv_imu_model, &out_relation.pose.orientation);
		// What is left of the last correction's blend fades out on the held pose as on the carried one.
		out_relation.pose.position = out_relation.pose.position +
		                             decayedBlendOffset(blend_offset, blend_offset_ns, blendNowNs(), this->head);

		math_pose_convert_from_opencv(&out_relation.pose, &out_relation.pose);
		math_vec3_convert_from_opencv(&out_relation.linear_velocity, &out_relation.linear_velocity);
		math_vec3_convert_from_opencv(&out_relation.angular_velocity, &out_relation.angular_velocity);
		return;
	}
	if (for_app && hold_after_ns > 0) {
		std::lock_guard<std::mutex> lock(this->unseen_hold.mutex);
		this->unseen_hold.app_holding = false;
	}

	bool integrate_to = true;

	if (requested_time_ns <= latest_solve_time_ns) {
		SF_TRACE(this, "Requested time is before our latest sample, can't work backwards.");
		integrate_to = false;
	}

	uint32_t num_samples = 0;
	std::optional<xrt_imu_sample> first_after;

	/*
	 * Asked for at the latest solve's own time, or before an IMU sample has come in after it: the latest solve as it
	 * is. The relation history has the pose the solve before carried on to there, which the latest replaced: a query
	 * there got the old pose, and an application's got the new solve's blend offset on top of it, a step of the whole
	 * correction the wrong way and back on the next frame (asking right after each exposure, as replays do), and the
	 * tracker's prior for the other cameras' views of the exposure missed what the first had found.
	 */
	bool at_solve = requested_time_ns == latest_solve_time_ns;

	if (integrate_to) {
		xrt_imu_sample raw_first_after;
		const ImuCollectResult result = collectImuSamplesForRange(this->device,         //
		                                                          latest_solve_time_ns, //
		                                                          requested_time_ns,    //
		                                                          samples_buf,          //
		                                                          num_samples,          //
		                                                          raw_first_after);     //

		// Check if we got it OK
		if (result != ImuCollectResult::Ok && result != ImuCollectResult::NoSampleAfterEnd) {
			SF_TRACE(this, "IMU data collection for dead reckoning failed, got %d",
			         static_cast<int>(result));
			integrate_to = false;
		}

		if (num_samples == 0) {
			SF_TRACE(this, "No IMU data found for dead reckoning");
			integrate_to = false;
			at_solve = result == ImuCollectResult::Ok || result == ImuCollectResult::NoSampleAfterEnd;
		}

		if (result == ImuCollectResult::NoSampleAfterEnd) {
			first_after = std::nullopt;
		} else {
			first_after = raw_first_after;
		}
	}

	if (debug_get_num_option_sensor_fusion_at_solve() < (for_app ? 1 : 2)) {
		at_solve = false;
	}

	if (integrate_to) {
		integrateToTimestamp(                                                 //
		    world_gravity_mag,                                                //
		    latest_solve_time_ns,                                             //
		    Tcv_world_device,                                                 //
		    world_velocity,                                                   //
		    accel_bias,                                                       //
		    gyro_bias,                                                        //
		    accel_scale,                                                      //
		    std::span<const xrt_imu_sample>(samples_buf.data(), num_samples), //
		    first_after,                                                      //
		    out_relation);                                                    //
		out_time_ns = samples_buf[num_samples - 1].timestamp_ns;

		SF_TRACE(this, "Used dead reckoning for pose at ts %" PRIi64, requested_time_ns);
	} else if (at_solve) {
		out_relation = xrt_space_relation{
		    .relation_flags = static_cast<xrt_space_relation_flags>(
		        XRT_SPACE_RELATION_ORIENTATION_VALID_BIT | XRT_SPACE_RELATION_POSITION_VALID_BIT |
		        XRT_SPACE_RELATION_LINEAR_VELOCITY_VALID_BIT | XRT_SPACE_RELATION_ORIENTATION_TRACKED_BIT |
		        XRT_SPACE_RELATION_POSITION_TRACKED_BIT),
		    .pose = Tcv_world_device,
		    .linear_velocity = XRT_VEC3_ZERO,
		    .angular_velocity = XRT_VEC3_ZERO,
		};
		map_vec3(out_relation.linear_velocity) = map_vec3_f64(world_velocity).cast<float>();
		// The turn rate: the gyro's first reading after it, else what the history has there.
		if (first_after.has_value()) {
			map_vec3(out_relation.angular_velocity) =
			    (map_quat(Tcv_world_device.orientation).cast<double>() *
			     (map_vec3_f64(first_after->gyro_rad_secs) - map_vec3_f64(gyro_bias)))
			        .cast<float>();
			out_relation.relation_flags = static_cast<xrt_space_relation_flags>(
			    out_relation.relation_flags | XRT_SPACE_RELATION_ANGULAR_VELOCITY_VALID_BIT);
		} else {
			xrt_space_relation history = XRT_SPACE_RELATION_ZERO;
			m_relation_history_get(this->device.relation_history, latest_solve_time_ns, &history);
			if ((history.relation_flags & XRT_SPACE_RELATION_ANGULAR_VELOCITY_VALID_BIT) != 0) {
				out_relation.angular_velocity = history.angular_velocity;
				out_relation.relation_flags = static_cast<xrt_space_relation_flags>(
				    out_relation.relation_flags | XRT_SPACE_RELATION_ANGULAR_VELOCITY_VALID_BIT);
			}
		}
		out_time_ns = latest_solve_time_ns;

		SF_TRACE(this, "Used the latest solve for pose at ts %" PRIi64, requested_time_ns);
	} else {
		m_relation_history_get(this->device.relation_history, requested_time_ns, &out_relation);
		out_time_ns = requested_time_ns;

		SF_TRACE(this, "Used relation history for pose at ts %" PRIi64, requested_time_ns);
	}

	if (for_app && hold_after_ns > 0 && (out_relation.relation_flags & XRT_SPACE_RELATION_POSITION_VALID_BIT) != 0) {
		keepLastPose(*this, out_relation, out_time_ns, gyro_bias, Qcv_imu_model);
	}

	math_quat_rotate(&out_relation.pose.orientation, &Qcv_imu_model, &out_relation.pose.orientation);

	if (for_app) {
		out_relation.pose.position = out_relation.pose.position +
		                             decayedBlendOffset(blend_offset, blend_offset_ns, blendNowNs(), this->head);
	}

	// Convert to OpenXR coordinate space before outputting
	math_pose_convert_from_opencv(&out_relation.pose, &out_relation.pose);
	math_vec3_convert_from_opencv(&out_relation.linear_velocity, &out_relation.linear_velocity);
	math_vec3_convert_from_opencv(&out_relation.angular_velocity, &out_relation.angular_velocity);

	SF_TRACE(this,
	         "Pose get from %" PRIi64 " to %" PRIi64
	         " succeeded.\n"
	         "Pose: %f,%f,%f\t%f,%f,%f,%f\n"
	         "Velocity: %f,%f,%f\t%f,%f,%f",
	         latest_solve_time_ns, out_time_ns, out_relation.pose.position.x, out_relation.pose.position.y,
	         out_relation.pose.position.z, out_relation.pose.orientation.x, out_relation.pose.orientation.y,
	         out_relation.pose.orientation.z, out_relation.pose.orientation.w, out_relation.linear_velocity.x,
	         out_relation.linear_velocity.y, out_relation.linear_velocity.z, out_relation.angular_velocity.x,
	         out_relation.angular_velocity.y, out_relation.angular_velocity.z);

	return;
}

void
SensorFusion::resetLocked()
{
	// Reset the active sensor fusion problem
	this->problem->reset();

	/*
	 * Dropping the window is a counter reset. Nothing reads a slot beyond `num_keyframes`, so the stale
	 * contents are unreachable and do not need wiping.
	 */
	this->keyframe_head = 0;
	this->num_keyframes = 0;

	this->waiting_on_imu.store(false, std::memory_order_relaxed);
	this->num_late_samples_dropped = 0;

	this->device.resetLocked();
}

void
SensorFusion::dropWindowLocked()
{
	/*
	 * As resetLocked, but the IMU ring stays: it is written without the lock, and the intervals read it by timestamp,
	 * so the samples before the reset do no harm.
	 */
	this->problem->reset();
	this->keyframe_head = 0;
	this->num_keyframes = 0;
	this->waiting_on_imu.store(false, std::memory_order_relaxed);
	m_relation_history_clear(this->device.relation_history);
	this->device.has_latest_solve = false;
	this->device.blend_offset = xrt_vec3{0.0f, 0.0f, 0.0f};
	this->device.blend_offset_ns = 0;
	for (auto &preintegration : this->device.preintegrations) {
		preintegration = DevicePreintegration::Identity(DevicePreintegrationState::Dirty);
	}
}

void
SensorFusion::preintegrateDeviceLocked(bool &work_remaining, bool &wants_imu_wakeup)
{
	ImuBias<ImuBiasJet> bias = ImuBias<double>(map_vec3_f64(this->device.latest_accel_bias),  //
	                                           map_vec3_f64(this->device.latest_gyro_bias),   //
	                                           map_vec3_f64(this->device.latest_accel_scale)) //
	                               .seed();

	/*
	 * `age` names the keyframe an interval *ends* at, so the oldest keyframe in the window is skipped:
	 * there is no predecessor left in the window to integrate it from.
	 */
	for (uint32_t end_age = 0; end_age + 1 < this->num_keyframes; end_age++) {
		auto &preintegration = this->preintegrationLocked(end_age);

		// Doesn't need to be worked on
		if (!preintegration.dirty()) {
			continue;
		}

		const uint32_t start_age = end_age + 1;

		const auto &end_keyframe = this->keyframeLocked(end_age);
		Keyframe *start_keyframe = &this->keyframeLocked(start_age);

		if (end_keyframe.timestamp_ns == start_keyframe->timestamp_ns) {
			/*
			 * Nothing to integrate over. Identity carries a zero whitening matrix, so the factor
			 * contributes nothing rather than contributing something wrong.
			 */
			preintegration = DevicePreintegration::Identity(DevicePreintegrationState::Empty);
			continue;
		}

		assert(end_keyframe.timestamp_ns > start_keyframe->timestamp_ns);

		std::array<xrt_imu_sample, kMaxImuSamplesPerKeyframe> samples_buf;
		uint32_t num_samples = 0;
		xrt_imu_sample first_after;

		const ImuCollectResult result = collectImuSamplesForRange(device,                       //
		                                                          start_keyframe->timestamp_ns, //
		                                                          end_keyframe.timestamp_ns,    //
		                                                          samples_buf,                  //
		                                                          num_samples,                  //
		                                                          first_after);                 //

		switch (result) {
		case ImuCollectResult::Ok: break;

		case ImuCollectResult::Lapped:
			SF_WARN(this, "IMU ring lapped while collecting samples, fusion is running slow.");
			/*
			 * A retry can succeed once the fusion thread has caught up, but hammering it from the
			 * IMU path would only make it slower, so this waits for the next camera sample.
			 */
			work_remaining = true;
			continue;

		case ImuCollectResult::Overflow:
			SF_WARN(this,
			        "More than %u IMU samples between keyframes at %" PRIi64 " and %" PRIi64
			        ", leaving the interval unconstrained.",
			        kMaxImuSamplesPerKeyframe, start_keyframe->timestamp_ns, end_keyframe.timestamp_ns);

			/*
			 * Retrying cannot help, since the range only ever grows. Make the interval explicitly
			 * empty so that it's not going to be checked again.
			 */
			preintegration = DevicePreintegration::Identity(DevicePreintegrationState::Empty);
			continue;

		case ImuCollectResult::Truncated:
			SF_WARN(this,
			        "IMU samples between keyframes at %" PRIi64 " and %" PRIi64
			        " have already left the ring, leaving the interval unconstrained.",
			        start_keyframe->timestamp_ns, end_keyframe.timestamp_ns);

			// Same as an overflow, the missing samples are never coming back.
			preintegration = DevicePreintegration::Identity(DevicePreintegrationState::Empty);
			continue;

		case ImuCollectResult::NoSampleAfterEnd:
			/*
			 * The IMU has not reached the end of this interval yet. The sample that lands past it
			 * is what unblocks this, so ask pushImuSample() to wake us when one does.
			 */
			work_remaining = true;
			wants_imu_wakeup = true;
			continue;
		}

		/*
		 * preintegrate() needs at least a single sample to run correctly.
		 *
		 * @todo Have it work with zero samples if we have an IMU sample *after*.
		 */
		if (num_samples < 1) {
			SF_DEBUG(this,
			         "Only %u IMU samples between keyframes at %" PRIi64 " and %" PRIi64
			         ", leaving the interval unconstrained.",
			         num_samples, start_keyframe->timestamp_ns, end_keyframe.timestamp_ns);

			preintegration = DevicePreintegration::Identity(DevicePreintegrationState::Empty);
			continue;
		}

		const double accel_noise_scale =
		    this->head ? static_cast<double>(debug_get_float_option_sensor_fusion_head_accel_noise())
		               : static_cast<double>(debug_get_float_option_sensor_fusion_touch_accel_noise());
		preintegration.imu_preintegration = preintegrate(std::span<const xrt_imu_sample>(samples_buf.data(),
		                                                                                 num_samples), //
		                                                 first_after,                                  //
		                                                 bias,                                         //
		                                                 start_keyframe->timestamp_ns,                 //
		                                                 end_keyframe.timestamp_ns,                    //
		                                                 accel_noise_scale);                           //

		preintegration.state = DevicePreintegrationState::Integrated;

		SF_TRACE(this, "Preintegrated IMU between %" PRIi64 " and %" PRIi64 ". (dt %lf)",
		         start_keyframe->timestamp_ns, end_keyframe.timestamp_ns, preintegration.imu_preintegration.dt);
	}
}

bool
SensorFusion::tickLocked(bool have_new_input)
{
	if (!this->dirty) {
		return false;
	}

	/*
	 * Set by anything that wants to be run again, so that a preintegration left unfinished is retried rather than
	 * silently forgotten until the next camera sample happens along.
	 */
	bool work_remaining = false;
	/*
	 * Narrower than the above: only work that a *new IMU sample* can unblock, which is the only work worth having
	 * the IMU path wake us up for.
	 */
	bool wants_imu_wakeup = false;

	this->preintegrateDeviceLocked(work_remaining, wants_imu_wakeup);

	this->waiting_on_imu.store(wants_imu_wakeup, std::memory_order_relaxed);

	/*
	 * Deliberately not gated on `work_remaining`. buildLocked() already leaves an interval that has not integrated
	 * out of the problem, so the worst an unfinished one costs is that its device's newest keyframe sits out this
	 * solve and joins the next.
	 */
	bool run_fusion = false;
	if (have_new_input) {
		run_fusion = this->buildFusionLocked();
	}

	this->dirty = work_remaining;

	return run_fusion;
}

}; // namespace xrt::tracking::constellation::optimizer::sensor_fusion
