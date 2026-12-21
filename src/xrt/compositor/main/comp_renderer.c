// Copyright 2019-2026, Collabora, Ltd.
// Copyright 2024-2026, NVIDIA CORPORATION.
// SPDX-FileCopyrightText: 2026 Aditya Mehra <aix.m@outlook.com>
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Compositor rendering code.
 * @author Lubosz Sarnecki <lubosz.sarnecki@collabora.com>
 * @author Jakob Bornecrantz <jakob@collabora.com>
 * @author Rylie Pavlik <rylie.pavlik@collabora.com>
 * @author Moshi Turner <moshiturner@protonmail.com>
 * @ingroup comp_main
 */

#include "render/render_interface.h"
#include "render/render_output_settings.h"
#include "xrt/xrt_defines.h"
#include "xrt/xrt_frame.h"
#include "xrt/xrt_compositor.h"
#include "xrt/xrt_results.h"

#include "os/os_time.h"
#include "os/os_threading.h"

#include "math/m_api.h"
#include "math/m_matrix_2x2.h"
#include "math/m_space.h"

#include "util/u_misc.h"
#include "util/u_notice.h"
#include "util/u_screenshot.h"
#include "util/u_trace_marker.h"
#include "util/u_distortion_mesh.h"
#include "util/u_sink.h"
#include "util/u_var.h"
#include "util/u_frame_times_widget.h"
#include "util/u_debug.h"

#include "util/comp_render.h"
#include "util/comp_high_level_render.h"

#include "main/comp_frame.h"
#include "main/comp_mirror_to_debug_gui.h"

#ifdef XRT_FEATURE_WINDOW_PEEK
#include "main/comp_window_peek.h"
#endif

#include "vk/vk_helpers.h"
#include "vk/vk_cmd.h"
#include "vk/vk_image_readback_to_xf_pool.h"
#include "vk/vk_submit_helpers.h"

#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <inttypes.h>
#include <unistd.h>
#include <assert.h>
#include <math.h>


/*
 * Scratch images in 16-bit float (RiftLinux, HDR): layers keep values above white (HDR) and full
 * precision until the distortion pass; 0 = the old 8-bit sRGB images.
 */
DEBUG_GET_ONCE_BOOL_OPTION(float_scratch, "XRT_COMPOSITOR_FLOAT_SCRATCH", true)

DEBUG_GET_ONCE_LOG_OPTION(comp_frame_lag_level, "XRT_COMP_FRAME_LAG_LOG_AS_LEVEL", U_LOGGING_WARN)
#define LOG_FRAME_LAG(...) U_LOG_IFL(debug_get_log_option_comp_frame_lag_level(), u_log_get_global_level(), __VA_ARGS__)

/*
 *
 * Helper macros for adding semaphores to lists.
 *
 */

#define ADD_WAIT(LIST, SEMAPHORE, STAGE, IS_TIMELINE)                                                                  \
	do {                                                                                                           \
		VkSemaphore _semaphore = SEMAPHORE;                                                                    \
		if (_semaphore != VK_NULL_HANDLE) {                                                                    \
			if (IS_TIMELINE) {                                                                             \
				vk_semaphore_list_wait_add_timeline(&LIST, _semaphore, (uint64_t)frame_id, STAGE);     \
			} else {                                                                                       \
				vk_semaphore_list_wait_add_binary(&LIST, _semaphore, STAGE);                           \
			}                                                                                              \
		}                                                                                                      \
	} while (false)

#define ADD_SIGNAL(LIST, SEMAPHORE, IS_TIMELINE)                                                                       \
	do {                                                                                                           \
		VkSemaphore _semaphore = SEMAPHORE;                                                                    \
		if (_semaphore != VK_NULL_HANDLE) {                                                                    \
			if (IS_TIMELINE) {                                                                             \
				vk_semaphore_list_signal_add_timeline(&LIST, _semaphore, (uint64_t)frame_id);          \
			} else {                                                                                       \
				vk_semaphore_list_signal_add_binary(&LIST, _semaphore);                                \
			}                                                                                              \
		}                                                                                                      \
	} while (false)


/*
 *
 * Private struct(s).
 *
 */

/*!
 * What is the source of the FoV values used for the final image that the
 * compositor produces and is sent to the hardware (or software).
 */
enum comp_target_fov_source
{
	/*!
	 * The FoV values used for the final target is taken from the
	 * distortion information on the @ref xrt_hmd_parts struct.
	 */
	COMP_TARGET_FOV_SOURCE_DISTORTION,

	/*!
	 * The FoV values used for the final target is taken from the
	 * those returned from the device's get_views.
	 */
	COMP_TARGET_FOV_SOURCE_DEVICE_VIEWS,
};

/*!
 * Holds associated vulkan objects and state to render with a distortion.
 *
 * @ingroup comp_main
 */
struct comp_renderer
{
	//! @name Durable members
	//! @brief These don't require the images to be created and don't depend on it.
	//! @{

	//! The compositor we were created by
	struct comp_compositor *c;
	struct comp_settings *settings;

	struct comp_mirror_to_debug_gui mirror_to_debug_gui;

	/*!
	 * RiftLinux: this frame shows the headset pure black, no layers (the headset not worn, its driver asked:
	 * u_notice_display_black_requested), and whether the last frame presented did.
	 */
	bool black;
	bool black_shown;

	/*!
	 * RiftLinux, the frame log (RIFTLINUX_FRAME_LOG=1): this frame's display time, head pose and the first equirect
	 * and quad layer's poses, as the frame's poses were made; written out once the frame is shown.
	 */
	struct
	{
		bool valid;
		int64_t display_ns;
		uint32_t layers;
		struct xrt_pose head, equirect, quad;
		bool have_equirect, have_quad;
	} frame_log;

	//! RiftLinux, the slow-frame log: inside the frame's recording, when the poses were made and recording ended.
	int64_t slow_pose_ns, slow_recorded_ns;
	//! RiftLinux, the slow-frame log: inside the submit, the last frame's fence, the queue's lock, vkQueueSubmit.
	int64_t slow_fence_ms_x100, slow_lock_ms_x100, slow_call_ms_x100;

	/*!
	 * RiftLinux: the memory screenshots read the views back into (u_screenshot.h), made on the asking thread by
	 * @ref renderer_screenshot_prepare and kept; the lock covers it against the compositor's copy.
	 */
	struct
	{
		struct os_mutex lock;
		struct render_buffer buffers[2];
	} shot;

	//! @}

	//! @name Image-dependent members
	//! @{

	//! Index of the current buffer/image
	int32_t acquired_buffer;

	//! Which buffer was last submitted and has a fence pending.
	int32_t fenced_buffer;

	/*!
	 * The render pass used to render to the target, it depends on the
	 * target's format so will be recreated each time the target changes.
	 */
	struct render_gfx_render_pass target_render_pass;

	/*!
	 * Array of "rendering" target resources equal in size to the number of
	 * comp_target images. Each target resources holds all of the resources
	 * needed to render to that target and its views.
	 */
	struct render_gfx_target_resources *rtr_array;

	/*!
	 * Array of fences equal in size to the number of comp_target images.
	 */
	VkFence *fences;

	/*!
	 * The number of renderings/fences we've created: set from comp_target when we use that data.
	 */
	uint32_t buffer_count;

	/*!
	 * Only relevant when using present modes from VK_KHR_shared_presentable_image,
	 * tracks whether we have waited on the shared present semaphore at least once,
	 * subsequents present waits are redundant and can be skipped.
	 */
	bool shared_present_semaphore_wait_once;

	//! @}
};


/*
 *
 * Functions.
 *
 */

static void
renderer_wait_queue_idle(struct comp_renderer *r)
{
	COMP_TRACE_MARKER();
	struct vk_bundle *vk = &r->c->base.vk;

	vk_queue_lock(vk->main_queue);
	vk->vkQueueWaitIdle(vk->main_queue->queue);
	vk_queue_unlock(vk->main_queue);
}

//! The size of view @p i's read-back for a screenshot, 0 until the compositor has drawn into its views.
static VkDeviceSize
screenshot_view_bytes(const struct comp_renderer *r, uint32_t i, bool *out_half)
{
	const struct comp_scratch_single_images *cssi = &r->c->scratch.views[i].cssi;
	*out_half = cssi->info.format == VK_FORMAT_R16G16B16A16_SFLOAT;
	return (VkDeviceSize)cssi->info.width * cssi->info.height * (*out_half ? 8 : 4);
}

/*!
 * On the screenshot's asking thread (u_screenshot_provider): the read-back memory for both views, made once and
 * mapped, CPU-cached where the GPU offers it (reading back from uncached memory is slow). Making it here kept the
 * compositor's frame from waiting for it: a frame was shown up to 0.3 s late when the copy made and read its own.
 */
static bool
renderer_screenshot_prepare(void *ctx)
{
	struct comp_renderer *r = ctx;
	struct vk_bundle *vk = &r->c->base.vk;
	bool ok = true;
	bool made = false;
	const int64_t start_ns = os_monotonic_get_ns();
	os_mutex_lock(&r->shot.lock);
	for (uint32_t i = 0; i < 2 && ok; i++) {
		bool half;
		const VkDeviceSize size = screenshot_view_bytes(r, i, &half);
		struct render_buffer *b = &r->shot.buffers[i];
		if (size == 0) {
			ok = false;
			break;
		}
		if (b->buffer != VK_NULL_HANDLE && b->size == size) {
			continue;
		}
		if (b->buffer != VK_NULL_HANDLE) {
			render_buffer_unmap(vk, b);
			render_buffer_fini(vk, b);
		}
		VkResult ret = render_buffer_init(vk, b, VK_BUFFER_USAGE_TRANSFER_DST_BIT,
		                                  VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
		                                      VK_MEMORY_PROPERTY_HOST_COHERENT_BIT |
		                                      VK_MEMORY_PROPERTY_HOST_CACHED_BIT,
		                                  size);
		if (ret != VK_SUCCESS) {
			ret = render_buffer_init(vk, b, VK_BUFFER_USAGE_TRANSFER_DST_BIT,
			                         VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
			                         size);
		}
		if (ret == VK_SUCCESS) {
			ret = render_buffer_map(vk, b);
		}
		made = true;
		if (ret != VK_SUCCESS) {
			render_buffer_fini(vk, b);
			memset(b, 0, sizeof(*b));
			ok = false;
		}
	}
	os_mutex_unlock(&r->shot.lock);
	if (made && ok) {
		COMP_INFO(r->c, "Screenshot: read-back memory made in %.1f ms", (double)(os_monotonic_get_ns() - start_ns) / 1e6);
	}
	return ok;
}

/*!
 * A screenshot waits for this frame (u_screenshot.h): the views the layers were drawn into, before the lens pass, as
 * the frame left them (the queue is idle), copied into the read-back memory made for it; black while the headset shows
 * black. The compositor only records and waits for the GPU's copy; reading and writing happen on the asking thread.
 */
static void
renderer_screenshot(struct comp_renderer *r, const struct chl_frame_state *frame_state, uint32_t view_count)
{
	struct comp_compositor *c = r->c;
	struct vk_bundle *vk = &c->base.vk;
	struct u_screenshot_view views[2] = {0};
	const uint32_t count = view_count < 2 ? view_count : 2;
	struct render_output_settings settings;
	render_output_settings_get(&settings);
	const int64_t start_ns = os_monotonic_get_ns();

	os_mutex_lock(&r->shot.lock);
	VkResult ret = VK_SUCCESS;
	for (uint32_t i = 0; i < count; i++) {
		const struct comp_scratch_single_images *cssi = &c->scratch.views[i].cssi;
		bool half;
		const VkDeviceSize size = screenshot_view_bytes(r, i, &half);
		views[i].width = cssi->info.width;
		views[i].height = cssi->info.height;
		views[i].format = half ? U_SCREENSHOT_RGBA16F : U_SCREENSHOT_RGBA8_SRGB;
		views[i].fov = c->xdev->hmd->distortion.fov[i];
		views[i].pixels = r->black ? NULL : r->shot.buffers[i].mapped;
		if (r->shot.buffers[i].buffer == VK_NULL_HANDLE || r->shot.buffers[i].size != size) {
			ret = VK_ERROR_OUT_OF_HOST_MEMORY; // Not made for these views (they changed since).
		}
	}

	if (ret == VK_SUCCESS && !r->black) {
		const VkImageSubresourceRange range = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
		struct vk_cmd_pool *pool = &c->nr.distortion_pool;
		VkCommandBuffer cmd = VK_NULL_HANDLE;
		vk_cmd_pool_lock(pool);
		ret = vk_cmd_pool_create_and_begin_cmd_buffer_locked(vk, pool, 0, &cmd);
		for (uint32_t i = 0; i < count && ret == VK_SUCCESS; i++) {
			const struct comp_scratch_single_images *cssi = &c->scratch.views[i].cssi;
			const VkImage image = cssi->images[frame_state->scratch_state.views[i].index].image;
			vk_cmd_image_barrier_gpu_locked(vk, cmd, image, VK_ACCESS_SHADER_READ_BIT,
			                                VK_ACCESS_TRANSFER_READ_BIT, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
			                                VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, range);
			const VkBufferImageCopy region = {
			    .imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1},
			    .imageExtent = {views[i].width, views[i].height, 1},
			};
			vk->vkCmdCopyImageToBuffer(cmd, image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
			                           r->shot.buffers[i].buffer, 1, &region);
			vk_cmd_image_barrier_gpu_locked(vk, cmd, image, VK_ACCESS_TRANSFER_READ_BIT,
			                                VK_ACCESS_SHADER_READ_BIT, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
			                                VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, range);
		}
		if (cmd != VK_NULL_HANDLE) {
			const VkResult end = vk->vkEndCommandBuffer(cmd);
			if (ret == VK_SUCCESS) {
				ret = end;
			}
			if (ret == VK_SUCCESS) {
				ret = vk_cmd_pool_submit_cmd_buffer_locked(vk, pool, cmd);
			}
		}
		vk_cmd_pool_unlock(pool);
		if (cmd != VK_NULL_HANDLE) {
			// The copy done before the command buffer goes and the memory is read.
			renderer_wait_queue_idle(r);
			vk_cmd_pool_lock(pool);
			vk->vkFreeCommandBuffers(vk->device, pool->pool, 1, &cmd);
			vk_cmd_pool_unlock(pool);
		}
	}
	os_mutex_unlock(&r->shot.lock);
	COMP_INFO(c, "Screenshot: views copied in %.1f ms%s", (double)(os_monotonic_get_ns() - start_ns) / 1e6,
	          r->black ? " (black)" : "");

	if (ret != VK_SUCCESS) {
		COMP_ERROR(c, "Screenshot: copying the views failed (%s)", vk_result_string(ret));
		u_screenshot_deliver(views, 0, 0.0f);
		return;
	}
	u_screenshot_deliver(views, count, settings.tonemap_shoulder);
}

static void
calc_viewport_data(struct comp_renderer *r,
                   struct render_viewport_data out_viewport_data[XRT_MAX_VIEWS],
                   size_t view_count)
{
	struct comp_compositor *c = r->c;

	bool pre_rotate = false;
	if (r->c->target->surface_transform & VK_SURFACE_TRANSFORM_ROTATE_90_BIT_KHR ||
	    r->c->target->surface_transform & VK_SURFACE_TRANSFORM_ROTATE_270_BIT_KHR) {
		COMP_SPEW(c, "Swapping width and height, since we are pre rotating");
		pre_rotate = true;
	}

	int w_i32 = pre_rotate ? r->c->xdev->hmd->screens[0].h_pixels : r->c->xdev->hmd->screens[0].w_pixels;
	int h_i32 = pre_rotate ? r->c->xdev->hmd->screens[0].w_pixels : r->c->xdev->hmd->screens[0].h_pixels;

	float scale_x = (float)r->c->target->width / (float)w_i32;
	float scale_y = (float)r->c->target->height / (float)h_i32;

	for (uint32_t i = 0; i < view_count; ++i) {
		struct xrt_view *v = &r->c->xdev->hmd->views[i];
		if (pre_rotate) {
			out_viewport_data[i] = (struct render_viewport_data){
			    .x = (uint32_t)(v->viewport.y_pixels * scale_x),
			    .y = (uint32_t)(v->viewport.x_pixels * scale_y),
			    .w = (uint32_t)(v->viewport.h_pixels * scale_x),
			    .h = (uint32_t)(v->viewport.w_pixels * scale_y),
			};
		} else {
			out_viewport_data[i] = (struct render_viewport_data){
			    .x = (uint32_t)(v->viewport.x_pixels * scale_x),
			    .y = (uint32_t)(v->viewport.y_pixels * scale_y),
			    .w = (uint32_t)(v->viewport.w_pixels * scale_x),
			    .h = (uint32_t)(v->viewport.h_pixels * scale_y),
			};
		}
	}
}

static void
calc_vertex_rot_data(struct comp_renderer *r, struct xrt_matrix_2x2 out_vertex_rots[XRT_MAX_VIEWS], size_t view_count)
{
	bool pre_rotate = false;
	if (r->c->target->surface_transform & VK_SURFACE_TRANSFORM_ROTATE_90_BIT_KHR ||
	    r->c->target->surface_transform & VK_SURFACE_TRANSFORM_ROTATE_270_BIT_KHR) {
		COMP_SPEW(r->c, "Swapping width and height, since we are pre rotating");
		pre_rotate = true;
	}

	const struct xrt_matrix_2x2 rotation_90_cw = {{
	    .vecs =
	        {
	            {0, 1},
	            {-1, 0},
	        },
	}};

	for (uint32_t i = 0; i < view_count; i++) {
		// Get the view.
		struct xrt_view *v = &r->c->xdev->hmd->views[i];

		// Copy data.
		struct xrt_matrix_2x2 rot = v->rot;

		// Should we rotate.
		if (pre_rotate) {
			m_mat2x2_multiply(&rot, &rotation_90_cw, &rot);
		}

		out_vertex_rots[i] = rot;
	}
}

/*!
 * How long to spread the begin/end scanout poses over, in nanoseconds.
 *
 * This is not @ref xrt_device_compositor_info::scanout_time_ns: a globally
 * refreshing panel lights every pixel at once, so it gets 0 here even when it
 * reports a large scanout time. Returns 0 whenever no compensation applies,
 * which is not an error.
 */
static inline int64_t
calc_scanout_compensation_ns(struct comp_renderer *r)
{
	struct xrt_device *xdev = r->c->xdev;

	if (xdev == NULL || !xdev->supported.compositor_info) {
		return 0;
	}

	struct xrt_device_compositor_mode compositor_mode = {
	    .frame_interval_ns = r->c->frame_interval_ns,
	};
	struct xrt_device_compositor_info device_compositor_info = {0};
	xrt_result_t xret = xrt_device_get_compositor_info( //
	    xdev,                                           //
	    &compositor_mode,                               //
	    &device_compositor_info);                       //

	if (xret != XRT_SUCCESS) {
		COMP_WARN(r->c, "xrt_device_get_compositor_info failed, assuming 0 scanout time");
		return 0;
	}

	switch (device_compositor_info.panel_refresh_type) {
	case XRT_PANEL_REFRESH_TYPE_ROLLING:
		if (device_compositor_info.scanout_direction == XRT_SCANOUT_DIRECTION_TOP_TO_BOTTOM) {
			return device_compositor_info.scanout_time_ns;
		} else {
			COMP_SPEW(r->c,
			          "Unable to apply rolling scanout compensation, only "
			          "DIRECTION_TOP_TO_BOTTOM is supported");
			return 0;
		}
	case XRT_PANEL_REFRESH_TYPE_GLOBAL:
		/*!
		 * The entire panel refreshes at once, so there is no scanout
		 * spread to compensate for and the begin/end poses coincide.
		 */
		return 0;
	}

	//! No default case above, so a new refresh type warns at compile time.
	return 0;
}

static void
calc_pose_data(struct comp_renderer *r,
               enum comp_target_fov_source fov_source,
               struct xrt_fov out_fovs[XRT_MAX_VIEWS],
               struct xrt_pose out_world_scanout_begin[XRT_MAX_VIEWS],
               struct xrt_pose out_world_scanout_end[XRT_MAX_VIEWS],
               struct xrt_pose out_eye[XRT_MAX_VIEWS],
               uint32_t view_count)
{
	COMP_TRACE_MARKER();

	struct xrt_vec3 default_eye_relation = {
	    0.063000f, /*! @todo get actual ipd_meters */
	    0.0f,
	    0.0f,
	};

	struct xrt_space_relation head_relation[2] = XRT_SPACE_RELATION_ZERO;
	struct xrt_fov xdev_fovs[XRT_MAX_VIEWS] = XRT_STRUCT_INIT;
	struct xrt_pose xdev_poses[2][XRT_MAX_VIEWS] = XRT_STRUCT_INIT;

	// Determine view type based on view count
	enum xrt_view_type view_type = (view_count == 1) ? XRT_VIEW_TYPE_MONO : XRT_VIEW_TYPE_STEREO;

	const int64_t scanout_time_ns = calc_scanout_compensation_ns(r);

	int64_t begin_timestamp_ns = r->c->frame.rendering.predicted_display_time_ns;
	int64_t end_timestamp_ns = begin_timestamp_ns + scanout_time_ns;

	// Pose at beginning of scanout
	xrt_result_t xret = xrt_device_get_view_poses( //
	    r->c->xdev,                                //
	    &default_eye_relation,                     //
	    begin_timestamp_ns,                        // at_timestamp_ns
	    view_type,                                 //
	    view_count,                                //
	    &head_relation[0],                         // out_head_relation
	    xdev_fovs,                                 // out_fovs
	    xdev_poses[0]);                            //
	if (xret != XRT_SUCCESS) {
		struct u_pp_sink_stack_only sink;
		u_pp_delegate_t dg = u_pp_sink_stack_only_init(&sink);
		u_pp_xrt_result(dg, xret);
		U_LOG_E("xrt_device_get_view_poses failed: %s", sink.buffer);
		return;
	}

	// Pose at end of scanout
	if (scanout_time_ns != 0) {
		xret = xrt_device_get_view_poses( //
		    r->c->xdev,                   //
		    &default_eye_relation,        //
		    end_timestamp_ns,             // at_timestamp_ns
		    view_type,                    //
		    view_count,                   //
		    &head_relation[1],            // out_head_relation
		    xdev_fovs,                    // out_fovs
		    xdev_poses[1]);               // out_poses
		if (xret != XRT_SUCCESS) {
			struct u_pp_sink_stack_only sink;
			u_pp_delegate_t dg = u_pp_sink_stack_only_init(&sink);
			u_pp_xrt_result(dg, xret);
			U_LOG_E("xrt_device_get_view_poses failed: %s", sink.buffer);
			return;
		}
	} else {
		for (size_t i = 0; i < XRT_MAX_VIEWS; ++i) {
			xdev_poses[1][i] = xdev_poses[0][i];
		}
		head_relation[1] = head_relation[0];
	}

	struct xrt_fov dist_fov[XRT_MAX_VIEWS] = XRT_STRUCT_INIT;
	for (uint32_t i = 0; i < view_count; i++) {
		dist_fov[i] = r->c->xdev->hmd->distortion.fov[i];
	}

	bool use_xdev = false; // Probably what we want.

	switch (fov_source) {
	case COMP_TARGET_FOV_SOURCE_DISTORTION: use_xdev = false; break;
	case COMP_TARGET_FOV_SOURCE_DEVICE_VIEWS: use_xdev = true; break;
	}

	for (uint32_t i = 0; i < view_count; i++) {
		const struct xrt_fov fov = use_xdev ? xdev_fovs[i] : dist_fov[i];
		const struct xrt_pose eye_pose_scanout_start = xdev_poses[0][i];
		const struct xrt_pose eye_pose_scanout_end = xdev_poses[1][i];

		struct xrt_space_relation result_scanout_start = {0};
		struct xrt_space_relation result_scanout_end = {0};
		struct xrt_relation_chain xrc = {0};

		m_relation_chain_push_pose_if_not_identity(&xrc, &eye_pose_scanout_start);
		m_relation_chain_push_relation(&xrc, &head_relation[0]);
		m_relation_chain_resolve(&xrc, &result_scanout_start);

		xrc = (struct xrt_relation_chain){0};

		m_relation_chain_push_pose_if_not_identity(&xrc, &eye_pose_scanout_end);
		m_relation_chain_push_relation(&xrc, &head_relation[1]);
		m_relation_chain_resolve(&xrc, &result_scanout_end);

		// Results to callers.
		out_fovs[i] = fov;
		out_world_scanout_begin[i] = result_scanout_start.pose;
		out_world_scanout_end[i] = result_scanout_end.pose;
		out_eye[i] = eye_pose_scanout_start;

		// For remote rendering targets.
		r->c->base.frame_params.fovs[i] = fov;
		r->c->base.frame_params.poses[i] = result_scanout_start.pose;
	}
}

//! @pre comp_target_has_images(r->c->target)
static void
renderer_build_rendering_target_resources(struct comp_renderer *r,
                                          struct render_gfx_target_resources *rtr,
                                          uint32_t index)
{
	COMP_TRACE_MARKER();

	struct comp_compositor *c = r->c;

	VkImageView image_view = r->c->target->images[index].view;
	VkExtent2D extent = {r->c->target->width, r->c->target->height};

	render_gfx_target_resources_init( //
	    rtr,                          //
	    &c->nr,                       //
	    &r->target_render_pass,       //
	    image_view,                   //
	    extent);                      //
}

/*!
 * @pre comp_target_has_images(r->c->target)
 * Update r->buffer_count before calling.
 */
static void
renderer_create_renderings_and_fences(struct comp_renderer *r)
{
	assert(r->fences == NULL);
	if (r->buffer_count == 0) {
		COMP_ERROR(r->c, "Requested 0 command buffers.");
		return;
	}

	COMP_DEBUG(r->c, "Allocating %d Command Buffers.", r->buffer_count);

	struct vk_bundle *vk = &r->c->base.vk;

	bool use_compute = r->settings->use_compute;
	if (!use_compute) {
		r->rtr_array = U_TYPED_ARRAY_CALLOC(struct render_gfx_target_resources, r->buffer_count);

		render_gfx_render_pass_init(       //
		    &r->target_render_pass,        // rgrp
		    &r->c->nr,                     // struct render_resources
		    r->c->target->format,          //
		    r->c->target->present_load_op, // load_op
		    r->c->target->final_layout);   // final_layout

		for (uint32_t i = 0; i < r->buffer_count; ++i) {
			renderer_build_rendering_target_resources(r, &r->rtr_array[i], i);
		}
	}

	r->fences = U_TYPED_ARRAY_CALLOC(VkFence, r->buffer_count);

	for (uint32_t i = 0; i < r->buffer_count; i++) {
		VkFenceCreateInfo fence_info = {
		    .sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO,
		    .flags = VK_FENCE_CREATE_SIGNALED_BIT,
		};

		VkResult ret = vk->vkCreateFence( //
		    vk->device,                   //
		    &fence_info,                  //
		    NULL,                         //
		    &r->fences[i]);               //
		if (ret != VK_SUCCESS) {
			COMP_ERROR(r->c, "vkCreateFence: %s", vk_result_string(ret));
		}

		char buf[] = "Comp Renderer X_XXXX_XXXX";
		snprintf(buf, ARRAY_SIZE(buf), "Comp Renderer %u", i);
		VK_NAME_FENCE(vk, r->fences[i], buf);
	}
}

static void
renderer_close_renderings_and_fences(struct comp_renderer *r)
{
	struct vk_bundle *vk = &r->c->base.vk;
	// Renderings
	if (r->buffer_count > 0 && r->rtr_array != NULL) {
		for (uint32_t i = 0; i < r->buffer_count; i++) {
			render_gfx_target_resources_fini(&r->rtr_array[i]);
		}

		// Close the render pass used for rendering to the target.
		render_gfx_render_pass_fini(&r->target_render_pass);

		free(r->rtr_array);
		r->rtr_array = NULL;
	}

	// Fences
	if (r->buffer_count > 0 && r->fences != NULL) {
		for (uint32_t i = 0; i < r->buffer_count; i++) {
			vk->vkDestroyFence(vk->device, r->fences[i], NULL);
			r->fences[i] = VK_NULL_HANDLE;
		}
		free(r->fences);
		r->fences = NULL;
	}

	r->buffer_count = 0;
	r->acquired_buffer = -1;
	r->fenced_buffer = -1;
}

/*!
 * @brief Ensure that target images and renderings are created, if possible.
 *
 * @param r Self pointer
 * @param force_recreate If true, will tear down and re-create images and renderings, e.g. for a resize
 *
 * @returns true if images and renderings are ready and created.
 *
 * @private @memberof comp_renderer
 * @ingroup comp_main
 */
static bool
renderer_ensure_images_and_renderings(struct comp_renderer *r, bool force_recreate)
{
	struct comp_compositor *c = r->c;
	struct comp_target *target = c->target;

	if (!comp_target_check_ready(target)) {
		// Not ready, so can't render anything.
		return false;
	}

	// We will create images if we don't have any images or if we were told to recreate them.
	bool create = force_recreate || !comp_target_has_images(target) || (r->buffer_count == 0);
	if (!create) {
		return true;
	}

	COMP_DEBUG(c, "Creating images and renderings (force_recreate: %s).", force_recreate ? "true" : "false");

	/*
	 * This makes sure that any pending command buffer has completed
	 * and all resources referred by it can now be manipulated. This
	 * make sure that validation doesn't complain. This is done
	 * during resize so isn't time critical.
	 */
	renderer_wait_queue_idle(r);

	// Make we sure we destroy all dependent things before creating new images.
	renderer_close_renderings_and_fences(r);

	VkImageUsageFlags image_usage = 0;
	if (r->settings->use_compute) {
		image_usage |= VK_IMAGE_USAGE_STORAGE_BIT;
	} else {
		image_usage |= VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT;
	}

	if (c->peek) {
		image_usage |= VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
	}

	struct comp_target_create_images_info info = {
	    .extent =
	        {
	            .width = r->c->settings.preferred.width,
	            .height = r->c->settings.preferred.height,
	        },
	    .image_usage = image_usage,
	    .color_space = r->settings->color_space,
	    .present_mode = r->settings->present_mode,
	};

	static_assert(ARRAY_SIZE(info.formats) == ARRAY_SIZE(r->c->settings.formats), "Miss-match format array sizes");
	for (uint32_t i = 0; i < r->c->settings.format_count; i++) {
		info.formats[info.format_count++] = r->c->settings.formats[i];
	}

	comp_target_create_images(target, &info, r->c->base.vk.main_queue);

	bool pre_rotate = false;
	if (target->surface_transform & VK_SURFACE_TRANSFORM_ROTATE_90_BIT_KHR ||
	    target->surface_transform & VK_SURFACE_TRANSFORM_ROTATE_270_BIT_KHR) {
		pre_rotate = true;
	}

	// @todo: is it safe to fail here?
	if (!render_distortion_images_ensure(&r->c->nr, &r->c->base.vk, r->c->xdev, pre_rotate))
		return false;

	r->buffer_count = r->c->target->image_count;

	renderer_create_renderings_and_fences(r);

	assert(r->buffer_count != 0);

	return true;
}

//! Create renderer and initialize non-image-dependent members
static void
renderer_init(struct comp_renderer *r, struct comp_compositor *c, VkExtent2D scratch_extent)
{
	COMP_TRACE_MARKER();

	r->c = c;
	r->settings = &c->settings;

	// RiftLinux: screenshots (u_screenshot.h).
	os_mutex_init(&r->shot.lock);
	const struct u_screenshot_provider provider = {.prepare = renderer_screenshot_prepare, .ctx = r};
	u_screenshot_set_provider(&provider);

	r->acquired_buffer = -1;
	r->fenced_buffer = -1;
	r->rtr_array = NULL;

	// Setup the scratch images: 16-bit float if the GPU can store, render to and sample it, else 8-bit sRGB.
	VkFormat scratch_format = VK_FORMAT_R8G8B8A8_SRGB;
	if (debug_get_bool_option_float_scratch()) {
		struct vk_bundle *vk = &c->base.vk;
		VkFormatProperties props = {0};
		vk->vkGetPhysicalDeviceFormatProperties(vk->physical_device, VK_FORMAT_R16G16B16A16_SFLOAT, &props);
		const VkFormatFeatureFlags needed = VK_FORMAT_FEATURE_STORAGE_IMAGE_BIT |
		                                    VK_FORMAT_FEATURE_COLOR_ATTACHMENT_BIT |
		                                    VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT |
		                                    VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT;
		if ((props.optimalTilingFeatures & needed) == needed) {
			scratch_format = VK_FORMAT_R16G16B16A16_SFLOAT;
		} else {
			COMP_WARN(c, "16-bit float scratch images not supported, using 8-bit sRGB (no HDR)");
		}
	}
	COMP_INFO(c, "Scratch images: %s", scratch_format == VK_FORMAT_R16G16B16A16_SFLOAT ? "16-bit float (HDR)"
	                                                                                   : "8-bit sRGB");
	bool bret = chl_scratch_ensure( //
	    &c->scratch,                // scratch
	    &c->nr,                     // struct render_resources
	    c->nr.view_count,           // view_count
	    scratch_extent,             // extent
	    scratch_format);            // format
	if (!bret) {
		COMP_ERROR(c, "chl_scratch_ensure: false");
		assert(bret && "Whelp, can't return a error. But should never really fail.");
	}

	// Try to early-allocate these, in case we can.
	renderer_ensure_images_and_renderings(r, false);

	struct vk_bundle *vk = &r->c->base.vk;

	VkResult ret = comp_mirror_init( //
	    &r->mirror_to_debug_gui,     //
	    vk,                          //
	    &c->shaders,                 //
	    scratch_extent);             //
	if (ret != VK_SUCCESS) {
		COMP_ERROR(c, "comp_mirror_init: %s", vk_result_string(ret));
		assert(false && "Whelp, can't return a error. But should never really fail.");
	}
}

static void
renderer_wait_for_last_fence(struct comp_renderer *r)
{
	COMP_TRACE_MARKER();

	if (r->fenced_buffer < 0) {
		return;
	}

	struct vk_bundle *vk = &r->c->base.vk;
	VkResult ret;

	ret = vk->vkWaitForFences(vk->device, 1, &r->fences[r->fenced_buffer], VK_TRUE, UINT64_MAX);
	if (ret != VK_SUCCESS) {
		COMP_ERROR(r->c, "vkWaitForFences: %s", vk_result_string(ret));
	}

	r->fenced_buffer = -1;
}

static inline bool
requires_present_acquire_wait(struct comp_renderer *r)
{
	/*!
	 * With shared presentable images there is only one image
	 * shared between the presentation layer and the compositor,
	 *
	 * We only need to wait on the first "acquire image",
	 * subsueqent frames waiting is redundant.
	 */
	if (comp_target_is_shared_presentable_image(r->c->target)) {
		if (r->shared_present_semaphore_wait_once) {
			return false;
		}
		r->shared_present_semaphore_wait_once = true;
	}

	return true;
}

static XRT_CHECK_RESULT VkResult
renderer_submit_queue(struct comp_renderer *r, VkCommandBuffer cmd, VkPipelineStageFlags pipeline_stage_flag)
{
	COMP_TRACE_MARKER();

	struct vk_bundle *vk = &r->c->base.vk;
	int64_t frame_id = r->c->frame.rendering.id;
	VkResult ret;

	assert(frame_id >= 0);


	/*
	 * Wait for previous frame's work to complete.
	 */

	// Wait for the last fence, if any.
	const int64_t t_fence_ns = (int64_t)os_monotonic_get_ns();
	renderer_wait_for_last_fence(r);
	r->slow_fence_ms_x100 = ((int64_t)os_monotonic_get_ns() - t_fence_ns) / 10000;
	assert(r->fenced_buffer < 0);

	assert(r->acquired_buffer >= 0);
	ret = vk->vkResetFences(vk->device, 1, &r->fences[r->acquired_buffer]);
	VK_CHK_AND_RET(ret, "vkResetFences");


	/*
	 * Semaphore and queue submit info setup.
	 */

	struct comp_target *ct = r->c->target;
	struct vk_semaphore_list_wait wait_sems = XRT_STRUCT_INIT;
	struct vk_semaphore_list_signal signal_sems = XRT_STRUCT_INIT;
	struct vk_submit_info_builder builder = XRT_STRUCT_INIT;

	if (requires_present_acquire_wait(r)) {
		ADD_WAIT(wait_sems, ct->semaphores.present_complete, pipeline_stage_flag, false);
	}

	// Add signal semaphore (render_complete to target).
	ADD_SIGNAL(signal_sems, ct->semaphores.render_complete, ct->semaphores.render_complete_is_timeline);

	// RiftLinux: motion smoothing's optical flow (its own queue) waits on this frame's work.
	const VkSemaphore motion_semaphore = render_motion_signal_semaphore(&r->c->nr);
	ADD_SIGNAL(signal_sems, motion_semaphore, false);

	// Build the submit info struct, handles all of the semaphores for us.
	vk_submit_info_builder_prepare( //
	    &builder,                   //
	    &wait_sems,                 //
	    &cmd,                       //
	    1,                          //
	    &signal_sems,               //
	    NULL);                      //

	// Everything prepared, now we are submitting.
	comp_target_mark_submit_begin(ct, frame_id, os_monotonic_get_ns());

	/*
	 * The renderer command buffer pool is only accessed from one thread,
	 * this satisfies the `_locked` requirement of the function. This lets
	 * us avoid taking a lot of locks. The queue lock will be taken by
	 * @ref vk_cmd_submit_locked tho.
	 */
	// RiftLinux: as vk_cmd_submit_locked, timed apart (the queue's lock, the driver's submit) for the slow-frame log.
	const int64_t t_lock_ns = (int64_t)os_monotonic_get_ns();
	vk_queue_lock(vk->main_queue);
	const int64_t t_locked_ns = (int64_t)os_monotonic_get_ns();
	ret = vk->vkQueueSubmit(vk->main_queue->queue, 1, &builder.submit_info, r->fences[r->acquired_buffer]);
	vk_queue_unlock(vk->main_queue);
	r->slow_lock_ms_x100 = (t_locked_ns - t_lock_ns) / 10000;
	r->slow_call_ms_x100 = ((int64_t)os_monotonic_get_ns() - t_locked_ns) / 10000;
	if (ret != VK_SUCCESS) {
		VK_ERROR(vk, "vkQueueSubmit: %s", vk_result_string(ret));
	}
	if (motion_semaphore != VK_NULL_HANDLE) {
		render_motion_submitted(&r->c->nr, ret == VK_SUCCESS);
	}

	// We have now completed the submit, even if we failed.
	comp_target_mark_submit_end(ct, frame_id, os_monotonic_get_ns());

	// Check after marking as submit complete.
	VK_CHK_AND_RET(ret, "vk_cmd_submit_locked");

	// This buffer now have a pending fence.
	r->fenced_buffer = r->acquired_buffer;

	return ret;
}

static void
renderer_acquire_swapchain_image(struct comp_renderer *r)
{
	COMP_TRACE_MARKER();

	uint32_t buffer_index = 0;
	VkResult ret;

	assert(r->acquired_buffer < 0);

	if (!renderer_ensure_images_and_renderings(r, false)) {
		// Not ready yet.
		return;
	}
	ret = comp_target_acquire(r->c->target, &buffer_index);

	while ((ret == VK_ERROR_OUT_OF_DATE_KHR) || (ret == VK_SUBOPTIMAL_KHR)) {
		COMP_DEBUG(r->c, "Received %s.", vk_result_string(ret));

		if (!renderer_ensure_images_and_renderings(r, true)) {
			// Failed on force recreate.
			COMP_ERROR(r->c,
			           "renderer_acquire_swapchain_image: comp_target_acquire was out of date, force "
			           "re-create image and renderings failed. Probably the target disappeared.");
			return;
		}

		/* Acquire image again to silence validation error */
		ret = comp_target_acquire(r->c->target, &buffer_index);
	}

	if (ret != VK_SUCCESS) {
		COMP_ERROR(r->c, "comp_target_acquire: %s", vk_result_string(ret));
	}

	r->acquired_buffer = buffer_index;
}

static void
renderer_resize(struct comp_renderer *r)
{
	if (!comp_target_check_ready(r->c->target)) {
		// Can't create images right now.
		// Just close any existing renderings.
		renderer_close_renderings_and_fences(r);
		return;
	}
	// Force recreate.
	renderer_ensure_images_and_renderings(r, true);
}

static bool
renderer_present_swapchain_image(struct comp_renderer *r, uint64_t desired_present_time_ns, uint64_t present_slop_ns)
{
	COMP_TRACE_MARKER();

	VkResult ret;

	assert(!comp_frame_is_invalid_locked(&r->c->frame.rendering));
	uint64_t render_complete_signal_value = (uint64_t)r->c->frame.rendering.id;

	ret = comp_target_present(        //
	    r->c->target,                 //
	    r->c->base.vk.main_queue,     //
	    r->acquired_buffer,           //
	    render_complete_signal_value, //
	    desired_present_time_ns,      //
	    present_slop_ns);             //
	r->acquired_buffer = -1;

	if (ret == VK_ERROR_OUT_OF_DATE_KHR || ret == VK_SUBOPTIMAL_KHR) {
		renderer_resize(r);
		return ret != VK_ERROR_OUT_OF_DATE_KHR;
	}
	if (ret != VK_SUCCESS) {
		COMP_ERROR(r->c, "vk_swapchain_present: %s", vk_result_string(ret));
		return false;
	}
	return true;
}

// RiftLinux, the frame log (defined below, with its capture).
static void
frame_log_write(struct comp_renderer *r, int64_t desired_present_ns, int64_t shown_ns);

static void
renderer_wait_for_present(struct comp_renderer *r, uint64_t desired_present_time_ns)
{
	struct comp_compositor *c = r->c;

	if (!comp_target_check_ready(c->target)) {
		return;
	}

	// For estimating frame misses.
	uint64_t before_ns = os_monotonic_get_ns();

	if (c->target->wait_for_present_supported) {
		// reasonable timeout
		time_duration_ns timeout_ns = c->frame_interval_ns * 2.5f;

		// @note we don't actually care about the return value, just swallow errors, anything *critical* that
		// may be returned will be handled quite soon by later calls
		VkResult result = comp_target_wait_for_present(c->target, timeout_ns);
		(void)result;

		assert(result != VK_ERROR_EXTENSION_NOT_PRESENT);
	} else {
		/*
		 * For direct mode this makes us wait until the last frame has been
		 * actually shown to the user, this avoids us missing that we have
		 * missed a frame and miss-predicting the next frame.
		 *
		 * Not all drivers follow this behaviour, so KHR_present_wait
		 * should be preferred in all circumstances.
		 *
		 * Only do this if we are ready.
		 */

		// Do the acquire
		renderer_acquire_swapchain_image(r);
	}

	// How long did it take?
	uint64_t after_ns = os_monotonic_get_ns();
	frame_log_write(r, (int64_t)desired_present_time_ns, (int64_t)after_ns);

	/*
	 * Make sure we at least waited 1ms before warning. Then check
	 * if we are more then 1ms behind when we wanted to present.
	 */
	if (before_ns + U_TIME_1MS_IN_NS < after_ns && //
	    desired_present_time_ns + U_TIME_1MS_IN_NS < after_ns) {
		uint64_t diff_ns = after_ns - desired_present_time_ns;
		double diff_ms_f = time_ns_to_ms_f(diff_ns);
		LOG_FRAME_LAG("Compositor probably missed frame by %.2fms", diff_ms_f);
	}

	/*
	 * Display timing (RiftLinux): when each frame was shown (the wait above returns then: present wait, or the
	 * acquire blocking until then) against when it was meant to be, summed up every 10 s. On NVIDIA with a leased
	 * display (Wayland) frames come late by a varying amount and the lower part of the picture swam
	 * (NVIDIA bug 5372097); this measures it without a headset on.
	 */
	static struct
	{
		int64_t start_ns;
		uint32_t count, late, early;
		float values[1024];
		float max_ms;
	} st;
	const float late_ms = (float)(((int64_t)after_ns - (int64_t)desired_present_time_ns) / 1e6);
	if (st.start_ns == 0) {
		st.start_ns = (int64_t)after_ns;
	}
	if (st.count < ARRAY_SIZE(st.values)) {
		st.values[st.count] = late_ms;
	}
	st.count++;
	st.late += late_ms > 1.0f ? 1 : 0;
	st.early += late_ms < -1.0f ? 1 : 0;
	st.max_ms = st.count == 1 || late_ms > st.max_ms ? late_ms : st.max_ms;
	if ((int64_t)after_ns - st.start_ns >= 10LL * U_TIME_1S_IN_NS) {
		const uint32_t n = st.count < ARRAY_SIZE(st.values) ? st.count : (uint32_t)ARRAY_SIZE(st.values);
		// Insertion sort: at most a thousand values every 10 s.
		for (uint32_t i = 1; i < n; i++) {
			const float v = st.values[i];
			uint32_t j = i;
			while (j > 0 && st.values[j - 1] > v) {
				st.values[j] = st.values[j - 1];
				j--;
			}
			st.values[j] = v;
		}
		COMP_INFO(c,
		          "Display timing: %u frames shown vs planned, median %+.2f ms, 10 %% %+.2f, 90 %% %+.2f, max "
		          "%+.2f; later than 1 ms %u, earlier %u (%s)",
		          st.count, n ? st.values[n / 2] : 0.0f, n ? st.values[n / 10] : 0.0f, n ? st.values[n * 9 / 10] : 0.0f,
		          st.max_ms, st.late, st.early, c->target->wait_for_present_supported ? "present wait" : "acquire");
		memset(&st, 0, sizeof(st));
	}
}

static void
renderer_fini(struct comp_renderer *r)
{
	struct vk_bundle *vk = &r->c->base.vk;

	// RiftLinux: no more screenshots (waits for one being taken), then their memory.
	u_screenshot_set_provider(NULL);
	for (uint32_t i = 0; i < 2; i++) {
		if (r->shot.buffers[i].buffer != VK_NULL_HANDLE) {
			render_buffer_unmap(vk, &r->shot.buffers[i]);
			render_buffer_fini(vk, &r->shot.buffers[i]);
		}
	}
	os_mutex_destroy(&r->shot.lock);

	// Command buffers
	renderer_close_renderings_and_fences(r);

	// Do before layer render just in case it holds any references.
	comp_mirror_fini(&r->mirror_to_debug_gui, vk);

	// Do this after the layer renderer.
	chl_scratch_free_resources(&r->c->scratch, &r->c->nr);
}


/*
 *
 * Graphics
 *
 */

/*!
 * @pre render_gfx_init(render, &c->nr)
 */
/*
 * RiftLinux, the frame log: with RIFTLINUX_FRAME_LOG=1 each frame's display time, when it was shown, the head pose it
 * was drawn for and the first equirect and the largest quad layer's poses (in the compositor's space) go into
 * ~/.cache/riftlinux/frames-<program>-<pid>.csv, for at most a few minutes: whether the head pose, an application's
 * layer poses or neither jumps from frame to frame.
 */
DEBUG_GET_ONCE_BOOL_OPTION(rl_frame_log, "RIFTLINUX_FRAME_LOG", false)

static void
frame_log_capture(struct comp_renderer *r, const struct xrt_pose *head, const struct comp_layer *layers, uint32_t count)
{
	if (!debug_get_bool_option_rl_frame_log()) {
		return;
	}
	r->frame_log.valid = true;
	r->frame_log.display_ns = (int64_t)r->c->frame.rendering.predicted_display_time_ns;
	r->frame_log.layers = count;
	r->frame_log.head = *head;
	r->frame_log.have_equirect = false;
	r->frame_log.have_quad = false;
	float largest = 0.0f;
	for (uint32_t i = 0; i < count; i++) {
		const struct xrt_layer_data *d = &layers[i].data;
		if (d->type == XRT_LAYER_EQUIRECT2 && !r->frame_log.have_equirect) {
			r->frame_log.equirect = d->equirect2.pose;
			r->frame_log.have_equirect = true;
		} else if (d->type == XRT_LAYER_QUAD && d->quad.size.x * d->quad.size.y > largest) {
			// The largest window (the first quad is often a small control).
			largest = d->quad.size.x * d->quad.size.y;
			r->frame_log.quad = d->quad.pose;
			r->frame_log.have_quad = true;
		}
	}
}

static void
frame_log_write(struct comp_renderer *r, int64_t desired_present_ns, int64_t shown_ns)
{
	static FILE *f = NULL;
	static bool failed = false;
	static uint32_t lines = 0;
	if (!r->frame_log.valid || failed || lines > 30000) {
		return;
	}
	r->frame_log.valid = false;
	if (f == NULL) {
		const char *cache = getenv("XDG_CACHE_HOME");
		const char *home = getenv("HOME");
		char comm[32] = "program";
		FILE *cf = fopen("/proc/self/comm", "r");
		if (cf != NULL) {
			if (fgets(comm, sizeof(comm), cf) != NULL) {
				comm[strcspn(comm, "\n /")] = '\0';
			}
			fclose(cf);
		}
		char path[512];
		if (cache != NULL && cache[0] != '\0') {
			snprintf(path, sizeof(path), "%s/riftlinux/frames-%s-%d.csv", cache, comm, (int)getpid());
		} else if (home != NULL) {
			snprintf(path, sizeof(path), "%s/.cache/riftlinux/frames-%s-%d.csv", home, comm, (int)getpid());
		} else {
			failed = true;
			return;
		}
		f = fopen(path, "w");
		if (f == NULL) {
			failed = true;
			return;
		}
		COMP_INFO(r->c, "Frame log: %s", path);
		fprintf(f,
		        "display_ns,desired_present_ns,shown_ns,layers,hqx,hqy,hqz,hqw,hpx,hpy,hpz,"
		        "eqx,eqy,eqz,eqw,epx,epy,epz,qqx,qqy,qqz,qqw,qpx,qpy,qpz\n");
	}
	const struct xrt_pose *h = &r->frame_log.head;
	const struct xrt_pose z = XRT_POSE_IDENTITY;
	const struct xrt_pose *e = r->frame_log.have_equirect ? &r->frame_log.equirect : &z;
	const struct xrt_pose *q = r->frame_log.have_quad ? &r->frame_log.quad : &z;
	fprintf(f,
	        "%" PRId64 ",%" PRId64 ",%" PRId64
	        ",%u,%.7f,%.7f,%.7f,%.7f,%.5f,%.5f,%.5f,%.7f,%.7f,%.7f,%.7f,%.5f,%.5f,%.5f,"
	        "%.7f,%.7f,%.7f,%.7f,%.5f,%.5f,%.5f\n",
	        r->frame_log.display_ns, desired_present_ns, shown_ns, r->frame_log.layers, h->orientation.x,
	        h->orientation.y, h->orientation.z, h->orientation.w, h->position.x, h->position.y, h->position.z,
	        e->orientation.x, e->orientation.y, e->orientation.z, e->orientation.w, e->position.x, e->position.y,
	        e->position.z, q->orientation.x, q->orientation.y, q->orientation.z, q->orientation.w, q->position.x,
	        q->position.y, q->position.z);
	if (++lines % 900 == 0) {
		fflush(f);
	}
}

static XRT_CHECK_RESULT VkResult
dispatch_graphics(struct comp_renderer *r,
                  struct render_gfx *render,
                  struct chl_frame_state *frame_state,
                  enum comp_target_fov_source fov_source)
{
	COMP_TRACE_MARKER();

	struct comp_compositor *c = r->c;
	struct vk_bundle *vk = &c->base.vk;
	VkResult ret;

	// Basics
	const struct comp_layer *layers = c->base.layer_accum.layers;
	uint32_t layer_count = r->black ? 0 : c->base.layer_accum.layer_count;

	// Resources for the distortion render target.
	struct render_gfx_target_resources *rtr = &r->rtr_array[r->acquired_buffer];

	// Viewport information.
	struct render_viewport_data viewport_datas[XRT_MAX_VIEWS];
	calc_viewport_data(r, viewport_datas, render->r->view_count);

	// Vertex rotation information.
	struct xrt_matrix_2x2 vertex_rots[XRT_MAX_VIEWS];
	calc_vertex_rot_data(r, vertex_rots, render->r->view_count);

	// Device view information.
	struct xrt_fov fovs[XRT_MAX_VIEWS];
	struct xrt_pose world_poses_scanout_begin[XRT_MAX_VIEWS];
	struct xrt_pose world_poses_scanout_end[XRT_MAX_VIEWS];
	struct xrt_pose eye_poses[XRT_MAX_VIEWS];
	calc_pose_data(                //
	    r,                         //
	    fov_source,                //
	    fovs,                      //
	    world_poses_scanout_begin, //
	    world_poses_scanout_end,   //
	    eye_poses,                 //
	    render->r->view_count);    //
	r->slow_pose_ns = (int64_t)os_monotonic_get_ns();
	frame_log_capture(r, &world_poses_scanout_begin[0], layers, layer_count);

	// Does everything.
	chl_frame_state_gfx_default_pipeline( //
	    frame_state,                      //
	    render,                           //
	    layers,                           //
	    layer_count,                      //
	    world_poses_scanout_begin,        //
	    world_poses_scanout_end,          //
	    eye_poses,                        //
	    fovs,                             //
	    rtr,                              //
	    viewport_datas,                   //
	    vertex_rots);                     //

	// Everything is ready, submit to the queue.
	ret = renderer_submit_queue(r, render->r->cmd, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT);
	VK_CHK_AND_RET(ret, "renderer_submit_queue");

	return ret;
}


/*
 *
 * Compute
 *
 */

/*!
 * @pre render_compute_init(render, &c->nr)
 */
static XRT_CHECK_RESULT VkResult
dispatch_compute(struct comp_renderer *r,
                 struct render_compute *render,
                 struct chl_frame_state *frame_state,
                 enum comp_target_fov_source fov_source)
{
	COMP_TRACE_MARKER();

	struct comp_compositor *c = r->c;
	struct vk_bundle *vk = &c->base.vk;
	VkResult ret;

	// Basics
	const struct comp_layer *layers = c->base.layer_accum.layers;
	uint32_t layer_count = r->black ? 0 : c->base.layer_accum.layer_count;

	// Device view information.
	struct xrt_fov fovs[XRT_MAX_VIEWS];
	struct xrt_pose world_poses_scanout_begin[XRT_MAX_VIEWS];
	struct xrt_pose world_poses_scanout_end[XRT_MAX_VIEWS];
	struct xrt_pose eye_poses[XRT_MAX_VIEWS];
	calc_pose_data(                //
	    r,                         //
	    fov_source,                //
	    fovs,                      //
	    world_poses_scanout_begin, //
	    world_poses_scanout_end,   //
	    eye_poses,                 //
	    render->r->view_count);    //
	r->slow_pose_ns = (int64_t)os_monotonic_get_ns();
	frame_log_capture(r, &world_poses_scanout_begin[0], layers, layer_count);

	// Target Vulkan resources..
	VkImage target_image = r->c->target->images[r->acquired_buffer].handle;
	VkImageView target_storage_view = r->c->target->images[r->acquired_buffer].view;
	VkImageLayout target_final_layout = r->c->target->final_layout;

	// Target view information.
	struct render_viewport_data target_viewport_datas[XRT_MAX_VIEWS];
	calc_viewport_data(r, target_viewport_datas, render->r->view_count);

	// RiftLinux: motion smoothing needs this refresh's display time.
	render->motion_display_time_ns = (int64_t)c->frame.rendering.predicted_display_time_ns;
	render->motion_frame_interval_ns = c->frame_interval_ns;

	// Does everything.
	chl_frame_state_cs_default_pipeline( //
	    frame_state,                     //
	    render,                          //
	    layers,                          //
	    layer_count,                     //
	    world_poses_scanout_begin,       //
	    world_poses_scanout_end,         //
	    eye_poses,                       //
	    fovs,                            //
	    target_image,                    //
	    target_storage_view,             //
	    target_final_layout,             //
	    target_viewport_datas);          //

	r->slow_recorded_ns = (int64_t)os_monotonic_get_ns();

	// Everything is ready, submit to the queue.
	ret = renderer_submit_queue(r, render->r->cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT);
	VK_CHK_AND_RET(ret, "renderer_submit_queue");

	return ret;
}


/*
 *
 * Interface functions.
 *
 */

/*
 * Compositor GPU time (RiftLinux): each frame's GPU work, the layer pass in it (all layers composed into the scratch
 * images, frosted glass included) and the rest (lens pass, Auto-HDR, panel uniformity), summed up every 10 s. The
 * pacer plans a fixed few milliseconds for the compositor: frames whose work takes longer are shown late, and those
 * near a whole refresh miss it.
 */
static void
sort_ms(float *v, uint32_t n)
{
	// Insertion sort: at most a thousand values every 10 s.
	for (uint32_t i = 1; i < n; i++) {
		const float x = v[i];
		uint32_t j = i;
		while (j > 0 && v[j - 1] > x) {
			v[j] = v[j - 1];
			j--;
		}
		v[j] = x;
	}
}

static void
log_compositor_gpu(struct comp_renderer *r, uint64_t gpu_start_ns, uint64_t gpu_end_ns, uint32_t layer_count)
{
	struct comp_compositor *c = r->c;
	static struct
	{
		int64_t start_ns;
		uint32_t count, layered, glass, layers_sum;
		float whole[1024], pass[1024], rest[1024], glass_pass[1024];
	} st;

	const int64_t now_ns = (int64_t)os_monotonic_get_ns();
	if (st.start_ns == 0) {
		st.start_ns = now_ns;
	}
	const float whole_ms = gpu_end_ns > gpu_start_ns ? (float)((double)(gpu_end_ns - gpu_start_ns) / 1e6) : 0.0f;
	if (st.count < ARRAY_SIZE(st.whole)) {
		st.whole[st.count] = whole_ms;
	}
	st.count++;

	uint64_t pass_ns = 0;
	if (render_resources_get_layer_pass_duration(&c->nr, &pass_ns) && st.layered < ARRAY_SIZE(st.pass)) {
		const float pass_ms = (float)((double)pass_ns / 1e6);
		st.pass[st.layered] = pass_ms;
		st.rest[st.layered] = whole_ms > pass_ms ? whole_ms - pass_ms : 0.0f;
		st.layered++;
		st.layers_sum += layer_count;
		if (c->nr.frame_backdrop && st.glass < ARRAY_SIZE(st.glass_pass)) {
			st.glass_pass[st.glass++] = pass_ms;
		}
	}

	if (now_ns - st.start_ns < 10LL * U_TIME_1S_IN_NS) {
		return;
	}
	const uint32_t n = st.count < ARRAY_SIZE(st.whole) ? st.count : (uint32_t)ARRAY_SIZE(st.whole);
	sort_ms(st.whole, n);
	sort_ms(st.pass, st.layered);
	sort_ms(st.rest, st.layered);
	sort_ms(st.glass_pass, st.glass);
#define RL_MED(a, k) ((k) ? (a)[(k) / 2] : 0.0f)
#define RL_P90(a, k) ((k) ? (a)[(k) * 9 / 10] : 0.0f)
#define RL_TOP(a, k) ((k) ? (a)[(k) - 1] : 0.0f)
	COMP_INFO(
	    c,
	    "Compositor GPU: %u frames, whole median %.2f ms, 90 %% %.2f, max %.2f; layer pass in %u frames (%.1f "
	    "layers a frame) median %.2f, 90 %% %.2f, max %.2f; frosted glass in %u, their layer pass median %.2f, "
	    "max %.2f; the rest (lens pass, Auto-HDR, uniformity) median %.2f, max %.2f",
	    st.count, RL_MED(st.whole, n), RL_P90(st.whole, n), RL_TOP(st.whole, n), st.layered,
	    st.layered ? (double)st.layers_sum / st.layered : 0.0, RL_MED(st.pass, st.layered),
	    RL_P90(st.pass, st.layered), RL_TOP(st.pass, st.layered), st.glass, RL_MED(st.glass_pass, st.glass),
	    RL_TOP(st.glass_pass, st.glass), RL_MED(st.rest, st.layered), RL_TOP(st.rest, st.layered));
#undef RL_MED
#undef RL_P90
#undef RL_TOP
	memset(&st, 0, sizeof(st));
}

/*
 * RiftLinux, the slow-frame log: a frame whose own work (from taking the frame to the end of its clean-up, not the
 * wait for it to be shown) took longer than a refresh misses it; each such frame says where the time went, at most
 * twice a second (the rest counted into the next line).
 */
static void
log_slow_frame(struct comp_renderer *r,
               int64_t start_ns,
               int64_t ready_ns,
               int64_t submitted_ns,
               int64_t presented_ns,
               int64_t idle_ns,
               int64_t mura_ns,
               int64_t done_ns,
               uint32_t layer_count)
{
	static int64_t last_log_ns = 0;
	static uint32_t unlogged = 0;
	const int64_t total_ns = done_ns - start_ns;
	if (total_ns < r->c->frame_interval_ns) {
		return;
	}
	if (done_ns - last_log_ns < U_TIME_1S_IN_NS / 2) {
		unlogged++;
		return;
	}
	last_log_ns = done_ns;
	// Inside "record and submit": the poses, the recording, the queue's submit (0 when not taken).
	const int64_t pose_ns = r->slow_pose_ns > ready_ns ? r->slow_pose_ns : ready_ns;
	const int64_t recorded_ns = r->slow_recorded_ns > pose_ns ? r->slow_recorded_ns : pose_ns;
	COMP_INFO(r->c,
	          "Slow frame: %.1f ms (%u layers): ready %.1f, record and submit %.1f (poses %.1f, recording %.1f, "
	          "submit %.1f: last frame's fence %.2f, queue lock %.2f, vkQueueSubmit %.2f), present %.1f, GPU %.1f, "
	          "panel calibration %.1f, the rest %.1f%s",
	          (double)total_ns / 1e6, layer_count, (double)(ready_ns - start_ns) / 1e6,
	          (double)(submitted_ns - ready_ns) / 1e6, (double)(pose_ns - ready_ns) / 1e6,
	          (double)(recorded_ns - pose_ns) / 1e6, (double)(submitted_ns - recorded_ns) / 1e6,
	          (double)r->slow_fence_ms_x100 / 100.0, (double)r->slow_lock_ms_x100 / 100.0,
	          (double)r->slow_call_ms_x100 / 100.0,
	          (double)(presented_ns - submitted_ns) / 1e6, (double)(idle_ns - presented_ns) / 1e6,
	          (double)(mura_ns - idle_ns) / 1e6, (double)(done_ns - mura_ns) / 1e6,
	          unlogged > 0 ? " (and more since the last line)" : "");
	unlogged = 0;
}

XRT_CHECK_RESULT xrt_result_t
comp_renderer_draw(struct comp_renderer *r)
{
	COMP_TRACE_MARKER();

	struct comp_target *ct = r->c->target;
	struct comp_compositor *c = r->c;

	// Check that we don't have any bad data.
	assert(!comp_frame_is_invalid_locked(&c->frame.waited));
	assert(comp_frame_is_invalid_locked(&c->frame.rendering));

	// Move waited frame to rendering frame, clear waited.
	comp_frame_move_and_clear_locked(&c->frame.rendering, &c->frame.waited);

	// RiftLinux, the slow-frame log: when this frame's own work took longer than a refresh, where it went.
	const int64_t t_start_ns = (int64_t)os_monotonic_get_ns();

	// Tell the target we are starting to render, for frame timing.
	comp_target_mark_begin(ct, c->frame.rendering.id, os_monotonic_get_ns());

	// Are we ready to render? No - skip rendering.
	if (!comp_target_check_ready(r->c->target)) {
		// Need to emulate rendering for the timing.
		//! @todo This should be discard.
		comp_target_mark_submit_begin(ct, c->frame.rendering.id, os_monotonic_get_ns());
		comp_target_mark_submit_end(ct, c->frame.rendering.id, os_monotonic_get_ns());

		// Clear the rendering frame.
		comp_frame_clear_locked(&c->frame.rendering);
		return XRT_SUCCESS;
	}

	comp_target_flush(ct);

	comp_target_update_timings(ct);

	if (r->acquired_buffer < 0) {
		// Ensures that renderings are created.
		renderer_acquire_swapchain_image(r);
	}

	comp_target_update_timings(ct);
	const int64_t t_ready_ns = (int64_t)os_monotonic_get_ns();

	// Hardcoded for now.
	const uint32_t view_count = c->nr.view_count;
	enum comp_target_fov_source fov_source = COMP_TARGET_FOV_SOURCE_DISTORTION;

	// Pure black while the headset's driver asks for it: no layers, so no lens or panel processing either.
	r->black = u_notice_display_black_requested();
	// A screenshot takes the views the layers are drawn into, which the fast path leaves out.
	const bool screenshot = u_screenshot_wanted();
	bool fast_path = !r->black && !screenshot && c->base.frame_params.one_projection_layer_fast_path;
	bool do_timewarp = !c->debug.atw_off;

	// Consistency check.
	assert(!fast_path || c->base.layer_accum.layer_count >= 1);

	// For scratch image debugging.
	struct chl_frame_state frame_state;
	chl_frame_state_init( //
	    &frame_state,     //
	    &c->nr,           //
	    view_count,       //
	    do_timewarp,      //
	    fast_path,        //
	    &c->scratch);     //

	bool use_compute = r->settings->use_compute;
	r->slow_pose_ns = 0;
	r->slow_recorded_ns = 0;
	struct render_gfx render_g = {0};
	struct render_compute render_c = {0};

	VkResult res = VK_SUCCESS;
	if (use_compute) {
		render_compute_init(&render_c, &c->nr);
		res = dispatch_compute(r, &render_c, &frame_state, fov_source);
	} else {
		render_gfx_init(&render_g, &c->nr);
		res = dispatch_graphics(r, &render_g, &frame_state, fov_source);
	}
	if (res != VK_SUCCESS) {
		return XRT_ERROR_VULKAN;
	}
	const int64_t t_submitted_ns = (int64_t)os_monotonic_get_ns();

#ifdef XRT_FEATURE_WINDOW_PEEK
	if (c->peek) {
		switch (comp_window_peek_get_eye(c->peek)) {
		case COMP_WINDOW_PEEK_EYE_LEFT: {
			uint32_t scratch_index = frame_state.scratch_state.views[0].index;
			struct comp_scratch_single_images *view = &c->scratch.views[0].cssi;

			comp_window_peek_blit(                 //
			    c->peek,                           //
			    view->images[scratch_index].image, //
			    view->info.width,                  //
			    view->info.height);                //
		} break;
		case COMP_WINDOW_PEEK_EYE_RIGHT: {
			uint32_t scratch_index = frame_state.scratch_state.views[1].index;
			struct comp_scratch_single_images *view = &c->scratch.views[1].cssi;

			comp_window_peek_blit(                 //
			    c->peek,                           //
			    view->images[scratch_index].image, //
			    view->info.width,                  //
			    view->info.height);                //
		} break;
		case COMP_WINDOW_PEEK_EYE_BOTH:
			/* TODO: display the undistorted image */
			comp_window_peek_blit(c->peek, c->target->images[r->acquired_buffer].handle, c->target->width,
			                      c->target->height);
			break;
		}
	}
#endif

	bool present_success = renderer_present_swapchain_image(r, c->frame.rendering.desired_present_time_ns,
	                                                        c->frame.rendering.present_slop_ns);
	const int64_t t_presented_ns = (int64_t)os_monotonic_get_ns();
	if (present_success && r->black != r->black_shown) {
		r->black_shown = r->black;
		u_notice_set_display_black(r->black);
		COMP_INFO(c, "Headset %s", r->black ? "black (not worn)" : "showing the picture again");
	}

	// Save for timestamps below.
	uint64_t frame_id = c->frame.rendering.id;
	uint64_t desired_present_time_ns = c->frame.rendering.desired_present_time_ns;
	uint64_t predicted_display_time_ns = c->frame.rendering.predicted_display_time_ns;

	// Clear the rendered frame.
	comp_frame_clear_locked(&c->frame.rendering);

	xrt_result_t xret = XRT_SUCCESS;
	comp_mirror_fixup_ui_state(&r->mirror_to_debug_gui, c);
	if (comp_mirror_is_ready_and_active(&r->mirror_to_debug_gui, c, predicted_display_time_ns)) {

		uint32_t scratch_index = frame_state.scratch_state.views[0].index;
		struct comp_scratch_single_images *view = &c->scratch.views[0].cssi;
		struct render_scratch_color_image *rsci = &view->images[scratch_index];
		VkImageView sample_view = comp_scratch_single_images_get_sample_view(view, scratch_index);
		VkExtent2D extent = {view->info.width, view->info.width};

		// Used for both, want clamp to edge to no bring in black.
		VkSampler clamp_to_edge = c->nr.samplers.clamp_to_edge;

		// Covers the whole view.
		struct xrt_normalized_rect rect = {0, 0, 1.0f, 1.0f};

		xret = comp_mirror_do_blit(    //
		    &r->mirror_to_debug_gui,   //
		    &c->base.vk,               //
		    frame_id,                  //
		    predicted_display_time_ns, //
		    rsci->image,               //
		    sample_view,               //
		    clamp_to_edge,             //
		    extent,                    //
		    rect);                     //
	}

	/*
	 * This fixes a lot of validation issues as it makes sure that the
	 * command buffer has completed and all resources referred by it can
	 * now be manipulated.
	 *
	 * This is done after a swap so isn't time critical.
	 */
	renderer_wait_queue_idle(r);
	const int64_t t_idle_ns = (int64_t)os_monotonic_get_ns();

	// RiftLinux, panel uniformity: a calibration built or replaced while running (riftlinux-setup uniformity) is
	// loaded here, with the queue idle: nothing in flight reads the maps it replaces.
	render_mura_reload_if_changed(&c->nr, c->xdev->serial, os_monotonic_get_ns());
	const int64_t t_mura_ns = (int64_t)os_monotonic_get_ns();

	if (screenshot) {
		renderer_screenshot(r, &frame_state, view_count);
	}

	/*
	 * Free any resources and finalize the scratch images,
	 * which sends them send to debug UI if it is active.
	 */
	chl_frame_state_fini(&frame_state);

	// Check timestamps.
	if (xret == XRT_SUCCESS) {
		/*
		 * Get timestamps of GPU work (if available).
		 */

		uint64_t gpu_start_ns, gpu_end_ns;
		if (render_resources_get_timestamps(&c->nr, &gpu_start_ns, &gpu_end_ns)) {
			uint64_t now_ns = os_monotonic_get_ns();
			comp_target_info_gpu(ct, frame_id, gpu_start_ns, gpu_end_ns, now_ns);
			log_compositor_gpu(r, gpu_start_ns, gpu_end_ns, r->black ? 0 : c->base.layer_accum.layer_count);
		}
	}


	/*
	 * Free resources.
	 */

	if (use_compute) {
		render_compute_fini(&render_c);
	} else {
		render_gfx_fini(&render_g);
	}

	const int64_t t_done_ns = (int64_t)os_monotonic_get_ns();
	log_slow_frame(r, t_start_ns, t_ready_ns, t_submitted_ns, t_presented_ns, t_idle_ns, t_mura_ns, t_done_ns,
	               r->black ? 0 : c->base.layer_accum.layer_count);

	if (present_success) {
		renderer_wait_for_present(r, desired_present_time_ns);
	}

	comp_target_update_timings(ct);

	return xret;
}

struct comp_renderer *
comp_renderer_create(struct comp_compositor *c, VkExtent2D scratch_extent)
{
	struct comp_renderer *r = U_TYPED_CALLOC(struct comp_renderer);

	renderer_init(r, c, scratch_extent);

	return r;
}

void
comp_renderer_destroy(struct comp_renderer **ptr_r)
{
	if (ptr_r == NULL) {
		return;
	}

	struct comp_renderer *r = *ptr_r;
	if (r == NULL) {
		return;
	}

	renderer_fini(r);

	free(r);
	*ptr_r = NULL;
}

void
comp_renderer_add_debug_vars(struct comp_renderer *self)
{
	struct comp_renderer *r = self;

	comp_mirror_add_debug_vars(&r->mirror_to_debug_gui, r->c);
}
