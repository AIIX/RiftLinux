// Copyright 2019, Collabora, Ltd.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Tracking integration code.
 * @author Jakob Bornecrantz <jakob@collabora.com>
 * @ingroup st_prober
 */

#include "xrt/xrt_frame.h"
#include "xrt/xrt_frameserver.h"
#include "xrt/xrt_tracking.h"

#include "xrt/xrt_config_have.h"
#include "xrt/xrt_config_drivers.h"
#include "xrt/xrt_config_build.h"

#ifdef XRT_HAVE_OPENCV
#include "tracking/t_tracking.h"
#endif

#include "util/u_var.h"
#include "util/u_misc.h"
#include "util/u_sink.h"
#include "util/u_config_json.h"
#include "p_prober.h"

#include <stdio.h>
#include <string.h>



/*
 *
 * Structs and defines.
 *
 */

/*!
 * @implements xrt_tracking_factory
 * @extends xrt_tracking_origin
 */
struct p_factory
{
	//! Base struct.
	struct xrt_tracking_factory base;

	// Owning prober.
	struct prober *p;

	// Have we tried to load the settings.
	bool tried_settings;

	// Settings for this tracking system.
	struct xrt_settings_tracking settings;

	//! Shared tracking origin.
	struct xrt_tracking_origin origin;

	//! For destruction of the node graph.
	struct xrt_frame_context xfctx;

#ifdef XRT_HAVE_OPENCV
	//! Data to be given to the trackers.
	struct t_stereo_camera_calibration *data;

	//! Keep track of how many psmv trackers have been handed out.
	size_t num_xtmv;

	//! Pre-created psmv trackers.
	struct xrt_tracked_psmv *xtmv[2];

	//! Have we handed out the psvr tracker.
	bool started_xtvr;

	//! Pre-created psvr trackers.
	struct xrt_tracked_psvr *xtvr;

	//! Have we handed out the slam tracker.
	bool started_xts;

	//! Pre-create SLAM tracker.
	struct xrt_tracked_slam *xts;
#endif

	// Frameserver.
	struct xrt_fs *xfs;
};


/*
 *
 * Functions.
 *
 */

static inline struct p_factory *
p_factory(struct xrt_tracking_factory *xfact)
{
	return (struct p_factory *)xfact;
}

#if defined(XRT_HAVE_OPENCV)

//! @todo Similar to p_factory_ensure_frameserver but for SLAM sources.
//! Therefore we can only have one SLAM tracker at a time, with exactly one SLAM
//! tracked device. It would be good to solve these artificial restrictions.
XRT_MAYBE_UNUSED static bool
p_factory_ensure_slam_frameserver(struct p_factory *fact)
{
	//! @todo The check for (XRT_FEATURE_SLAM && XRT_BUILD_DRIVER_* &&
	//! debug_flag_is_correct) is getting duplicated in: p_open_video_device,
	//! p_list_video_devices, and p_factory_ensure_slam_frameserver (here) with
	//! small differences. Incorrectly modifying one will mess the others.

	// Factory frameserver is already in use
	if (fact->xfs != NULL) {
		return false;
	}

	// SLAM tracker with EuRoC frameserver


	// SLAM tracker with RealSense frameserver


	// No SLAM sources were started
	return false;
}

#endif


/*
 *
 * Tracking factory functions.
 *
 */

static int
p_factory_create_tracked_psmv(struct xrt_tracking_factory *xfact, struct xrt_tracked_psmv **out_xtmv)
{
	return -1;
}

static int
p_factory_create_tracked_psvr(struct xrt_tracking_factory *xfact, struct xrt_tracked_psvr **out_xtvr)
{
	return -1;
}

static int
p_factory_create_tracked_slam(struct xrt_tracking_factory *xfact, struct xrt_tracked_slam **out_xts)
{
#ifdef XRT_FEATURE_SLAM
	struct p_factory *fact = p_factory(xfact);

	struct xrt_tracked_slam *xts = NULL;

	p_factory_ensure_slam_frameserver(fact);

	if (!fact->started_xts) {
		xts = fact->xts;
	}

	if (xts == NULL) {
		return -1;
	}

	fact->started_xts = true;
	t_slam_start(xts);
	*out_xts = xts;

	return 0;
#else
	return -1;
#endif
}


/*
 *
 * "Exported" prober functions.
 *
 */

int
p_tracking_init(struct prober *p)
{
	struct p_factory *fact = U_TYPED_CALLOC(struct p_factory);

	fact->base.xfctx = &fact->xfctx;
	fact->base.create_tracked_psmv = p_factory_create_tracked_psmv;
	fact->base.create_tracked_psvr = p_factory_create_tracked_psvr;
	fact->base.create_tracked_slam = p_factory_create_tracked_slam;
	fact->origin.type = XRT_TRACKING_TYPE_RGB;
	fact->origin.initial_offset.orientation.y = 1.0f;
	fact->origin.initial_offset.position.z = -2.0f;
	fact->origin.initial_offset.position.y = 1.0f;
	fact->p = p;

	snprintf(fact->origin.name, sizeof(fact->origin.name), "PSVR & PSMV tracking");

	u_var_add_root(fact, "Tracking Factory", false);
	u_var_add_pose(fact, &fact->origin.initial_offset, "offset");

	// Finally set us as the tracking factory.
	p->base.tracking = &fact->base;

	return 0;
}

void
p_tracking_teardown(struct prober *p)
{
	if (p->base.tracking == NULL) {
		return;
	}

	struct p_factory *fact = p_factory(p->base.tracking);

	// Remove root
	u_var_remove_root(fact);

	// Drop any references to objects in the node graph.
	fact->xfs = NULL;
#ifdef XRT_HAVE_OPENCV
	fact->xtmv[0] = NULL;
	fact->xtmv[1] = NULL;
	fact->xtvr = NULL;
#endif

	// Take down the node graph.
	xrt_frame_context_destroy_nodes(&fact->xfctx);

#ifdef XRT_HAVE_OPENCV
	/*
	 * Needs to be done after the trackers has been destroyed.
	 *
	 * Does null checking and sets to null.
	 */
	t_stereo_camera_calibration_reference(&fact->data, NULL);
#endif

	free(fact);
	p->base.tracking = NULL;
}
