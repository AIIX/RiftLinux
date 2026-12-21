// Copyright 2020, Collabora, Ltd.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Remote debugging UI.
 * @author Jakob Bornecrantz <jakob@collabora.com>
 * @ingroup gui
 */

#include "xrt/xrt_config_drivers.h"

#include "util/u_misc.h"
#include "util/u_logging.h"

#include "math/m_api.h"
#include "math/m_vec2.h"

#include "gui_common.h"
#include "gui_imgui.h"


/*
 *
 * Structs and defines.
 *
 */

/*!
 * A GUI scene that lets the user select a user device.
 * @implements gui_scene
 */
struct gui_remote
{
	struct gui_scene base;

	// Was the left trigger pushed last frame?
	bool left_trigger_was_pressed_last_frame;

	// Was the right trigger pushed last frame?
	bool right_trigger_was_pressed_last_frame;

	bool cheat_menu;

	char address[1024];
	int port;
};

const ImVec2 zero_dims = {0, 0};


/*
 *
 * Functions.
 *
 */



/*
 *
 * Scene functions.
 *
 */

static void
scene_render(struct gui_scene *scene, struct gui_program *p)
{
	struct gui_remote *gr = (struct gui_remote *)scene;
	(void)gr;

	igBegin("Remote control", NULL, 0);

	igText("Not compiled with the remote driver");
	if (igButton("Exit", zero_dims)) {
		gui_scene_delete_me(p, &gr->base);
	}

	igEnd();
}

static void
scene_destroy(struct gui_scene *scene, struct gui_program *p)
{
	struct gui_remote *gr = (struct gui_remote *)scene;
	(void)gr;

	free(scene);
}


/*
 *
 * 'Exported' functions.
 *
 */

void
gui_scene_remote(struct gui_program *p, const char *address)
{
	struct gui_remote *gr = U_TYPED_CALLOC(struct gui_remote);

	gr->base.render = scene_render;
	gr->base.destroy = scene_destroy;
	// GUI input defaults.
	if (address != NULL) {
		snprintf(gr->address, sizeof(gr->address), "%s", address);
	} else {
		snprintf(gr->address, sizeof(gr->address), "localhost");
	}
	gr->port = 4242;

	gui_scene_push_front(p, &gr->base);
}
