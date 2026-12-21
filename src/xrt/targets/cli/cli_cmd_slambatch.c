// Copyright 2022, Collabora, Ltd.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  EuRoC datasets batch evaluation tool
 * @author Mateo de Mayo <mateo.demayo@collabora.com>
 */

#include "os/os_threading.h"
#include "util/u_logging.h"
#include "xrt/xrt_config_build.h"
#include "xrt/xrt_config_have.h"
#include "xrt/xrt_config_drivers.h"

#include <stdio.h>

#define P(...) fprintf(stderr, __VA_ARGS__)
#define I(...) U_LOG(U_LOGGING_INFO, __VA_ARGS__)


int
cli_cmd_slambatch(int argc, const char **argv)
{

#if !defined(XRT_FEATURE_SLAM)
	P("No SLAM system built.\n");
	return EXIT_FAILURE;
#else
	P("Euroc driver not built, can't reproduce datasets.\n");
	return EXIT_FAILURE;
#endif
	return EXIT_SUCCESS;
}
