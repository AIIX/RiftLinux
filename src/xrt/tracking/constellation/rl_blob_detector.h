// SPDX-FileCopyrightText: 2026 Aditya Mehra <aix.m@outlook.com>
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Constellation IR LED blob detector with adaptive background,
 *         4-connected watershed separation, and descending-skirt centroiding.
 * @ingroup tracking
 */

#pragma once

#include "constellation/t_rift_blobwatch.h"


#ifdef __cplusplus
extern "C" {
#endif

/*!
 * Create RiftLinux's own (v2) IR LED blob detector behind the standard Rift blobwatch
 * interface.
 */
int
rl_blob_detector_create(const struct t_rift_blobwatch_params *params,
                        struct xrt_frame_context *xfctx,
                        struct t_blob_sink *blob_sink,
                        struct xrt_frame_sink **out_frame_sink,
                        struct t_blobwatch **out_blobwatch);

/*!
 * Returns true if the v2 detector is used: the default. RIFTLINUX_BLOB_DETECTOR=original, which RiftLinux sets from
 * settings.json tracking.blob_detector ("riftlinux-setup detector original"), selects the original detector instead.
 */
bool
rl_blob_detector_enabled(void);

#ifdef __cplusplus
}
#endif
