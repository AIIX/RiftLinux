# Copyright 2026, Beyley Cardellio
# SPDX-FileCopyrightText: 2026 Aditya Mehra <aix.m@outlook.com>
# SPDX-License-Identifier: BSL-1.0

add_library(
	constellation STATIC
	camera_model.h
	constellation_debug_scribble.cpp
	correspondence_search.c
	correspondence_search.h
	image_point_sort.cpp
	image_point_sort.h
	led_search_model.c
	led_search_model.h
	level_watch.cpp
	level_watch.hpp
	loose_part.cpp
	loose_part.hpp
	pose_metrics.c
	pose_metrics.h
	rl_blob_detector.c
	rl_blob_detector.h
	t_constellation_tracker_dataset.cpp
	t_constellation_tracker_dataset.hpp
	t_constellation_tracker_internal.hpp
	t_constellation_tracker.cpp
	t_constellation_tracker.h
	t_rift_blobwatch.c
	t_rift_blobwatch.h
	lambdatwist/cubic.h
	lambdatwist/eig3x3known0.h
	lambdatwist/lambdatwist_p3p.h
	lambdatwist/mat.h
	lambdatwist/quadratic.h
	lambdatwist/refine_lambda.h
	lambdatwist/vec.h
	optimizer/imu_preintegration.hpp
	optimizer/internal_math.cpp
	optimizer/internal_math.hpp
	optimizer/math.hpp
	optimizer/pose_optimize.cpp
	optimizer/pose_optimize.hpp
	optimizer/ransac.cpp
	optimizer/ransac.hpp
	optimizer/rig_calibration.cpp
	optimizer/rig_calibration.hpp
	optimizer/sensor_fusion.cpp
	optimizer/sensor_fusion.hpp
	)
target_link_libraries(
	constellation
	PRIVATE
		xrt-interfaces
		xrt-external-bigceres
		xrt-optimized-math
		tracking-includes
		aux_os
		aux_util
		aux_util_scribble
		aux_math
		aux_tracking
		Eigen3::Eigen
	)

