# SPDX-FileCopyrightText: 2026 Aditya Mehra <aix.m@outlook.com>
# SPDX-License-Identifier: BSL-1.0

# Headless replay of constellation tracker recordings, uses the tracker's internals.
add_executable(monado-constellation-replay constellation_replay.cpp)

target_include_directories(monado-constellation-replay PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../../tracking)

target_link_libraries(
	monado-constellation-replay
	PRIVATE
		constellation
		xrt-external-bigceres
		xrt-interfaces
		tracking-includes
		aux_os
		aux_util
		aux_math
		aux_tracking
		Eigen3::Eigen
	)

add_executable(monado-rl-blob-test rl_blob_detector_test.c)
target_include_directories(monado-rl-blob-test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../../tracking)
target_link_libraries(
	monado-rl-blob-test
	PRIVATE
		constellation
		xrt-interfaces
		tracking-includes
		aux_os
		aux_util
		aux_math
		aux_tracking
		m
	)

add_executable(monado-blob-bench blob_bench.cpp)
target_include_directories(monado-blob-bench PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../../tracking)
target_link_libraries(
	monado-blob-bench
	PRIVATE
		constellation
		xrt-external-bigceres
		xrt-interfaces
		tracking-includes
		aux_os
		aux_util
		aux_math
		aux_tracking
		Eigen3::Eigen
	)
