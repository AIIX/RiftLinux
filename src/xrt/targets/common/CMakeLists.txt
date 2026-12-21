# Copyright 2019-2023, Collabora, Ltd.
# Copyright 2026, NVIDIA CORPORATION.
# SPDX-License-Identifier: BSL-1.0

####
# Lists
#

add_library(
	target_lists STATIC target_builder_interface.h target_builder_legacy.c target_lists.c
			    target_lists.h
	)
target_link_libraries(
	target_lists
	PUBLIC target_helpers
	PRIVATE
		xrt-interfaces
		tracking-includes
		aux_util
		aux_util_sink
		drv_includes
		base
	)
target_include_directories(target_lists PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

###
# Builders
#

if(XRT_BUILD_DRIVER_RIFT)
	target_sources(target_lists PRIVATE target_builder_rift.c)
	target_link_libraries(target_lists PRIVATE constellation)
endif()

###
# Drivers
#

if(XRT_BUILD_DRIVER_RIFT)
	target_link_libraries(target_lists PRIVATE drv_rift)
endif()

if(XRT_BUILD_DRIVER_RIFT_SENSOR)
	target_link_libraries(target_lists PRIVATE drv_rift_sensor)
endif()

if(XRT_HAVE_V4L2)
	target_link_libraries(target_lists PRIVATE drv_v4l2)
endif()

target_link_libraries(target_lists PRIVATE drv_multi)

####
# Instance
#

if(XRT_MODULE_COMPOSITOR_MAIN OR XRT_MODULE_COMPOSITOR_NULL)
	add_library(target_instance STATIC target_instance.c)
	target_link_libraries(
		target_instance
		PRIVATE
			xrt-interfaces
			aux_util
			st_prober
			target_lists
			drv_includes
			base
		)
	target_include_directories(target_instance PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

	if(XRT_MODULE_COMPOSITOR_MAIN)
		target_link_libraries(target_instance PRIVATE comp_main)
	endif()

	if(XRT_MODULE_COMPOSITOR_NULL)
		target_link_libraries(target_instance PRIVATE comp_null)
	endif()
endif()

####
# Instance without Compositor
#

add_library(target_instance_no_comp STATIC target_instance_no_comp.c)
target_link_libraries(
	target_instance_no_comp
	PRIVATE
		xrt-interfaces
		aux_util
		st_prober
		target_lists
		drv_includes
		base
	)
target_include_directories(target_instance_no_comp PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

####
# Platform

if(ANDROID)
	target_link_libraries(target_instance PRIVATE aux_android)

	target_link_libraries(target_instance_no_comp PRIVATE aux_android)
endif()
