# Copyright 2019-2025, Collabora, Ltd.
# Copyright 2026, NVIDIA CORPORATION.
#
# SPDX-License-Identifier: BSL-1.0

set(ENABLED_HEADSET_DRIVERS)
set(ENABLED_DRIVERS)

add_library(drv_includes INTERFACE)
target_include_directories(drv_includes INTERFACE ${CMAKE_CURRENT_SOURCE_DIR})

if(XRT_BUILD_DRIVER_UVC)
	add_library(drv_uvc STATIC uvc/uvc_interface.h uvc/uvc_driver.c uvc/uvc_internal.h)
	target_link_libraries(drv_uvc PRIVATE xrt-interfaces aux_os aux_util ${LIBUSB1_LIBRARIES})
	target_include_directories(drv_uvc PUBLIC ${LIBUSB1_INCLUDE_DIRS})
	list(APPEND ENABLED_DRIVERS uvc)
endif()

if(XRT_BUILD_DRIVER_RIFT)
	add_library(
		drv_rift STATIC
		rift/rift_interface.h
		rift/rift_internal.h
		rift/rift_bindings.c
		rift/rift_bindings.h
		rift/rift_driver.c
		rift/rift_gamepad.c
		rift/rift_gamepad.h
		rift/rift_usb.c
		rift/rift_usb.h
		rift/rift_radio.c
		rift/rift_radio.h
		rift/rift_touch_calibration.cpp
		)
	target_include_directories(drv_rift SYSTEM PRIVATE)
	target_link_libraries(
		drv_rift
		PRIVATE
			xrt-interfaces
			tracking-includes
			aux_util
			aux_util_sink
			aux_math
			base
			constellation
			xrt-external-cjson
			xrt-external-tinyceres
		)
	list(APPEND ENABLED_HEADSET_DRIVERS rift)
endif()

if(XRT_BUILD_DRIVER_RIFT_SENSOR)
	add_library(
		drv_rift_sensor STATIC
		rift_sensor/ar0134.c
		rift_sensor/ar0134.h
		rift_sensor/esp570.c
		rift_sensor/esp570.h
		rift_sensor/esp770u.c
		rift_sensor/esp770u.h
		rift_sensor/mt9v034.c
		rift_sensor/mt9v034.h
		rift_sensor/rift_sensor_interface.h
		rift_sensor/rift_sensor_internal.h
		rift_sensor/rift_sensor.c
		)
	target_include_directories(drv_rift_sensor SYSTEM PRIVATE)
	target_link_libraries(
		drv_rift_sensor
		PRIVATE
			xrt-interfaces
			tracking-includes
			aux_util
			aux_util_sink
			aux_math
			drv_includes
			drv_uvc
			${LIBUSB1_LIBRARIES}
		)
	target_include_directories(drv_rift_sensor PUBLIC ${LIBUSB1_INCLUDE_DIRS})
endif()

if(XRT_HAVE_V4L2)
	add_library(drv_v4l2 STATIC v4l2/v4l2_driver.h v4l2/v4l2_driver.c)
	target_link_libraries(drv_v4l2 PRIVATE xrt-interfaces aux_os aux_util)
	list(APPEND ENABLED_DRIVERS v4l2)
endif()

add_library(drv_multi STATIC multi_wrapper/multi.c multi_wrapper/multi.h)
target_link_libraries(drv_multi PUBLIC xrt-interfaces aux_util)
list(APPEND ENABLED_HEADSET_DRIVERS drv_multi)

if(ENABLED_HEADSET_DRIVERS)
	set(ENABLED_DRIVERS ${ENABLED_HEADSET_DRIVERS} ${ENABLED_DRIVERS})
	list(SORT ENABLED_DRIVERS)
	string(REPLACE ";" " " ENABLED_DRIVERS "${ENABLED_DRIVERS}")
	message(STATUS "Enabled drivers: ${ENABLED_DRIVERS}")
else()
	message(FATAL_ERROR "You must enable at least one headset driver to build Monado.")
endif()
