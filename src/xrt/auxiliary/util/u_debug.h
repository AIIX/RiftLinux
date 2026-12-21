// Copyright 2019-2023, Collabora, Ltd.
// SPDX-License-Identifier: BSL-1.0
/*!
 * @file
 * @brief  Small debug helpers.
 * @author Jakob Bornecrantz <jakob@collabora.com>
 * @ingroup aux_util
 *
 * Debug get option helpers heavily inspired from mesa ones.
 */

#pragma once

#include "xrt/xrt_compiler.h"

#include "util/u_logging.h"

#ifdef __cplusplus
extern "C" {
#endif


/*
 *
 * Definitions.
 *
 */

#define DEBUG_CHAR_STORAGE_SIZE (1024)

enum debug_tristate_option
{
	DEBUG_TRISTATE_OFF,
	DEBUG_TRISTATE_AUTO,
	DEBUG_TRISTATE_ON
};


/*
 *
 * Conversion functions.
 *
 */

bool
debug_string_to_bool(const char *string);

enum debug_tristate_option
debug_string_to_tristate(const char *string);

long
debug_string_to_num(const char *string, long _default);

float
debug_string_to_float(const char *string, float _default);

enum u_logging_level
debug_string_to_log_level(const char *string, enum u_logging_level _default);


/*
 *
 * Get functions.
 *
 */

const char *
debug_get_option(char *chars, size_t char_count, const char *name, const char *_default);

bool
debug_get_bool_option(const char *name, bool _default);

enum debug_tristate_option
debug_get_tristate_option(const char *name);

long
debug_string_to_num(const char *string, long _default);

long
debug_get_num_option(const char *name, long _default);

float
debug_get_float_option(const char *name, float _default);

enum u_logging_level
debug_get_log_option(const char *name, enum u_logging_level _default);


/*
 *
 * Get once helpers.
 *
 */

/*
 * The once-only options are read from any thread. The first reader claims the option, reads it and then marks it
 * ready; another thread asking meanwhile waits the moment until it is ready instead of returning the still-empty
 * storage (a default of true or 12 read as false or 0, kept for good where a caller reads it once). Asked again on the
 * claiming thread while it reads (the option printing reads an option of its own), the empty storage comes back as it
 * always did, which ends that recursion.
 */
#if defined(__cplusplus)
#define U_DEBUG_ONCE_THREAD_LOCAL thread_local
#elif defined(_MSC_VER)
#define U_DEBUG_ONCE_THREAD_LOCAL __declspec(thread)
#else
#define U_DEBUG_ONCE_THREAD_LOCAL _Thread_local
#endif

#if defined(__GNUC__) || defined(__clang__)
#define U_DEBUG_ONCE_STATE(state) __atomic_load_n(&(state), __ATOMIC_ACQUIRE)
#define U_DEBUG_ONCE_READY(state) __atomic_store_n(&(state), 2, __ATOMIC_RELEASE)
static inline int
u_debug_once_claim(int *state)
{
	int expected = 0;
	return __atomic_compare_exchange_n(state, &expected, 1, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
}
#else
#define U_DEBUG_ONCE_STATE(state) (state)
#define U_DEBUG_ONCE_READY(state) ((state) = 2)
static inline int
u_debug_once_claim(int *state)
{
	if (*state != 0) {
		return 0;
	}
	*state = 1;
	return 1;
}
#endif

#define U_DEBUG_ONCE_BODY(type, read)                                                                                  \
	static int state = 0;                                                                                          \
	static U_DEBUG_ONCE_THREAD_LOCAL int reading_here = 0;                                                         \
	static type stored;                                                                                            \
	if (U_DEBUG_ONCE_STATE(state) != 2 && !reading_here) {                                                         \
		if (u_debug_once_claim(&state)) {                                                                      \
			reading_here = 1;                                                                              \
			stored = read;                                                                                 \
			reading_here = 0;                                                                              \
			U_DEBUG_ONCE_READY(state);                                                                     \
		} else {                                                                                               \
			while (U_DEBUG_ONCE_STATE(state) != 2) {                                                       \
			}                                                                                              \
		}                                                                                                      \
	}                                                                                                              \
	return stored;

#define DEBUG_GET_ONCE_OPTION(suffix, name, _default)                                                                  \
	static const char *debug_get_option_##suffix(void)                                                             \
	{                                                                                                              \
		static char storage[DEBUG_CHAR_STORAGE_SIZE];                                                          \
		U_DEBUG_ONCE_BODY(const char *, debug_get_option(storage, ARRAY_SIZE(storage), name, _default))        \
	}

#define DEBUG_GET_ONCE_TRISTATE_OPTION(suffix, name)                                                                   \
	static enum debug_tristate_option debug_get_tristate_option_##suffix(void)                                     \
	{                                                                                                              \
		U_DEBUG_ONCE_BODY(enum debug_tristate_option, debug_get_tristate_option(name))                         \
	}

#define DEBUG_GET_ONCE_BOOL_OPTION(suffix, name, _default)                                                             \
	static bool debug_get_bool_option_##suffix(void)                                                               \
	{                                                                                                              \
		U_DEBUG_ONCE_BODY(bool, debug_get_bool_option(name, _default))                                         \
	}

#define DEBUG_GET_ONCE_NUM_OPTION(suffix, name, _default)                                                              \
	static long debug_get_num_option_##suffix(void)                                                                \
	{                                                                                                              \
		U_DEBUG_ONCE_BODY(long, debug_get_num_option(name, _default))                                          \
	}

#define DEBUG_GET_ONCE_FLOAT_OPTION(suffix, name, _default)                                                            \
	static float debug_get_float_option_##suffix(void)                                                             \
	{                                                                                                              \
		U_DEBUG_ONCE_BODY(float, debug_get_float_option(name, _default))                                       \
	}

#define DEBUG_GET_ONCE_LOG_OPTION(suffix, name, _default)                                                              \
	static enum u_logging_level debug_get_log_option_##suffix(void)                                                \
	{                                                                                                              \
		U_DEBUG_ONCE_BODY(enum u_logging_level, debug_get_log_option(name, _default))                          \
	}

#ifdef __cplusplus
}
#endif
