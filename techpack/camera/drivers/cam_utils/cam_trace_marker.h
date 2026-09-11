/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2026, The LineageOS Project. All rights reserved.
 */

#ifndef _CAM_TRACE_MARKER_H_
#define _CAM_TRACE_MARKER_H_

#include <linux/compiler.h>
#include <linux/sched.h>
#include <linux/types.h>

#ifdef CONFIG_ONEPLUS_CAMERA

#include <linux/string.h>

/* Longer markers are truncated; ftrace drops anything past this anyway. */
#define CAM_TRACE_MARKER_LEN		256

/*
 * The OnePlus camera stack traces kernel work with the systrace
 * trace_marker grammar so that kernel slices line up with the userspace
 * camera provider's own trace.  Slices are attributed to the provider
 * rather than to the task that happens to run the work, because CRM,
 * sensor and ISP work is spread over workqueues and tasklets.
 */
void cam_trace_marker(const char *fmt, ...) __printf(1, 2);
void cam_trace_pulse(long long value, const char *fmt, ...) __printf(2, 3);
void cam_trace_set_provider(pid_t pid);

extern pid_t cam_trace_provider_pid;

/* Open a slice named by @fmt, tagged with the emitting source location. */
#define CAM_TRACE_BEGIN(fmt, args...)					\
	cam_trace_marker("B|%d|%s:%d KMD " fmt,				\
			 cam_trace_provider_pid, kbasename(__FILE__),	\
			 __LINE__, ##args)

/* Close the innermost open slice. */
#define CAM_TRACE_END()							\
	cam_trace_marker("E|%d", cam_trace_provider_pid)

/* Emit a zero-length slice, for events which have no duration. */
#define CAM_TRACE_EVENT(fmt, args...)					\
	do {								\
		CAM_TRACE_BEGIN(fmt, ##args);				\
		CAM_TRACE_END();					\
	} while (0)

/*
 * Emit @value on the counter named by @fmt and immediately return it to
 * zero, so that systrace renders a spike at this instant rather than a
 * level which persists until the next update.
 */
#define CAM_TRACE_PULSE(value, fmt, args...)				\
	cam_trace_pulse(value, fmt, ##args)

#else /* CONFIG_ONEPLUS_CAMERA */

static inline void cam_trace_set_provider(pid_t pid) { }

#define CAM_TRACE_BEGIN(fmt, args...)		do { } while (0)
#define CAM_TRACE_END()				do { } while (0)
#define CAM_TRACE_EVENT(fmt, args...)		do { } while (0)
#define CAM_TRACE_PULSE(value, fmt, args...)	do { } while (0)

#endif /* CONFIG_ONEPLUS_CAMERA */

#endif /* _CAM_TRACE_MARKER_H_ */
