// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2017-2018, The Linux Foundation. All rights reserved.
 */

/* Instantiate tracepoints */
#define CREATE_TRACE_POINTS
#include "cam_trace.h"

#ifdef CONFIG_ONEPLUS_CAMERA

#include "cam_trace_marker.h"

/*
 * Trace slices are attributed to the userspace camera provider, which
 * registers itself when it creates a CRM session and deregisters when it
 * destroys its last one.  Outside that window slices land on pid 0 and
 * are dropped by the trace viewer, which is preferable to attributing
 * them to whichever kernel thread happens to run the work.
 */
pid_t cam_trace_provider_pid;

void cam_trace_set_provider(pid_t pid)
{
	cam_trace_provider_pid = pid;
}

void cam_trace_marker(const char *fmt, ...)
{
	char marker[CAM_TRACE_MARKER_LEN];
	va_list args;

	if (!trace_cam_tracing_mark_write_enabled())
		return;

	va_start(args, fmt);
	vscnprintf(marker, sizeof(marker), fmt, args);
	va_end(args);

	trace_cam_tracing_mark_write(marker);
}

/*
 * Emit a counter and immediately return it to zero.  The counter name is
 * formatted once, so the caller's arguments are evaluated once however
 * many markers this writes.
 */
void cam_trace_pulse(long long value, const char *fmt, ...)
{
	char marker[CAM_TRACE_MARKER_LEN];
	va_list args;
	int len;

	if (!trace_cam_tracing_mark_write_enabled())
		return;

	len = scnprintf(marker, sizeof(marker), "C|%d|",
			cam_trace_provider_pid);
	va_start(args, fmt);
	len += vscnprintf(marker + len, sizeof(marker) - len, fmt, args);
	va_end(args);

	scnprintf(marker + len, sizeof(marker) - len, "|%lld", value);
	trace_cam_tracing_mark_write(marker);

	scnprintf(marker + len, sizeof(marker) - len, "|0");
	trace_cam_tracing_mark_write(marker);
}
#endif
