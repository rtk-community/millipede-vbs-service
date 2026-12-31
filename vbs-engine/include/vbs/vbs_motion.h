/* SPDX-License-Identifier: AGPL-3.0-only */
#ifndef VBS_MOTION_H
#define VBS_MOTION_H

#include "rtklib.h"

/* Two overlapping four-minute windows. Each reference is per feed, never per tile. */
struct vbs_motion_ref {
	gtime_t start;
	double phase[NSATGPS];
	unsigned char valid[NSATGPS];
	int streak;
	double east, north;
};

struct vbs_motion {
	struct vbs_motion_ref ref[2];
	gtime_t last, warned;
	double xyz[3];
};

/* Zero-initialise once per feed. 1 = new warning, 0 = no decision, -1 = insufficient geometry.
 * The estimate is relative to an earlier epoch, not an absolute position correction. */
int vbs_motion_epoch(struct vbs_motion *m, const double *xyz, const nav_t *nav,
    const obsd_t *obs, int n, double *east, double *north);

#endif
