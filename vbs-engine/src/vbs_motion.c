/* SPDX-License-Identifier: AGPL-3.0-only
 * Passive GPS L1 C/A motion watch. Only differences along uninterrupted signals
 * enter the fit. A common receiver clock and a vertical displacement are nuisance
 * terms. Neither one should look like horizontal antenna motion.
 */
#include <math.h>
#include <string.h>
#include "vbs/vbs_motion.h"

#define WINDOW_S 240
#define MIN_SATS 7

struct sample {
	double phase, los[3];
	int good, slip;
};

static int compare(struct vbs_motion_ref *r, const struct sample *s, double *east, double *north) {
	double a[4*NSATGPS], y[NSATGPS], x[4], q[16];
	int i, k = 0;

	for (i = 0; i < NSATGPS; i++) {
		if (!r->valid[i] || !s[i].good)
			continue;
		memcpy(a + 4*k, s[i].los, 3 * sizeof(double));
		a[4*k+3] = 1.0;
		y[k++] = s[i].phase - r->phase[i];
	}
	if (k < MIN_SATS || lsq(a, y, 4, k, x, q) || !(q[0]+q[5] < 4.0))
		return -1;
	/* A single slipping satellite is not evidence that the whole base moved. */
	for (i = 0; i < k; i++)
		if (!(fabs(y[i] - dot(a + 4*i, x, 4)) < 0.025))
			return -1;
	*east = x[0];
	*north = x[1];
	return 0;
}

int vbs_motion_epoch(struct vbs_motion *m, const double *xyz, const nav_t *nav,
    const obsd_t *obs, int n, double *east, double *north) {
	struct sample s[NSATGPS] = {0};
	double rs[6*MAXOBS], dts[2*MAXOBS], var[MAXOBS], pos[3], dt;
	int svh[MAXOBS], i, j, prn, good = 0, result = -1;
	gtime_t t;

	if (n < 1 || n > MAXOBS)
		return -1;
	t = obs[0].time;
	dt = timediff(t, m->last);
	if (dt <= 0.0)
		return -1;
	if (dt > 3.0 || memcmp(xyz, m->xyz, sizeof m->xyz)) {
		memset(m, 0, sizeof *m);
		memcpy(m->xyz, xyz, sizeof m->xyz);
	}
	m->last = t;
	ecef2pos(xyz, pos);
	satposs(t, obs, n, nav, EPHOPT_BRDC, rs, dts, var, svh);
	for (i = 0; i < n; i++) {
		double e[3], ae[2], range;
		struct sample *p;

		if (satsys(obs[i].sat, &prn) != SYS_GPS || svh[i] ||
		    obs[i].code[0] != CODE_L1C || !obs[i].L[0] || !obs[i].P[0] || (obs[i].LLI[0] & 2))
			continue;
		range = geodist(rs + 6*i, xyz, e);
		if (!(range > 0) || !(satazel(pos, e, ae) >= 15*D2R))
			continue;
		p = &s[prn-MINPRNGPS];
		ecef2enu(pos, e, p->los);
		for (j = 0; j < 3; j++)
			p->los[j] = -p->los[j];
		p->phase = obs[i].L[0]*(CLIGHT/FREQ1) - range + CLIGHT*dts[2*i] - tropmodel(t, pos, ae, 0.7);
		p->good = isfinite(p->phase);
		p->slip = obs[i].LLI[0] & 1;
		good += p->good;
	}
	for (j = 0; j < 2; j++) {
		struct vbs_motion_ref *r = &m->ref[j];
		double de, dn;

		if (!r->start.time || timediff(t, r->start) >= WINDOW_S) {
			if (good < MIN_SATS) {
				r->start.time = 0;
				continue;
			}
			if (j && !r->start.time && timediff(t, m->ref[0].start) < WINDOW_S/2)
				continue;
			r->start = t;
			r->streak = 0;
			for (i = 0; i < NSATGPS; i++) {
				r->phase[i] = s[i].phase;
				r->valid[i] = s[i].good;
			}
			continue;
		}
		for (i = 0; i < NSATGPS; i++)
			r->valid[i] &= s[i].good && !s[i].slip;
		if (compare(r, s, &de, &dn)) {
			r->streak = 0;
			continue;
		}
		if (result < 0)
			result = 0;
		if (hypot(de, dn) < 0.075) {
			r->streak = 0;
			continue;
		}
		if (de*r->east + dn*r->north <= 0.0)
			r->streak = 0;
		r->east = de;
		r->north = dn;
		if (++r->streak == 3 && timediff(t, m->warned) >= WINDOW_S) {
			*east = de;
			*north = dn;
			m->warned = t;
			result = 1;
		}
	}
	return result;
}
