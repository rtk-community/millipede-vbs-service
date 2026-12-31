/* SPDX-License-Identifier: AGPL-3.0-only
 * Synthetic circular ephemerides exercise the same satposs() as the live feed. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "vbs/vbs_feed.h"
#include "vbs/vbs_motion.h"

#define N 12
static const double base[3] = {RE_WGS84, 0, 0};

static void sky(nav_t *nav, gtime_t t) {
	int i;

	for (i = 0; i < N; i++) {
		eph_t *e = &nav->eph[i];
		double az = 2*PI*i/N, el = (22+10*(i%6))*D2R;
		double a = 26560000, b = base[0]*sin(el);
		double r = sqrt(a*a - base[0]*base[0] + b*b) - b;

		e->sat = satno(SYS_GPS, i+1);
		e->iode = e->iodc = 1;
		e->toe = e->toc = t;
		e->toes = time2gpst(t, &e->week);
		e->A = a;
		e->i0 = PI/2;
		e->M0 = asin(r*cos(el)*cos(az)/a);
		e->OMG0 = atan2(r*cos(el)*sin(az), base[0]+r*sin(el)) + OMGE*e->toes;
	}
}

static void run(int mode, int free_clock) {
	struct vbs_motion m = {0};
	nav_t nav;
	gtime_t t0 = gpst2time(2400, 100000);
	int i, k, alerts = 0, usable = 0;

	assert(vbs_feed_nav_init(&nav) == 0);
	sky(&nav, t0);
	for (k = 0; k < 200; k++) {
		obsd_t obs[N] = {0};
		double rs[6*N], dts[2*N], var[N], e[3], ae[2], pos[3] = {0};
		double cb = free_clock ? CLIGHT*(k*3e-6 - (k >= 100 ? .001 : 0)) : 0;
		double xyz[3] = {base[0], 0, 0}, east, north;
		int svh[N], rc, pass;
		gtime_t t = timeadd(t0, k);

		if (mode == 1 && k >= 60) xyz[1] = .12;
		if (mode == 2 && k >= 60) xyz[2] = .001*fmin(120,k-60);
		if (mode == 3 && k >= 60) xyz[0] += .12;
		if (mode == 4 && k >= 50 && k < 70) continue;
		for (i = 0; i < N; i++) {
			obs[i].time = t;
			obs[i].sat = i+1;
			obs[i].code[0] = CODE_L1C;
			obs[i].P[0] = 22000000;
		}
		for (pass = 0; pass < 4; pass++) {
			satposs(t, obs, N, &nav, EPHOPT_BRDC, rs, dts, var, svh);
			for (i = 0; i < N; i++) {
				double r = geodist(rs+6*i, xyz, e);

				assert(r > 0 && !svh[i]);
				satazel(pos, e, ae);
				obs[i].P[0] = r+cb-CLIGHT*dts[2*i]+tropmodel(t,pos,ae,0.7);
				obs[i].L[0] = obs[i].P[0]*FREQ1/CLIGHT + i*10;
			}
		}
		if (mode == 5 && k >= 60) obs[0].L[0] += 1;
		rc = vbs_motion_epoch(&m, base, &nav, obs, mode == 6 ? 4 : N, &east, &north);
		usable += rc >= 0;
		if (rc == 1) {
			alerts++;
			assert(k >= 60 && ((mode == 1 && k <= 70 && fabs(east-.12)<.005) ||
			    (mode == 2 && k <= 190 && north>.07)));
		}
	}
	printf("motion case %d, free clock %d: %d warnings, %d fits\n", mode, free_clock, alerts, usable);
	assert(alerts == (mode == 1 || mode == 2));
	if (mode == 6) assert(!usable);
	vbs_feed_nav_free(&nav);
}

int main(void) {
	int i, j;

	for (i = 0; i <= 6; i++)
		for (j = 0; j < 2; j++)
			run(i,j);
	return 0;
}
