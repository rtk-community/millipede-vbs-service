/* SPDX-License-Identifier: AGPL-3.0-only */
#include <assert.h>
#include <stdio.h>

#include "vbs/vbs_feed.h"
#include "vbs/vbs_session.h"

static nav_t nav;

static void replay(int first_arrival, int with_aux) {
	struct vbs_session_station sta[2] = {0};
	struct vbs_session_opt opt;
	struct vbs_session_stats st;
	struct vbs_session *s;
	obsd_t obs = {.time = gpst2time(2300, 100000), .sat = 1, .code = {CODE_L1C},
	    .P = {22000000.0}, .L = {115000000.0}, .SNR = {45000}};

	sta[0].xyz[0] = sta[1].xyz[0] = RE_WGS84;
	sta[1].xyz[1] = 10000.0;
	vbs_session_default_opt(&opt);
	assert(!opt.first_arrival);
	opt.first_arrival = first_arrival;
	opt.max_wait_s = 0.8;
	s = vbs_session_new(sta[0].xyz, sta, 2, 0, &opt, &nav);
	assert(s);

	assert(vbs_session_push(s, 0, &obs, 1, 100.0) == 0);
	assert(vbs_session_push(s, 0, &obs, 1, 100.4) == 0);
	vbs_session_run(s, 100.4);
	vbs_session_get_stats(s, &st);
	assert(st.in_sys[0] == 0);
	if (with_aux)
		assert(vbs_session_push(s, 1, &obs, 1, 100.6) == 0);
	vbs_session_run(s, with_aux ? 100.6 : 100.7);
	vbs_session_get_stats(s, &st);
	assert(st.in_sys[0] == with_aux);

	vbs_session_run(s, 100.9);
	vbs_session_get_stats(s, &st);
	assert(st.epochs_incomplete == (first_arrival && !with_aux));
	vbs_session_run(s, 101.3);
	vbs_session_get_stats(s, &st);
	assert(st.in_sys[0] == 1 && st.epochs_incomplete == !with_aux);
	assert(vbs_session_push(s, 0, &obs, 1, 101.4) == -1);

	/* A recycled slot must start a fresh wait. */
	obs.time = timeadd(obs.time, 1.0);
	assert(vbs_session_push(s, 0, &obs, 1, 102.0) == 0);
	vbs_session_run(s, 102.5);
	vbs_session_get_stats(s, &st);
	assert(st.in_sys[0] == 1);
	vbs_session_run(s, 102.9);
	vbs_session_get_stats(s, &st);
	assert(st.in_sys[0] == 2 && st.epochs_incomplete == 1 + !with_aux);
	vbs_session_free(s);
}

int main(void) {
	int i;

	assert(vbs_feed_nav_init(&nav) == 0);
	for (i = 0; i <= 1; i++) {
		replay(i, 0);
		replay(i, 1);
	}
	vbs_feed_nav_free(&nav);
	puts("session epoch deadlines passed");
	return 0;
}
