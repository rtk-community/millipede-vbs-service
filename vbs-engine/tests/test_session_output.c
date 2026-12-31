/* Drive the normal session queue, mode changes and MSM encoder without a field dataset.
 * Only the interpolation and synthesis results are supplied by the test. */
#include <stdio.h>
#include <string.h>

#include "vbs/vbs_interp.h"
#include "vbs/vbs_rtcm_out.h"
#include "vbs/vbs_session.h"
#include "vbs/vbs_synth.h"

static int failures;

static void check(int ok, const char *what) {
	printf("  %-66s %s\n", what, ok ? "ok" : "FAIL");
	if (!ok)
		failures++;
}

int __wrap_vbs_interp_epoch(gtime_t time, const double *master_xyz, const double *vbs_xyz,
    const struct vbs_interp_aux *aux, int naux, const struct vbs_interp_opt *opt,
    const double *azel, struct vbs_corr *out, struct vbs_interp_quality *qual, int maxout) {
	*out = (struct vbs_corr){.sat = 1, .valid = 1};
	*qual = (struct vbs_interp_quality){0};
	return 1;
}

int __wrap_vbs_synth_epoch(const obsd_t *master, int n, const double *rs,
    const double *master_xyz, const double *vbs_xyz, const struct vbs_corr *corr, int ncorr,
    const nav_t *nav, obsd_t *out) {
	*out = *master;
	return 1;
}

static int step(struct vbs_session *s, int sys, int sec) {
	obsd_t obs = {0};

	obs.time = gpst2time(2400, 1000 + sec);
	obs.sat = satno(sys, 1);
	/* An observation whose only signal was removed during synthesis. */
	if (sys != SYS_GAL) {
		obs.code[0] = CODE_L1C;
		obs.P[0] = 22000000.0;
		obs.L[0] = 115000000.0;
	}
	if (vbs_session_push(s, 0, &obs, 1, 100 + sec) != 0 ||
	    vbs_session_push(s, 1, &obs, 1, 100 + sec) != 0)
		return -1;
	return vbs_session_run(s, 100 + sec);
}

int main(void) {
	static nav_t nav;
	struct vbs_session_station sta[2] = {
		{.xyz = {4582081.2, 55183.6, 4421736.6}},
		{.xyz = {4582081.2, 65183.6, 4421736.6}}
	};
	struct vbs_session_opt opt;
	struct vbs_session_stats st;
	struct vbs_session *s;
	const obsd_t *last;
	gtime_t t;
	unsigned char buf[8192], pt[] = {1, 2, 3};
	int n, off, types[] = {1005, 1033, 1230, 1077}, i;

	vbs_session_default_opt(&opt);
	opt.sys_mask = SYS_GPS | SYS_GLO | SYS_GAL;
	opt.reconverge_s = 2.0;
	s = vbs_session_new(sta[0].xyz, sta, 2, 0, &opt, &nav);
	if (!s)
		return 1;

	check(step(s, SYS_GAL, -1) == 0 && !vbs_session_converged(s),
	    "a satellite with no remaining signal cannot start virtual service");
	/* No GLONASS channels installed: the real encoder refuses this epoch. */
	check(step(s, SYS_GLO, 0) == 0 && !vbs_session_converged(s), "failed first MSM keeps relay mode");
	check(vbs_session_output(s, buf, sizeof buf) == 0, "no premature virtual station metadata");
	check(vbs_session_last_synth(s, &last, &t) == 0, "no last emitted epoch yet");
	check(vbs_session_passthrough(s, pt, sizeof pt) == sizeof pt &&
	    vbs_session_output(s, buf, sizeof buf) == sizeof pt && !memcmp(buf, pt, sizeof pt),
	    "physical base still reaches the rover");

	check(step(s, SYS_GPS, 1) == 1 && vbs_session_converged(s), "GPS starts virtual service");
	n = vbs_session_output(s, buf, sizeof buf);
	for (i = off = 0; i < 4 && off + 6 <= n; i++) {
		if ((int)getbitu(buf + off, 24, 12) != types[i])
			break;
		off += 6 + (int)getbitu(buf + off, 14, 10);
	}
	check(i == 4 && off == n, "1005, 1033 and 1230 precede the first GPS MSM7");
	check(step(s, SYS_GLO, 4) == 0 && !vbs_session_converged(s), "failed MSM cannot postpone fallback");
	check(vbs_session_last_synth(s, &last, &t) == 1 && last->sat == satno(SYS_GPS, 1),
	    "last emitted epoch is still GPS");
	vbs_session_get_stats(s, &st);
	check(st.epochs_out == 1 && st.epochs_no_corr == 3 && st.mode_switches == 2 &&
	    st.out_sys[0] == 1 && st.out_sys[1] == 0, "only encoded observations count as output");
	vbs_session_free(s);
	/* An empty final constellation must not leave the GPS MSM marked as multiple. */
	{
		struct vbs_rtcm_out *enc = vbs_rtcm_out_new(1, sta[0].xyz);
		obsd_t pair[2] = {0};

		pair[0].sat = satno(SYS_GPS, 1);
		pair[0].code[0] = CODE_L1C;
		pair[0].P[0] = 22000000.0;
		pair[1].sat = satno(SYS_GAL, 1);
		n = vbs_rtcm_out_msm(enc, gpst2time(2400, 1000), pair, 2, buf, sizeof buf);
		check(n > 0 && n == 6 + (int)getbitu(buf, 14, 10) &&
		    getbitu(buf, 24, 12) == 1077 && getbitu(buf, 24 + 12 + 12 + 30, 1) == 0,
		    "GPS pseudorange alone closes the epoch when Galileo has no signals");
		vbs_rtcm_out_free(enc);
	}
	return failures ? 1 : 0;
}
